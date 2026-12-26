//! The place where a robot's own control loop meets the simulator.
use crate::{Error, Gait, GaitReport, GaitWatch, Replay, Report, Result, Run, SensorId, Simulation, Verdict};
use std::io::{Read, Seek};
use thunderjaw_core::{Action, Duration, Float, FootContacts, ImuSample, JointCommand, JointState, Measurement, RobotId, Time, VelocityCommand};

/// All that a robot's control loop is given, each time round.
#[derive(Clone, Debug, PartialEq)]
pub struct Senses<T: Float = f64> {
    pub time: Time,
    pub joints: JointState<T>,
    pub imu: ImuSample<T>,
    /// If its feet can feel.
    pub feet: Option<FootContacts<T>>,
    /// How it is asked to walk.
    pub command: VelocityCommand<T>,
}

/// The code that runs on the robot. It gets the same here as it gets there, and its answer is
/// carried out before it is asked again.
pub trait ControlLoop<T: Float = f64>: Send {
    fn step(&mut self, senses: &Senses<T>) -> Result<JointCommand<T>>;
}

impl<T: Float, F: FnMut(&Senses<T>) -> Result<JointCommand<T>> + Send> ControlLoop<T> for F {
    fn step(&mut self, senses: &Senses<T>) -> Result<JointCommand<T>> { self(senses) }
}

/// A run in which the simulator and the robot's loop wait for one another, so that it comes out
/// the same however slow either of them is.
pub struct Lockstep<T: Float = f64> {
    run: Run<T>,
    robot: RobotId,
    joints: SensorId<JointState<T>>,
    imu: SensorId<ImuSample<T>>,
    feet: Option<SensorId<FootContacts<T>>>,
    steps: i64,
    senses: Senses<T>,
    report: Report<T>,
    gait: GaitWatch<T>,
}

impl<T: Float> Lockstep<T> {
    /// The loop runs as often as the robot's joints are read. Until they and the IMU have been heard
    /// for the first time the robot stands as it began, held by its motors.
    pub fn new(run: Run<T>, robot: &str) -> Result<Self> {
        let simulation = run.simulation();
        let robot = simulation.find_robot(robot)?;
        fn sensor<O: Measurement<T>, T: Float>(simulation: &Simulation<T>, robot: RobotId, what: &'static str) -> Result<SensorId<O>> {
            simulation.sensor_on(robot).ok_or(Error::NothingToSense(what))
        }
        let (joints, imu) = (sensor(simulation, robot, "joint encoders")?, sensor(simulation, robot, "IMU readings")?);
        let feet = simulation.sensor_on(robot);
        let steps = simulation.interval(joints).div_steps(simulation.clock().step());
        let none = ImuSample { angular_velocity: Default::default(), acceleration: Default::default() };
        let senses = Senses { time: Time::ZERO, joints: JointState::default(), imu: none, feet: None, command: VelocityCommand::default() };
        let mut new = Self { run, robot, joints, imu, feet, steps, senses, report: Report::default(), gait: Gait::default().watch(robot) };
        loop {
            let heard = new.advance()?;
            if heard && !new.senses.joints.positions.is_empty() { return Ok(new) }
            if new.run.done() { return Err(Error::NothingToSense("joint encoders and IMU readings that arrive")) }
        }
    }

    /// Judges the walk by other rules. It begins to watch anew.
    pub fn judge_by(&mut self, gait: Gait<T>) { self.gait = gait.watch(self.robot) }

    pub fn senses(&self) -> &Senses<T> { &self.senses }
    /// All that happened in the last period, for whatever else runs on the robot: what its other
    /// sensors said, and where it was told to go.
    pub fn report(&self) -> &Report<T> { &self.report }
    pub fn gait(&self) -> GaitReport<T> { self.gait.report() }
    pub fn run(&self) -> &Run<T> { &self.run }
    pub fn run_mut(&mut self) -> &mut Run<T> { &mut self.run }
    pub fn period(&self) -> Duration { self.run.simulation().clock().step() * self.steps }

    /// Asks for another speed, as a script does and as a `Navigator` would.
    pub fn walk(&mut self, command: VelocityCommand<T>) { self.run.ask(self.robot, Action::Velocity(command)) }

    /// Carries out one order, for one period, and gives what the robot senses after it.
    pub fn step(&mut self, order: JointCommand<T>) -> Result<&Senses<T>> {
        self.run.send(self.robot, Action::Joints(order))?;
        self.report = Report::default();
        self.advance()?;
        Ok(&self.senses)
    }

    /// The rest of the run, with this loop in control of the robot.
    pub fn drive(&mut self, by: &mut dyn ControlLoop<T>) -> Result<Verdict<T>> {
        while !self.run.done() {
            let order = by.step(&self.senses)?;
            self.step(order)?;
        }
        self.run.verdict()
    }

    /// One period on. Says whether it heard from the IMU.
    fn advance(&mut self) -> Result<bool> {
        let mut heard = false;
        for _ in 0..self.steps {
            self.run.step()?;
            let simulation = self.run.simulation();
            let report = simulation.report();
            // The newest that has arrived. With faults on, that may be an old one.
            if let Some(joints) = report.readings_of(self.joints).last() { self.senses.joints.clone_from(joints.value) }
            if let Some(imu) = report.readings_of(self.imu).last() { (self.senses.imu, heard) = (*imu.value, true) }
            if let Some(feet) = self.feet.and_then(|feet| report.readings_of(feet).last()) { self.senses.feet = Some(feet.value.clone()) }
            self.gait.look(simulation);
            (self.senses.time, self.senses.command) = (report.time, self.gait.command());
            self.run.hand_over(&mut self.report);
        }
        Ok(heard)
    }
}

/// What a control loop sensed and ordered, time after time, on a real robot or on this one.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RobotLog<T: Float = f64> { pub moments: Vec<(Senses<T>, JointCommand<T>)> }

impl<T: Float> RobotLog<T> {
    /// Out of a log file. Each order goes with what had been read before it was given.
    pub fn from_file<R: Read + Seek>(file: &mut Replay<R, T>, robot: &str) -> Result<Self> {
        let place = |names: &[String]| names.iter().position(|name| name == robot).ok_or_else(|| Error::NoSuchName(robot.to_owned()));
        let id = RobotId(place(&file.header().robots)? as u16);
        let own = format!("{robot}/");
        let mine: Vec<bool> = file.header().sensors.iter().map(|name| name.starts_with(&own)).collect();
        let (mut time, mut joints, mut imu, mut feet, mut command) = (Time::ZERO, None, None, None, VelocityCommand::default());
        let mut moments = vec![];
        while let Some(entry) = file.step()? {
            let asked = entry.report.asked;
            for (_, action) in entry.report.orders.into_iter().filter(|(to, _)| *to == id) {
                let (Action::Joints(order), Some(joints), Some(imu)) = (action, &joints, imu) else { continue };
                moments.push((Senses { time, joints: Clone::clone(joints), imu, feet: feet.clone(), command }, order));
            }
            // Asked for in the same step, so the loop had not heard it yet.
            for (_, action) in asked.iter().filter(|(to, _)| *to == id) {
                if let Action::Velocity(velocity) = action { command = *velocity }
            }
            for (from, reading) in entry.report.readings {
                if !mine[usize::from(from)] { continue }
                if let Some(read) = JointState::from_reading(&reading.value) { joints = Some(read.clone()) }
                if let Some(read) = ImuSample::from_reading(&reading.value) { imu = Some(*read) }
                if let Some(read) = FootContacts::from_reading(&reading.value) { feet = Some(read.clone()) }
            }
            time = entry.report.time;
        }
        Ok(Self { moments })
    }

    /// Gives the logged orders again, in the place of the loop that gave them, and measures how far
    /// from the log the joints then go. It ends with the log, or with the run if that is shorter.
    pub fn again(&self, robot: &mut Lockstep<T>) -> Result<Apart<T>> {
        let joints = robot.senses().joints.positions.len();
        let mut sums = vec![[T::zero(); 2]; joints];
        let (mut worst, mut count) = ((Time::ZERO, 0, T::zero()), 0);
        for (then, order) in &self.moments {
            if robot.run().done() { break }
            let (here, there) = (&robot.senses().joints, &then.joints);
            if there.positions.len() != joints { return Err(Error::OtherRobot { joints, log: there.positions.len() }) }
            for (joint, sum) in sums.iter_mut().enumerate() {
                let off = here.positions[joint] - there.positions[joint];
                let faster = here.velocities[joint] - there.velocities[joint];
                (sum[0] += off * off, sum[1] += faster * faster);
                if off.abs() > worst.2 { worst = (robot.senses().time, joint, off.abs()) }
            }
            count += 1;
            robot.step(order.clone())?;
        }
        let mean = |which: usize| sums.iter().map(|sum| (sum[which] / T::lit(f64::from(count.max(1)))).sqrt()).collect();
        Ok(Apart { positions: mean(0), velocities: mean(1), worst, count: count as usize })
    }
}

/// How far apart the joints of two robots were that were told the same.
#[derive(Clone, Debug, PartialEq)]
pub struct Apart<T: Float = f64> {
    pub positions: Vec<T>,  // of each joint, root mean square, rad
    pub velocities: Vec<T>, // rad/s
    /// When a joint was furthest off, which one, and how far.
    pub worst: (Time, usize, T),
    /// How many moments of the log were compared.
    pub count: usize,
}

/// Keeps a log of any other loop. It runs on the robot too.
pub struct Kept<'a, T: Float = f64> { pub by: &'a mut dyn ControlLoop<T>, pub log: RobotLog<T> }

impl<'a, T: Float> Kept<'a, T> {
    pub fn new(by: &'a mut dyn ControlLoop<T>) -> Self { Self { by, log: RobotLog::default() } }
}

impl<T: Float> ControlLoop<T> for Kept<'_, T> {
    fn step(&mut self, senses: &Senses<T>) -> Result<JointCommand<T>> {
        let order = self.by.step(senses)?;
        self.log.moments.push((senses.clone(), order.clone()));
        Ok(order)
    }
}
