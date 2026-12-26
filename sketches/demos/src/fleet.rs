use crate::{Demo, Result};
use serde::{Deserialize, Serialize};
use std::time::Duration as Wait;
use thunderjaw::control::PurePursuit;
use thunderjaw::link::{Rules, Server};
use thunderjaw::mapping::DistanceField;
use thunderjaw::nav::{Among, Around, Explorer, FrontierBoard, Navigator, Pilot, Scene, Shift};
use thunderjaw::planning::{DStarLite, DynamicWindow, SpeedLimits};
use thunderjaw::sim::{Run, Scenario};
use thunderjaw::slam::{Rig, Slam2d, Survey};
use thunderjaw::{Action, Activity, Bounds, CellState, Duration, Grid, Occupancy, Point2, Reading, RobotId, Stamped, Telemetry, Time, Transform2, Transform3, VelocityCommand};

/// Robots that explore a building together. Each has a map of its own, which it draws from its own
/// lidar and wheels, and tells the others where it is, where it goes and what it has seen. What
/// they are to do comes from the script, or over the link from another program.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Fleet {
    pub radius: f64, // m, of each robot
    pub room: f64,   // m, kept free beyond that
    pub cell: f64,   // m, for finding ways
    pub limits: SpeedLimits,
    pub window: DynamicWindow,
    pub explorer: Explorer,
    pub slam: Slam2d,
    /// Lets other programs in.
    pub link: Option<Link>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Link {
    pub address: String, // such as 127.0.0.1:7447
    /// How many programs drive the fleet. The clock starts when they are there, and the run is over
    /// when they have gone. With none, others may look on while the script drives it.
    #[serde(default)]
    pub programs: usize,
}

impl Default for Fleet {
    fn default() -> Self {
        Self {
            radius: 0.3, room: 0.05, cell: 0.1, limits: SpeedLimits::default(), window: DynamicWindow { size: 0.35, ..DynamicWindow::default() },
            // A door of 1 m can be 95 cm wide on a map, and must not pass for a gap between two beams.
            explorer: Explorer { gap: 0.8, ..Explorer::default() }, slam: Slam2d::default(), link: None,
        }
    }
}

/// The fleet at work.
pub struct Exploring {
    run: Run,
    pilot: Pilot,
    pub rovers: Vec<Rover>,
    /// What the robots have told each other.
    pub board: FrontierBoard,
    pub server: Option<Server>,
    programs: usize, // that drive it from outside
    owners: Vec<usize>, // whose sensor each one is
    /// Every place where a robot could stand and that it could drive to. For measuring, and nothing else.
    open: Vec<Point2<f64>>,
    seen: bool,
    steps: i64,
}

/// One robot, and all that it knows.
pub struct Rover {
    pub id: RobotId,
    pub name: String,
    pub survey: Survey,
    pub shift: Shift,
    slam: Slam2d,
    field: DistanceField<2>,
    changed: Vec<Bounds<2>>,
}

const TICK: Duration = Duration::from_millis(20);
/// How much of the place has to be seen for its time to count.
const ENOUGH: f64 = 0.95;

impl Fleet {
    pub fn start(self, scenario: &Scenario, run: Run) -> Result<Exploring> {
        let size = scenario.world.generate.as_ref().ok_or("the fleet needs a generated world")?.size;
        let area = Bounds::new([-0.5; 2], size.map(|side| side + 0.5));
        let mut navigator = Navigator::new(DStarLite { cell: self.cell }, PurePursuit::default(), self.radius, area);
        (navigator.limits, navigator.room, navigator.window) = (self.limits, self.room, Some(self.window));
        let mut server = match &self.link { Some(link) => Some(Server::listen(link.address.as_str(), Rules::default(), &run)?), None => None };
        let mut rovers = vec![];
        for (number, spec) in scenario.robots.iter().enumerate() {
            let id = RobotId(number as u16);
            let lidar = spec.sensors.iter().find(|sensor| sensor.name == "lidar").ok_or("each robot needs a lidar")?.at.transform();
            let slam = Slam2d { rig: Rig { lidar, ..self.slam.rig }, ..self.slam.clone() };
            // Somebody put it down there, so it knows where it begins.
            let survey = slam.start_at(spec.start.transform().to_planar())?;
            let field = DistanceField::new(&survey.map().hopeful(), survey.map().grid_over(&area), 1.0)?;
            if let Some(server) = &mut server { server.drives(id) }
            rovers.push(Rover { id, name: spec.name.clone(), slam, survey, shift: Shift::default(), field, changed: vec![] });
        }
        let owners = scenario.robots.iter().enumerate().flat_map(|(number, spec)| spec.sensors.iter().map(move |_| number)).collect();
        let open = open_places(&run, size, self.radius + self.room, &rovers.first().ok_or("a fleet needs robots")?.survey.pose().translation.into());
        Ok(Exploring { pilot: Pilot { explorer: self.explorer, ..Pilot::new(navigator) }, run, rovers, board: FrontierBoard::default(), server, programs: self.link.map_or(0, |link| link.programs), owners, open, seen: false, steps: 0 })
    }
}

/// All places where a robot can stand and that it can drive to, by a flood over the true floor.
fn open_places(run: &Run, size: [f64; 2], radius: f64, from: &Point2<f64>) -> Vec<Point2<f64>> {
    let grid = Grid::over(&Bounds::new([0.0; 2], size), 0.2).expect("a world has a size");
    let free = |cell: [usize; 2]| Occupancy::<2>::clearance(run.simulation().world(), &grid.center(cell)).is_none_or(|room| room > radius);
    let mut known = vec![false; grid.len()];
    let mut all: Vec<_> = grid.cell_at(from).into_iter().collect();
    let mut next = 0;
    while let Some(&[x, y]) = all.get(next) {
        next += 1;
        for cell in [[x + 1, y], [x.wrapping_sub(1), y], [x, y + 1], [x, y.wrapping_sub(1)]] {
            if cell[0] < grid.size[0] && cell[1] < grid.size[1] && free(cell) && !std::mem::replace(&mut known[grid.index(cell)], true) { all.push(cell) }
        }
    }
    all.into_iter().map(|cell| grid.center(cell)).collect()
}

impl Rover {
    pub fn pose(&self) -> Transform2 { self.survey.pose() }

    /// Draws what its lidar says on its own map, but none of the other robots.
    fn hear(&mut self, board: &FrontierBoard, mut reading: Stamped<Reading>) -> Result<()> {
        if let Reading::Scan(scan) = &mut reading.value {
            board.without_robots(scan, &(self.pose().to_spatial(0.0) * self.slam.rig.lidar), self.id, reading.time);
        }
        let news = self.slam.hear(&mut self.survey, &reading)?;
        self.field.update(&self.survey.map().hopeful(), &news.changed);
        self.changed.extend(news.changed);
        Ok(())
    }

    fn drive(&mut self, pilot: &Pilot, board: &mut FrontierBoard, now: Time) -> Result<VelocityCommand> {
        let around = Around::new(&self.field).changed(&self.changed);
        let among = Some(Among { board, me: self.id, now, shared_to_map: Transform3::identity() });
        let scene = Scene { pose: self.pose().to_spatial(0.0), known: Some(&**self.survey.map()), around, among };
        let order = pilot.step(&mut self.shift, scene, TICK)?;
        self.changed.clear();
        Ok(order)
    }

    fn knows(&self, place: &Point2<f64>) -> bool { Occupancy::<2>::state(&**self.survey.map(), place) != CellState::Unknown }
}

impl Exploring {
    /// One step of the simulator, or none if another program holds the clock.
    fn advance(&mut self) -> Result<bool> {
        let report = match &mut self.server {
            Some(server) => match server.step(&mut self.run, Wait::from_secs(1))? { Some(report) => report, None => return Ok(false) },
            None => self.run.step()?,
        };
        let (readings, asked) = (report.readings.clone(), report.asked.clone());
        for (robot, order) in &asked { self.pilot.take(&mut self.rovers[usize::from(robot.0)].shift, order)? }
        for (sensor, reading) in readings { self.rovers[self.owners[usize::from(sensor)]].hear(&self.board, reading)? }
        self.steps += 1;
        Ok(true)
    }

    /// The share of the open floor that each robot has seen, and that all of them have.
    pub fn coverage(&self) -> (Vec<f64>, f64) {
        let share = |knows: &dyn Fn(&Point2<f64>) -> bool| self.open.iter().filter(|place| knows(place)).count() as f64 / self.open.len().max(1) as f64;
        (self.rovers.iter().map(|rover| share(&|place| rover.knows(place))).collect(), share(&|place| self.rovers.iter().any(|rover| rover.knows(place))))
    }

    /// Open floor that none of them has seen.
    pub fn unseen(&self) -> impl Iterator<Item = &Point2<f64>> {
        self.open.iter().filter(|place| !self.rovers.iter().any(|rover| rover.knows(place)))
    }

    fn write_down(&mut self, now: f64) -> Result<()> {
        let (each, all) = self.coverage();
        for (rover, share) in self.rovers.iter().zip(each) {
            let truth = self.run.simulation().robot(rover.id).ok_or("a robot has gone")?.state().pose.to_planar();
            let off = (truth.translation - rover.pose().translation).norm();
            self.run.note(&format!("seen by {}", rover.name), share)?;
            self.run.note("metres off", off)?;
        }
        self.run.note("seen by all", all)?;
        if all >= ENOUGH && !std::mem::replace(&mut self.seen, true) { self.run.note("seconds until seen", now)? }
        Ok(())
    }
}

impl Demo for Exploring {
    fn step(&mut self) -> Result<bool> {
        let ticks = TICK.div_steps(self.run.simulation().clock().step());
        if self.steps == 0 && let Some(server) = &mut self.server && !server.wait_for(self.programs, &self.run, Wait::from_secs(60)) {
            return Err(format!("{} programs were to join, and did not within a minute", self.programs).into());
        }
        loop {
            if self.advance()? && self.steps % ticks == 0 { break }
            let left = self.programs > 0 && self.server.as_mut().is_some_and(|server| server.host().sessions().next().is_none());
            if self.run.done() || left { return Ok(false) }
        }
        let now = self.run.simulation().clock().now();
        // With a map to go by.
        if self.rovers.iter().all(|rover| !rover.survey.graph().poses.is_empty()) {
            for rover in &mut self.rovers {
                let order = rover.drive(&self.pilot, &mut self.board, now)?;
                self.run.send(rover.id, Action::Velocity(order))?;
                if let Some(server) = &mut self.server && self.steps % (5 * ticks) == 0 {
                    server.tell(Telemetry { robot: rover.id, time: now, pose: rover.pose().to_spatial(0.0), velocity: order, activity: rover.shift.activity() })
                }
            }
        }
        let secs = (now - Time::ZERO).as_secs::<f64>();
        if self.steps % (50 * ticks) == 0 { self.write_down(secs)? }
        let done = self.programs == 0 && self.rovers.iter().all(|rover| rover.shift.activity() == Activity::Explored);
        if done { self.write_down(secs)?; self.run.note("seconds until done", secs)? }
        Ok(!done)
    }
    fn run(&self) -> &Run { &self.run }
    fn run_mut(&mut self) -> &mut Run { &mut self.run }
}
