use crate::host::{Frame, Guest};
use crate::{Ask, Error, Heard, Host, Result, Rules, Tell, Welcome};
use std::cell::OnceCell;
use std::collections::VecDeque;
use std::net::{SocketAddr, ToSocketAddrs};
use std::sync::Arc;
use std::time::{Duration as Wait, Instant};
use thunderjaw_core::{Action, Command, Duration, GroundTruth, Post, RobotId, Telemetry, Time};
use thunderjaw_sim::{Error as SimError, Pacer, Report, Run, Simulation};

/// Lets other programs drive a simulation. It takes their orders, keeps its clock, and sends them
/// what the sensors read. The program that has it steps this instead of the `Run`, and does all
/// the rest as it would without: it runs the robots' pilots and says what they are doing.
pub struct Server {
    host: Host,
    pacer: Pacer,
    due: i64, // steps that real time asks for
    looked: Instant,
    /// Robots that this program drives itself, by `drives`.
    driven: Vec<bool>,
    lines: Vec<Line>,
    steered: Vec<Option<(u32, Instant)>>, // who gave each robot its speed, and when
    /// A speed from a session that does not hold the clock counts for this long.
    pub silence: Wait,
    posted: Vec<Post>,
}

/// One session, as the clock sees it.
struct Line {
    number: u32,
    name: String,
    /// Up to when the clock may run, if it holds the clock.
    allowed: Option<Time>,
    reached: Option<Time>, // the last that it was told
    /// Orders, and the time from which each counts.
    orders: VecDeque<(Time, RobotId, Action)>,
    readings: Vec<bool>, // for each sensor, whether it wants them
    truth: Option<(Duration, Time)>, // how often, and when the next is due
    gone: bool,
}

impl Server {
    /// Listens at an address for programs that want to drive this run.
    pub fn listen(at: impl ToSocketAddrs, rules: Rules, run: &Run) -> Result<Self> { Ok(Self::over(Host::listen(at, rules, welcome(run.simulation()))?)) }
    /// One that listens nowhere, for wires that are handed to `host().add`.
    pub fn new(rules: Rules, run: &Run) -> Self { Self::over(Host::new(rules, welcome(run.simulation()))) }

    fn over(host: Host) -> Self {
        let robots = host.welcome().robots.len();
        Self {
            host, pacer: Pacer::default(), due: 0, looked: Instant::now(), driven: vec![false; robots], lines: vec![],
            steered: vec![None; robots], silence: Wait::from_millis(500), posted: vec![],
        }
    }

    pub fn address(&self) -> Option<SocketAddr> { self.host.address() }
    pub fn host(&mut self) -> &mut Host { &mut self.host }
    /// How fast it runs while no session holds the clock.
    pub fn pacer(&mut self) -> &mut Pacer { &mut self.pacer }

    /// This program drives the robot, through a `Pilot` or a control loop. Every order for it then
    /// comes back in the report's `asked`, as goals from a script do. Without this a robot takes
    /// speeds and the like from outside, and goals for it are refused.
    pub fn drives(&mut self, robot: RobotId) { if let Some(driven) = self.driven.get_mut(usize::from(robot.0)) { *driven = true } }

    /// Waits until this many sessions are there. The clock stands still meanwhile. Programs that
    /// hold the clock together must all be there before it starts.
    pub fn wait_for(&mut self, sessions: usize, run: &Run, wait: Wait) -> bool {
        let until = Instant::now() + wait;
        while self.lines.len() < sessions && let Some(heard) = self.host.hear(until.saturating_duration_since(Instant::now())) { self.take(heard, run) }
        self.looked = Instant::now();
        self.lines.len() >= sessions
    }

    /// Waits until the clock may go on, gives the robots the orders that have come, moves the run
    /// by one step, and tells every session what was read. `None` means that the clock did not
    /// have to go on within `wait`, so the program can look after itself.
    pub fn step<'r>(&mut self, run: &'r mut Run, wait: Wait) -> Result<Option<&'r Report>> {
        let until = Instant::now() + wait;
        let (now, step) = (run.simulation().clock().now(), run.simulation().clock().step());
        loop {
            while let Some(heard) = self.host.hear(Wait::ZERO) { self.take(heard, run) }
            for line in &mut self.lines {
                if line.allowed.is_some_and(|allowed| allowed <= now) && line.reached != line.allowed {
                    line.reached = line.allowed;
                    if line.truth.is_some() { self.host.tell(line.number, &Tell::Truth(truth(run.simulation()))) }
                    self.host.tell(line.number, &Tell::Reached(now));
                }
            }
            let real = self.looked.elapsed();
            self.looked += real;
            let pause = if self.lines.iter().any(|line| line.allowed.is_some()) {
                self.due = 0;
                let behind = self.host.guests().iter().any(|guest| guest.hello.wants.clock && guest.is_behind());
                if !behind && !self.pacer.paused && self.lines.iter().all(|line| line.allowed.is_none_or(|allowed| allowed > now)) { break }
                if behind { Wait::from_millis(1) } else { wait }
            } else {
                // After a hitch it goes on from there, and does not hurry to catch up.
                self.due += self.pacer.steps(Duration::from_nanos(real.as_nanos().min(100_000_000) as i64), step);
                if self.due > 0 { self.due -= 1; break }
                Wait::from_nanos(if self.pacer.paused { u64::MAX } else { (step.as_nanos() as f64 / self.pacer.speed).max(0.0) as u64 })
            };
            let left = until.saturating_duration_since(Instant::now());
            if left.is_zero() { return Ok(None) }
            if let Some(heard) = self.host.hear(pause.min(left)) { self.take(heard, run) }
        }

        for i in 0..self.lines.len() {
            while self.lines[i].orders.front().is_some_and(|(from, ..)| *from <= now) {
                let line = &mut self.lines[i];
                let (_, robot, action) = line.orders.pop_front().unwrap();
                let (number, place) = (line.number, usize::from(robot.0));
                let lasts = matches!(action, Action::Goal(_) | Action::Waypoint(_) | Action::Explore | Action::Stop);
                match self.order(run, robot, action) {
                    Err(error) => { let name = &self.host.welcome().robots[place]; self.host.refuse(number, &format!("{name}: {error}")) }
                    Ok(()) => self.steered[place] = (!lasts).then(|| (number, Instant::now())),
                }
            }
        }
        self.lines.retain(|line| !line.gone);
        // A robot must not drive on when nobody is there to stop it.
        for place in 0..self.steered.len() {
            let Some((number, when)) = self.steered[place] else { continue };
            let there = self.lines.iter().find(|line| line.number == number);
            if there.is_none_or(|line| line.allowed.is_none() && when.elapsed() > self.silence) {
                self.steered[place] = None;
                self.order(run, RobotId(place as u16), Action::Stop)?;
            }
        }
        run.step()?;
        self.tell_of(run.simulation());
        Ok(Some(run.simulation().report()))
    }

    fn order(&self, run: &mut Run, robot: RobotId, action: Action) -> Result<(), SimError> {
        if self.driven[usize::from(robot.0)] { run.ask(robot, action); Ok(()) } else { run.send(robot, action) }
    }

    /// What this step's report holds, for those that want it.
    fn tell_of(&mut self, simulation: &Simulation) {
        self.host.welcome_mut().time = simulation.clock().now();
        let report = simulation.report();
        for (sensor, reading) in &report.readings {
            let wants = |line: &&Line| line.readings[usize::from(*sensor)];
            self.send(self.lines.iter().filter(wants), || Tell::Reading(*sensor, reading.clone()));
        }
        for hit in &report.collisions { self.send(self.lines.iter().filter(|line| line.truth.is_some()), || Tell::Bump(hit.time, hit.robot, hit.touch.solid)) }
        self.send(self.lines.iter().filter(|line| line.truth.is_some_and(|(_, next)| next <= report.time)), || Tell::Truth(truth(simulation)));
        for (every, next) in self.lines.iter_mut().filter_map(|line| line.truth.as_mut()) { if *next <= report.time { *next = report.time + *every } }
    }

    /// Written once, and only if somebody wants it.
    fn send<'a>(&self, to: impl Iterator<Item = &'a Line>, tell: impl Fn() -> Tell) {
        let frame: OnceCell<Arc<Frame>> = OnceCell::new();
        for line in to {
            let guest: Option<&Guest> = self.host.guests().iter().find(|guest| guest.number == line.number);
            if let Some(guest) = guest { guest.put(frame.get_or_init(|| Frame::of(&tell()))) }
        }
    }

    fn take(&mut self, heard: Heard, run: &Run) {
        let now = run.simulation().clock().now();
        match heard {
            Heard::Joined(number, hello) => {
                let readings = self.host.welcome().sensors.iter().map(|sensor| hello.wants.readings.take(&sensor.name)).collect();
                self.lines.push(Line {
                    number, name: hello.name, allowed: hello.wants.clock.then_some(now), reached: Some(now),
                    orders: VecDeque::new(), readings, truth: hello.wants.truth.map(|every| (every, now)), gone: false,
                });
                // Then two that hold the clock are taken in the same order every time.
                self.lines.sort_by(|a, b| (&a.name, a.number).cmp(&(&b.name, b.number)));
            }
            // Its last orders still count. A script may give a goal and end.
            Heard::Left(number) => for line in self.lines.iter_mut().filter(|line| line.number == number) {
                (line.gone, line.allowed) = (true, None);
                for (from, ..) in &mut line.orders { *from = now }
            },
            Heard::Asked(_, Ask::Command(Command::Clock(command))) => self.pacer.command(command),
            Heard::Asked(_, Ask::Post(post)) => self.posted.push(post),
            Heard::Asked(number, ask) => {
                let Some(line) = self.lines.iter_mut().find(|line| line.number == number) else { return };
                match (ask, &mut line.allowed) {
                    // One that holds the clock has let it run up to here, so its order cannot count from any earlier.
                    (Ask::Command(Command::Robot { robot, action }), allowed) => line.orders.push_back((allowed.unwrap_or(now), robot, action)),
                    (Ask::Allow(time), Some(allowed)) => *allowed = time.max(*allowed),
                    _ => self.host.refuse(number, &Error::NotHoldingTheClock.to_string()),
                }
            }
        }
    }

    /// What a robot that this program drives is doing, for every session.
    pub fn tell(&mut self, telemetry: Telemetry) { self.host.tell_all(telemetry) }
    /// What a robot that this program drives tells the others.
    pub fn post(&mut self, post: &Post) { self.host.post(post) }
    /// What robots that are driven elsewhere have told since the last call. For this program's own board.
    pub fn posted(&mut self) -> Vec<Post> { std::mem::take(&mut self.posted) }
}

fn welcome(simulation: &Simulation) -> Welcome {
    Welcome {
        time: simulation.clock().now(),
        step: simulation.clock().step(),
        robots: simulation.robot_names().map(str::to_owned).collect(),
        sensors: simulation.sensors().collect(),
    }
}

fn truth(simulation: &Simulation) -> GroundTruth {
    let truth = simulation.truth();
    GroundTruth {
        time: simulation.clock().now(),
        robots: truth.robots.iter().map(|robot| (robot.pose, robot.twist)).collect(),
        movers: truth.movers,
        targets: truth.targets,
        joints: truth.joints,
        fingerprint: simulation.fingerprint(),
    }
}
