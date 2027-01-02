//! Where a script takes its robots, found while the window is open already.

use std::sync::Arc;
use std::thread::{self, JoinHandle};

use crate::watch::{self, Trail, Watch};
use thunderjaw_core::Point3;
use thunderjaw_sim::{Result, Run, Scenario};

/// How many steps are looked ahead, which is ten minutes in steps of 2 ms. In
/// the open that takes 30 ms for one robot. Where robots push against things
/// all the while it can take half a minute, so nothing waits for it.
const STEPS: u64 = 300_000;

/// Where the script takes each robot, if nobody else drives it.
pub(crate) struct Ways {
    pub(crate) trails: Vec<Trail>,
    /// Where each robot is as each of its orders comes.
    pub(crate) marks: Vec<Vec<Point3<f64>>>,
}

/// The same run, ahead of the one that is watched, on a thread of its own.
///
/// It has no sensors, which change nothing about where a robot goes that no
/// program drives, and take most of the time. When it is done says nothing
/// about the run that is watched, and changes nothing in it.
pub(crate) struct Ahead {
    work: Option<JoinHandle<Ways>>,
    /// Once this is gone, nobody asks for the work any more, and it stops.
    _wanted: Arc<()>,
}

impl Ahead {
    pub(crate) fn start(scenario: &Scenario) -> Result<Self> {
        let mut scenario = scenario.clone();
        scenario.pass.clear();
        for robot in &mut scenario.robots {
            robot.sensors.clear();
        }
        let run = Run::new(scenario)?;
        let watch = Watch::new(&run)?;
        let wanted = Arc::new(());
        let is_wanted = Arc::downgrade(&wanted);
        let work = thread::spawn(move || go(run, watch, || is_wanted.strong_count() > 0));
        Ok(Self {
            work: Some(work),
            _wanted: wanted,
        })
    }

    /// What was found, once: as soon as it is there, or after a wait for it.
    pub(crate) fn take(&mut self, wait: bool) -> Option<Ways> {
        let work = self.work.take_if(|work| wait || work.is_finished())?;
        Some(work.join().expect("no step panics"))
    }
}

#[cfg(test)]
impl Ahead {
    /// One that is done when this is given to it.
    pub(crate) fn of(ways: std::sync::mpsc::Receiver<Ways>) -> Self {
        Self {
            work: Some(thread::spawn(move || ways.recv().unwrap())),
            _wanted: Arc::new(()),
        }
    }
}

fn go(mut run: Run, mut watch: Watch, is_wanted: impl Fn() -> bool) -> Ways {
    let mut marks = vec![Vec::new(); watch.robots.len()];
    let mut before = Vec::new();
    for _ in 0..STEPS {
        before.clear();
        before.extend(watch::poses(&run));
        // One that cannot go on ends there, and will say why as it is played.
        if !is_wanted() || run.is_over() || run.step().is_err() {
            break;
        }
        for (robot, _) in &run.simulation().report().orders {
            let robot = usize::from(robot.0);
            marks[robot].push(before[robot].translation.into());
        }
        watch.look(&run);
    }
    let trails = watch.robots.into_iter().map(|robot| robot.trail).collect();
    Ways { trails, marks }
}
