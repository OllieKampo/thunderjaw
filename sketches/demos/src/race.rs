use crate::{Demo, Result};
use serde::{Deserialize, Serialize};
use std::fmt;
use thunderjaw::control::{Following, PurePursuit};
use thunderjaw::nav::{Around, Goal, Navigator, Trip};
use thunderjaw::planning::{
    AStar, Budget, DStarLite, Inflated, Outcome, Plan, Planner, Prm, Request, Route, Rrt, RrtStar, Smooth, SpeedLimits, Step, ThetaStar,
};
use thunderjaw::sim::{Run, Scenario, Simulation, Solid, World};
use thunderjaw::{Action, Bounds, Duration, Occupancy, Path, Point2, RobotId, Time, Transform3, Vector2};

/// Planners that look for a way through one place, side by side. Then a wall falls across the way
/// of the first of them, and they look again. The robot takes the way that is quickest to drive.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PlannerRace {
    pub planners: Vec<Racer>,
    pub radius: f64, // m, of the robot
    pub room: f64,   // m, kept free beyond that
    pub wall: Option<Wall>,
    /// When the robot sets off. Until then the planners have the stage.
    pub off: Duration,
    pub limits: SpeedLimits,
    pub tracker: PurePursuit,
}

/// A planner by name, so that a file can hold it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Racer { AStar(AStar), ThetaStar(ThetaStar), DStarLite(DStarLite), Rrt(Rrt), RrtStar(RrtStar), Prm(Prm) }

/// The wall that falls in the headless race. In the app the viewer draws one.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Wall {
    pub after: Duration,
    pub long: f64, // m
    /// How far along the first way that was found, from 0 at the start to 1 at the goal.
    pub along: f64,
}

impl Default for PlannerRace {
    fn default() -> Self {
        let planners = vec![
            Racer::AStar(AStar::default()), Racer::ThetaStar(ThetaStar::default()), Racer::DStarLite(DStarLite::default()),
            Racer::Rrt(Rrt::default()), Racer::RrtStar(RrtStar::default()), Racer::Prm(Prm::default()),
        ];
        let wall = Some(Wall { after: Duration::from_millis(1000), long: 1.5, along: 0.25 });
        Self { planners, radius: 0.3, room: 0.05, wall, off: Duration::from_millis(2000), limits: SpeedLimits::default(), tracker: PurePursuit::default() }
    }
}

impl Racer {
    pub fn planner(self) -> Box<dyn Planner<2> + Send + Sync> {
        match self {
            Self::AStar(it) => Box::new(it),
            Self::ThetaStar(it) => Box::new(it),
            Self::DStarLite(it) => Box::new(it),
            Self::Rrt(it) => Box::new(it),
            Self::RrtStar(it) => Box::new(it),
            Self::Prm(it) => Box::new(it),
        }
    }
}

impl fmt::Display for Racer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::AStar(_) => "A*", Self::ThetaStar(_) => "Theta*", Self::DStarLite(_) => "D* Lite",
            Self::Rrt(_) => "RRT", Self::RrtStar(_) => "RRT*", Self::Prm(_) => "PRM",
        })
    }
}

/// One planner in the race, and all there is to draw of it.
pub struct Lane {
    pub racer: Racer,
    route: Box<dyn Route<2> + Send>,
    /// Every node of its last search, in the order they were opened. An app shows as many of them
    /// as fit in a frame, the same number for all, and so the searches run side by side.
    pub steps: Vec<Step<2>>,
    pub outcome: Option<Outcome<2, f64>>,
    pub path: Option<Path>, // smoothed, with speeds
    pub room: Option<f64>,  // m, between the robot and the nearest wall, where that is least
    pub seconds: f64,       // that the search took, if there is a clock
}

impl Lane {
    pub fn plan(&self) -> Option<&Plan<2>> { self.outcome.as_ref()?.as_ref().ok() }
    /// Seconds from the start to the goal.
    pub fn drive(&self) -> Option<f64> { self.path.as_ref()?.duration().map(|time| time.as_secs()) }
}

/// The race on its way.
pub struct Race {
    settings: PlannerRace,
    run: Run,
    robot: RobotId,
    area: Bounds<2>,
    pub lanes: Vec<Lane>,
    pub request: Option<Request<2>>,
    /// The lane whose way is driven, and the trip along it.
    pub winner: Option<usize>,
    driving: Option<(Navigator, Trip)>,
    fallen: bool,
    room: f64, // m, the least there was around the robot
    /// What time it is, in seconds from anywhere. A page in a browser puts its own clock here.
    pub clock: fn() -> f64,
}

const TICK: Duration = Duration::from_millis(20);

impl PlannerRace {
    pub fn start(self, scenario: &Scenario, run: Run) -> Result<Race> {
        let size = scenario.world.generate.as_ref().ok_or("the race needs a generated world")?.size;
        let lanes = self.planners.iter().map(|&racer| Lane { racer, route: racer.planner().route(), steps: vec![], outcome: None, path: None, room: None, seconds: 0.0 });
        Ok(Race {
            lanes: lanes.collect(), settings: self, run, robot: RobotId(0), area: Bounds::new([0.0, 0.0], size), request: None,
            winner: None, driving: None, fallen: false, room: f64::INFINITY, clock,
        })
    }
}

impl Race {
    /// Lets every planner look, each with what it remembers. `changed` holds whatever is new in the world.
    fn search(&mut self, changed: &[Bounds<2>]) -> Result<()> {
        let Some(request) = &self.request else { return Ok(()) };
        let wide = self.settings.radius + self.settings.room;
        let world = Inflated::new(self.run.simulation().world(), wide);
        let changed: Vec<_> = changed.iter().map(|area| area.grown(wide)).collect();
        for lane in &mut self.lanes {
            lane.steps.clear();
            let began = (self.clock)();
            let outcome = lane.route.replan_watched(request, &changed, &world, &Budget::default(), &mut |step| lane.steps.push(step));
            lane.seconds = (self.clock)() - began;
            let limits = &self.settings.limits;
            lane.path = outcome.as_ref().ok().map(|plan| limits.along(&Smooth::default().path(plan, limits, &world), 0.0, 0.0));
            let clear = |pose: &Transform3| Occupancy::<2>::clearance(world.world, &pose.translation.xy().into());
            let poses = lane.path.iter().flat_map(|path| &path.poses);
            lane.room = poses.filter_map(clear).reduce(f64::min).map(|room| room - self.settings.radius);
            lane.outcome = Some(outcome);
        }
        let optimum = best(request, &world, &self.lanes);
        let time = if self.fallen { "again" } else { "first" };
        let of = |lane: &Lane, what: &str| format!("{time}: {} {what}", lane.racer);
        for lane in &self.lanes {
            let Some(plan) = lane.plan() else { continue };
            self.run.note(&of(lane, "opened"), plan.stats.opened as f64)?;
            self.run.note(&of(lane, "length"), plan.length)?;
            if let Some(room) = lane.room { self.run.note(&of(lane, "clearance"), room)? }
            if let Some(best) = optimum { self.run.note(&of(lane, "longer than the best"), plan.length / best - 1.0)? }
            if let (Racer::AStar(AStar { weight: 1.0, .. }), Some(best)) = (lane.racer, optimum) { self.run.note("A* off the best", (plan.cost - best).abs())? }
        }
        let ways = self.lanes.iter().filter(|lane| lane.plan().is_some()).count();
        self.run.note("ways found", ways as f64)?;
        Ok(())
    }

    /// Across the first way there is, as near to where it was asked for as leaves another way open.
    fn across(&self, wall: Wall) -> Option<Solid> {
        let (request, path) = (self.request.as_ref()?, self.lanes.iter().find_map(|lane| lane.path.clone())?);
        let way = Following::new(path).ok()?;
        let world = self.run.simulation().world();
        (0..15).find_map(|i| {
            let share = wall.along + 0.02 * f64::from(if i % 2 == 0 { i } else { -i });
            let at = way.at(share * way.length());
            let wall = Solid::block([0.1, wall.long, 1.0], at.point.x, at.point.y, at.heading);
            let mut later = world.clone();
            later.add(wall);
            let wide = Inflated::new(&later, self.settings.radius + self.settings.room);
            AStar::default().plan(request, &wide, &Budget::default()).is_ok().then_some(wall)
        })
    }

    fn set_off(&mut self) -> Result<()> {
        let quicker = |a: &usize, b: &usize| self.lanes[*a].drive().partial_cmp(&self.lanes[*b].drive()).expect("both have one");
        self.winner = (0..self.lanes.len()).filter(|&i| self.lanes[i].drive().is_some()).min_by(quicker);
        let (Some(winner), Some(request)) = (self.winner, &self.request) else { return Ok(()) };
        let mut navigator = Navigator::new(DStarLite::default(), self.settings.tracker, self.settings.radius, self.area);
        navigator.planner = self.lanes[winner].racer.planner();
        (navigator.limits, navigator.room) = (self.settings.limits, self.settings.room);
        let trip = navigator.start(Goal::at(request.goal.coords.into()))?;
        self.driving = Some((navigator, trip));
        Ok(())
    }

    pub fn trip(&self) -> Option<&Trip> { self.driving.as_ref().map(|(_, trip)| trip) }
}

impl Demo for Race {
    fn step(&mut self) -> Result<bool> {
        let report = self.run.advance(TICK)?;
        let now = report.time - Time::ZERO;
        let pose = pose(self.run.simulation(), self.robot);
        for (_, order) in &report.asked {
            let Some(goal) = Goal::<2>::of(order) else { continue };
            self.request = Some(Request { start: pose.translation.xy().into(), goal: goal.place, bounds: self.area, tolerance: 0.0 });
            self.search(&[])?;
        }
        if let Some(wall) = self.settings.wall && !self.fallen && now >= wall.after {
            self.fallen = true;
            if let Some(wall) = self.across(wall) { self.run.put(wall)? }
        }
        let changed: Vec<_> = report.put.iter().map(outline).collect();
        if !changed.is_empty() && self.driving.is_none() { self.search(&changed)? }
        if self.driving.is_none() && now >= self.settings.off { self.set_off()? }

        let world = self.run.simulation().world();
        self.room = self.room.min(Occupancy::<2>::clearance(world, &pose.translation.xy().into()).unwrap_or(f64::INFINITY) - self.settings.radius);
        let Some((navigator, trip)) = &mut self.driving else { return Ok(self.winner.is_some() || now < self.settings.off) };
        let order = navigator.step(trip, &pose, &Around::new(world).changed(&changed), TICK)?;
        self.run.send(self.robot, Action::Velocity(order))?;
        if trip.state().is_over() {
            self.run.note("room", self.room)?;
            self.run.note("seconds", now.as_secs())?;
        }
        Ok(!trip.state().is_over())
    }
    fn run(&self) -> &Run { &self.run }
    fn run_mut(&mut self) -> &mut Run { &mut self.run }
}

/// What the way costs on the cells that A* walks along. D* Lite looks for it from the other end with
/// code of its own, so the two only agree if both are right.
fn best(request: &Request<2>, world: &Inflated<&World>, lanes: &[Lane]) -> Option<f64> {
    let cell = lanes.iter().find_map(|lane| if let Racer::AStar(it) = lane.racer { Some(it.cell) } else { None })?;
    DStarLite { cell }.plan(request, world, &Budget::default()).ok().map(|plan| plan.cost)
}

fn pose(simulation: &Simulation, robot: RobotId) -> Transform3 { simulation.robot(robot).expect("it was just made").state().pose }

/// The part of the floor that a solid stands on, or above.
fn outline(solid: &Solid) -> Bounds<2> {
    let half = Vector2::new(solid.extent(&thunderjaw::Vector3::x()), solid.extent(&thunderjaw::Vector3::y()));
    let middle = Point2::from(solid.at.translation.xy());
    Bounds { low: middle - half, high: middle + half }
}

#[cfg(not(target_family = "wasm"))]
fn clock() -> f64 {
    static BEGAN: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    BEGAN.get_or_init(std::time::Instant::now).elapsed().as_secs_f64()
}
#[cfg(target_family = "wasm")]
fn clock() -> f64 { 0.0 }
