use crate::aside::{Aside, SLOW};
use crate::parked::{self, WithParked};
use crate::{Among, Around, Error, Explorer, Failure, Goal, Navigator, Outing, Result, State, Trip};
use std::sync::Arc;
use thunderjaw_core::{Action, Activity, Duration, Float, Occupancy, Point2, Post, Transform3, VelocityCommand};

/// Carries out whatever a robot is told: a speed, a goal, to explore, to stop. This is where the
/// orders of a person, a script or `thunderjaw-link` meet the `Navigator` and the `Explorer`. It
/// holds settings only, and what the robot is doing is in a `Shift`.
pub struct Pilot<T: Float = f64> {
    pub navigator: Arc<Navigator<2, T>>, // settings too, which others may use as well
    pub explorer: Explorer<T>,
}

/// What one robot is doing.
pub struct Shift<T: Float = f64> {
    job: Job<T>,
    held: Duration, // how long it has wanted to drive and stood
    aside: Option<Box<Aside<T>>>,
    parked: Vec<(Point2<T>, T)>, // other robots that stand about, and how wide they are
}

enum Job<T: Float> { Idle, Steered(VelocityCommand<T>), Trip(Box<Trip<2, T>>), Outing(Box<Outing<T>>) }

impl<T: Float> Default for Shift<T> {
    fn default() -> Self { Self { job: Job::Idle, held: Duration::ZERO, aside: None, parked: vec![] } }
}

/// What the robot knows at this moment.
pub struct Scene<'a, T: Float = f64> {
    pub pose: Transform3<T>,
    /// The map, which says what is unknown. Only exploring needs it.
    pub known: Option<&'a dyn Occupancy<2, T>>,
    pub around: Around<'a, 2, T>,
    /// The robots that it works with.
    pub among: Option<Among<'a, T>>,
}

impl<T: Float> Pilot<T> {
    pub fn new(navigator: impl Into<Arc<Navigator<2, T>>>) -> Self { Self { navigator: navigator.into(), explorer: Explorer::default() } }

    /// Takes an order, which ends whatever the robot was doing. One that it refuses changes nothing.
    /// A robot that is under way does not stop when it gets another goal.
    pub fn take(&self, shift: &mut Shift<T>, order: &Action<T>) -> Result<()> {
        match (order, &mut shift.job) {
            (Action::Stop, job) => *job = Job::Idle,
            (Action::Velocity(velocity), job) => *job = Job::Steered(*velocity),
            (Action::Explore, Job::Outing(_)) => return Ok(()),
            (Action::Explore, job) => *job = Job::Outing(Box::new(self.explorer.start())),
            (order, job) => {
                let goal = Goal::of(order).ok_or(Error::CannotDo)?;
                match job {
                    Job::Trip(trip) if !trip.state().is_over() => self.navigator.redirect(trip, goal)?,
                    job => *job = Job::Trip(Box::new(self.navigator.start(goal)?)),
                }
            }
        }
        (shift.held, shift.aside) = (Duration::ZERO, None);
        Ok(())
    }

    /// How to move for the next `dt`.
    pub fn step(&self, shift: &mut Shift<T>, scene: Scene<T>, dt: Duration) -> Result<VelocityCommand<T>> {
        let Scene { pose, known, around, mut among } = scene;
        let Self { navigator, explorer } = self;
        let mut changed = around.changed.to_vec();
        if let Some(among) = &among {
            shift.be_patient(among, &pose);
            changed.extend(parked::find(&mut shift.parked, among));
        }
        let parked = shift.parked.clone();
        let world = WithParked { world: around.world, parked: &parked };
        let around = Around { world: if parked.is_empty() { around.world } else { &world }, changed: &changed, ..around };
        if let Some(order) = self.give_way(shift, &pose, &around, among.as_mut(), dt)? { return Ok(order) }
        if let Job::Outing(outing) = &mut shift.job {
            let known = known.ok_or(Error::NoMap)?;
            let order = match among {
                Some(among) => explorer.step_among(outing, navigator, &pose, known, &around, among, dt),
                None => explorer.step(outing, navigator, &pose, known, &around, dt),
            }?;
            shift.wait(&order, dt);
            return Ok(order);
        }
        let tracks = among.as_ref().map_or_else(|| around.tracks.to_vec(), |among| among.tracks(around.tracks));
        let order = match &mut shift.job {
            Job::Trip(trip) => navigator.step(trip, &pose, &around.tracks(&tracks), dt)?,
            Job::Steered(velocity) => *velocity,
            _ => VelocityCommand::default(),
        };
        if let Some(among) = &mut among { among.tell(&pose, &order, navigator.radius, shift.trip(), None, vec![]) }
        shift.wait(&order, dt);
        Ok(order)
    }

    /// Moves out of the way of another robot, if the two would else wait for each other for ever.
    /// Only a robot that is under way or exploring does so. One that was told to stop stays there.
    fn give_way(&self, shift: &mut Shift<T>, pose: &Transform3<T>, around: &Around<2, T>, among: Option<&mut Among<T>>, dt: Duration) -> Result<Option<VelocityCommand<T>>> {
        let Some(among) = among else { return Ok(None) };
        // The search for a place looks at the world all around, so not at every step.
        let half = Duration::from_millis(500);
        let again = shift.held >= half * 2 && shift.held.div_steps(half) != (shift.held - dt).div_steps(half);
        if shift.aside.is_none() && again {
            let parked = matches!(&shift.job, Job::Outing(outing) if outing.is_done());
            shift.aside = Aside::from_the_way(&self.navigator, pose, around.world, among, shift.held, parked)?.map(Box::new);
        }
        let Some(aside) = &mut shift.aside else { return Ok(None) };
        if aside.is_over(among, &self.navigator, dt) {
            (shift.held, shift.aside) = (Duration::ZERO, None);
            // It is somewhere else now, and needs a way from there.
            match &mut shift.job { Job::Trip(trip) => trip.at_once = true, Job::Outing(outing) => if let Some(trip) = &mut outing.trip { trip.at_once = true }, _ => {} }
            return Ok(None);
        }
        let order = self.navigator.step(&mut aside.trip, pose, &around.tracks(&among.tracks(around.tracks)), dt)?;
        let target = if let Job::Outing(outing) = &shift.job { outing.target() } else { None };
        among.tell(pose, &order, self.navigator.radius, Some(&aside.trip), target, vec![]);
        Ok(Some(order))
    }
}

impl<T: Float> Shift<T> {
    /// While another robot moves close by, waiting for it is not being stuck.
    fn be_patient(&mut self, among: &Among<T>, pose: &Transform3<T>) {
        let trip = match (&mut self.aside, &mut self.job) { (Some(aside), _) => &mut aside.trip, (_, Job::Trip(trip)) => trip, (_, Job::Outing(outing)) => match &mut outing.trip { Some(trip) => trip, None => return }, _ => return };
        let here = (among.shared_to_map * *pose).translation;
        let moves = |post: &Post<T>| post.velocity.norm() > T::lit(SLOW) && (post.pose.translation - here).norm() < T::lit(3.0);
        if among.board.others(among.me, among.now).any(moves) { trip.still = Duration::ZERO }
    }

    /// Counts how long it has stood although it has somewhere to go.
    fn wait(&mut self, order: &VelocityCommand<T>, dt: Duration) {
        let wants = match &self.job {
            Job::Trip(trip) => matches!(trip.state(), State::Driving | State::Blocked),
            Job::Outing(_) => true,
            _ => false,
        };
        let stands = order.forward.hypot(order.sideways) < T::lit(SLOW);
        self.held = if wants && stands { self.held + dt } else { Duration::ZERO };
    }

    pub fn activity(&self) -> Activity<T> {
        match &self.job {
            Job::Idle => Activity::Idle,
            Job::Steered(_) => Activity::Steered,
            Job::Trip(trip) => {
                let status = trip.status();
                match status.state {
                    State::Searching | State::Driving | State::Turning => Activity::Driving { left: status.left, time: status.time },
                    State::Blocked => Activity::Blocked { left: status.left },
                    State::Arrived => Activity::Arrived,
                    State::Failed(Failure::Stuck) => Activity::Failed("it was told to drive and did not move".into()),
                    State::Failed(Failure::NoWay(why)) => Activity::Failed(format!("no way there: {why}")),
                }
            }
            Job::Outing(outing) if outing.is_done() => Activity::Explored,
            Job::Outing(outing) => Activity::Exploring { places: outing.frontiers().len() as u32 },
        }
    }

    /// The trip under way, to a goal or to the next place to look at, for drawing its path.
    pub fn trip(&self) -> Option<&Trip<2, T>> {
        match &self.job { Job::Trip(trip) => Some(trip), Job::Outing(outing) => outing.trip(), _ => None }
    }
    pub fn outing(&self) -> Option<&Outing<T>> { if let Job::Outing(outing) = &self.job { Some(outing) } else { None } }
}
