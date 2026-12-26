use crate::search::{flat, high};
use crate::{Around, Error, Failure, Found, Goal, Result, Search, State, Trip};
use thunderjaw_control::{Following, Tracker};
use thunderjaw_core::{Bounds, Duration, Float, Occupancy, Path, Transform3, Vector3, VelocityCommand, angle_between};
use thunderjaw_planning::{DynamicWindow, Moving, Planner, Sight, Smooth, SpeedLimits, Why};

/// Takes a robot to a goal: finds a way, drives it, and finds another one when the world changes.
/// It holds settings only, so one navigator can take many robots at once. What changes on the
/// way is in a `Trip`.
pub struct Navigator<const D: usize = 2, T: Float = f64> {
    pub planner: Box<dyn Planner<D, T> + Send + Sync>,
    pub tracker: Box<dyn Tracker<T>>,
    /// Steers round what is on the way right now, such as people. Without it the robot stops for
    /// what the world shows, and looks for another way.
    pub window: Option<DynamicWindow<T>>,
    pub smooth: Option<Smooth<T>>,
    pub limits: SpeedLimits<T>,
    pub bounds: Bounds<D, T>, // no way leaves this box
    pub radius: T,            // m, of the robot
    /// Kept free all around it beyond that, since no robot is exactly on its path.
    pub room: T, // m
    /// Whether it can turn on the spot. A car cannot.
    pub pivots: bool,
    /// How far off its path the robot may be before it looks for a new one.
    pub off: T, // m
    /// How long it stays in one place, blocked or stuck, before it gives up.
    pub patience: Duration,
    /// How often it looks for a better way while the world changes, and for any way while blocked.
    pub refresh: Duration,
    /// How long a search may take when it runs beside the driving. The robot keeps to its present
    /// way for that long, and the new one begins there.
    pub lead: Duration,
    /// How many nodes one search may open.
    pub nodes: u64,
}

impl<const D: usize, T: Float> Navigator<D, T> {
    pub fn new(planner: impl Planner<D, T> + Send + Sync + 'static, tracker: impl Tracker<T> + 'static, radius: T, bounds: Bounds<D, T>) -> Self {
        Self {
            planner: Box::new(planner),
            tracker: Box::new(tracker),
            window: None,
            smooth: Some(Smooth::default()),
            limits: SpeedLimits::default(),
            bounds,
            radius,
            room: T::lit(0.05),
            pivots: true,
            off: T::lit(0.3),
            patience: Duration::from_millis(10_000),
            refresh: Duration::from_millis(1000),
            lead: Duration::ZERO,
            nodes: 1_000_000,
        }
    }

    pub fn start(&self, goal: Goal<D, T>) -> Result<Trip<D, T>> {
        let numbers = goal.place.iter().chain(&goal.heading).chain([&goal.within, &goal.turned]);
        if !numbers.into_iter().all(|v| v.is_finite()) { return Err(Error::NotFinite) }
        if goal.heading.is_some() && !self.pivots { return Err(Error::CannotTurn) }
        let far = Transform3::from_translation(T::INFINITY, T::zero(), T::zero()); // the robot has not been anywhere yet
        Ok(Trip {
            goal, state: State::Searching, route: Some(self.planner.route()), way: None, pose: far, order: VelocityCommand::default(),
            changed: vec![], since: Duration::ZERO, at_once: true, unchecked: false, forget: false, no_way: None,
            still: Duration::ZERO, stood: far, searches: 0,
        })
    }

    /// Another goal for a robot that is under way. It drives on while it turns to the new one.
    pub fn redirect(&self, trip: &mut Trip<D, T>, goal: Goal<D, T>) -> Result<()> {
        let next = self.start(goal)?;
        *trip = Trip { pose: trip.pose, order: trip.order, way: trip.way.take(), stood: trip.stood, still: trip.still, searches: trip.searches, ..next };
        Ok(())
    }

    /// One step that does everything: looks around, searches if it has to, and drives. A search
    /// makes the step a long one, which does not matter in a simulation.
    pub fn step(&self, trip: &mut Trip<D, T>, pose: &Transform3<T>, around: &Around<D, T>, dt: Duration) -> Result<VelocityCommand<T>> {
        self.look(trip, pose, around, dt)?;
        if let Some(search) = self.search(trip) { self.take(trip, search.run(self, around.world)) }
        self.steer(trip, around, dt)
    }

    /// The same without searching, so it is always quick. Ask `search` after every step.
    pub fn drive(&self, trip: &mut Trip<D, T>, pose: &Transform3<T>, around: &Around<D, T>, dt: Duration) -> Result<VelocityCommand<T>> {
        self.look(trip, pose, around, dt)?;
        self.steer(trip, around, dt)
    }

    /// The search that the trip needs now, if it needs one. Run it anywhere, and give what it
    /// finds to `take`. Until then the trip asks for no other.
    pub fn search(&self, trip: &mut Trip<D, T>) -> Option<Search<D, T>> {
        let waits = matches!(trip.state, State::Searching | State::Blocked);
        let again = trip.since >= self.refresh && (waits || !trip.changed.is_empty());
        if trip.state.is_over() || trip.state == State::Turning || !(trip.at_once || again) { return None }
        let mut route = trip.route.take()?;
        // Asked again with nothing new, the answer would be the same. The world may have changed
        // without a word.
        if trip.forget || waits && trip.changed.is_empty() { route = self.planner.route() }
        let only_better = trip.state == State::Driving && !trip.at_once;
        let kept = match &trip.way {
            Some(way) if way.off() <= self.off && way.left() > T::lit(END) => {
                let speed = trip.order.forward.hypot(trip.order.sideways).hypot(trip.order.up);
                rest(way, way.done() + speed * self.lead.as_secs())
            }
            _ => vec![high(&flat::<D, T>(&trip.pose.translation))],
        };
        let order = Vector3::new(trip.order.forward, trip.order.sideways, trip.order.up);
        let speed = trip.pose.direction_to_parent(order).norm();
        let velocity = if let [.., before, last] = kept[..] && last != before { (last - before).normalize() * speed } else { trip.pose.direction_to_parent(order) };
        (trip.at_once, trip.forget, trip.since) = (false, false, Duration::ZERO);
        trip.searches += 1;
        let changed = std::mem::take(&mut trip.changed);
        Some(Search { route, kept, velocity, goal: trip.goal.place, within: trip.goal.within, changed, only_better })
    }

    pub fn take(&self, trip: &mut Trip<D, T>, found: Found<D, T>) {
        trip.route = Some(found.route);
        if trip.state.is_over() { return }
        match found.way {
            Ok(places) => {
                trip.no_way = None;
                let way = self.onto(trip, places);
                if found.only_better && trip.state == State::Driving {
                    let present = trip.way.as_ref().and_then(|way| self.onto(trip, rest(way, way.length())));
                    let time = |way: &Option<Following<T>>| way.as_ref().and_then(|way| way.path().duration()).map_or(0.0, |time| time.as_secs());
                    if time(&way) > time(&present) * 0.9 { return }
                }
                (trip.way, trip.state) = (way, State::Driving);
                trip.unchecked = !trip.changed.is_empty();
            }
            Err(Why::CellSize) => trip.state = State::Failed(Failure::NoWay(Why::CellSize)),
            Err(_) if found.only_better && trip.state == State::Driving => {} // the present way will do
            Err(why) => (trip.state, trip.no_way, trip.forget) = (State::Blocked, Some(why), matches!(why, Why::Budget | Why::StartBlocked)),
        }
    }

    /// What has changed, where the robot is, and what follows from that.
    fn look(&self, trip: &mut Trip<D, T>, pose: &Transform3<T>, around: &Around<D, T>, dt: Duration) -> Result<()> {
        if !pose.translation.iter().chain(pose.rotation.coords.iter()).all(|v| v.is_finite()) { return Err(Error::NotFinite) }
        if dt < Duration::ZERO { return Err(Error::Backwards) }
        // On the ground the height does not count, which GPS may give from the level of the sea.
        let pose = &Transform3::new(pose.rotation, high(&flat::<D, T>(&pose.translation)));
        trip.pose = *pose;
        trip.since = trip.since + dt;
        if trip.state.is_over() { return Ok(()) }
        trip.changed.extend_from_slice(around.changed);

        let moved = (pose.translation - trip.stood.translation).norm() > T::lit(0.1);
        let turned = angle_between(trip.stood.to_planar().angle, pose.to_planar().angle).abs() > T::lit(0.2);
        if moved || turned { (trip.stood, trip.still) = (*pose, Duration::ZERO) } else { trip.still = trip.still + dt }
        // One that has a way gets the time to set out, however little patience there is.
        let patience = if trip.state == State::Blocked { self.patience } else { self.patience.max(Duration::from_millis(2000)) };
        if trip.still >= patience && trip.route.is_some() {
            trip.state = State::Failed(trip.no_way.map_or(Failure::Stuck, Failure::NoWay));
            return Ok(());
        }

        if let Some(way) = &mut trip.way {
            way.locate(&pose.translation)?;
            let changed = if trip.unchecked { &trip.changed[..] } else { around.changed };
            if let Some((far, told)) = self.first_block(way, around.world, changed) {
                let free = rest(way, far);
                trip.way = self.onto(trip, free); // it can still stop in front of it
                (trip.state, trip.at_once, trip.forget) = (State::Blocked, true, trip.forget || !told);
            } else {
                // One that has come to a stand beside its path gets a new one, from where it is.
                let waits = trip.still >= Duration::from_millis(500) && trip.since >= Duration::from_millis(500);
                trip.at_once |= way.off() > if waits { self.room * T::lit(2.0) } else { self.off };
            }
            trip.unchecked = false;
        }
        // Where it waits it stands still, and does not creep on after every wrong pose.
        if trip.state == State::Blocked && trip.way.as_ref().is_some_and(|way| way.left() <= T::lit(END)) { trip.way = None }
        // One that cannot creep, as on legs, comes to a stand a little before the end.
        let near = trip.still >= Duration::from_millis(500) && (flat(&pose.translation) - trip.goal.place).norm() <= trip.goal.within;
        let at_end = near || trip.way.as_ref().is_none_or(|way| way.left() <= T::lit(END));
        if trip.state == State::Driving && at_end {
            if (flat(&pose.translation) - trip.goal.place).norm() > trip.goal.within {
                trip.at_once = true;
            } else {
                trip.state = if trip.goal.heading.is_some() { State::Turning } else { State::Arrived };
            }
        }
        Ok(())
    }

    fn steer(&self, trip: &mut Trip<D, T>, around: &Around<D, T>, dt: Duration) -> Result<VelocityCommand<T>> {
        let mut order = VelocityCommand::default();
        match (trip.state, &mut trip.way, trip.goal.heading) {
            (State::Driving | State::Blocked, Some(way), _) => {
                order = self.tracker.step(way, &trip.pose, dt)?;
                if let Some(window) = &self.window
                    && let Some(other) = self.sidestep(window, way, &trip.pose, trip.order, around, dt)
                {
                    order = other;
                }
            }
            (State::Turning, _, Some(heading)) => {
                let left = angle_between(trip.pose.to_planar().angle, heading);
                if left.abs() <= trip.goal.turned { trip.state = State::Arrived } else {
                    order.turn = (left * T::lit(2.0)).clamp(-self.limits.turn, self.limits.turn);
                }
            }
            _ => {}
        }
        trip.order = order;
        Ok(order)
    }

    /// Another way to move for now, if something will be in the way of a robot that keeps to its path,
    /// or if it has left it.
    fn sidestep(&self, window: &DynamicWindow<T>, way: &Following<T>, pose: &Transform3<T>, velocity: VelocityCommand<T>, around: &Around<D, T>, dt: Duration) -> Option<VelocityCommand<T>> {
        let sight = Sight { world: around.world, points: around.points, tracks: around.tracks };
        let ticks = window.ahead.as_nanos() / window.tick.as_nanos().max(1);
        let mut far = way.done();
        let places = (0..ticks).map(|_| {
            far += way.at(far).speed.max(T::lit(0.05)) * window.tick.as_secs();
            flat::<D, T>(&way.at(far).point)
        });
        // Beside its path it might cut a corner on the way back, which the tracker does not see.
        let beside = way.off() > self.room * T::lit(2.0);
        if !beside && window.room_along(places, self.radius, &sight) >= window.room { return None }
        // As far along the way as it can go straight to. Behind the corner of a door it would stand
        // before the wall, since nothing that it can do in the next moments brings it nearer.
        let far = (self.limits.top * window.ahead.as_secs()).max(T::one());
        let here = flat::<D, T>(&pose.translation);
        let ahead = |part: i32| way.at(way.done() + far * T::lit(f64::from(part) / 8.0)).point;
        let straight = |place: &Vector3<T>| around.world.is_sweep_free(&here, &flat(place), self.radius);
        let aim = (2..=8).rev().map(ahead).find(straight).unwrap_or_else(|| ahead(1));
        // Half of the room that its path has is left to walls, or it would graze a corner that it
        // turns round. What moves has a size with some room in it already.
        let spare = self.room * T::lit(0.5);
        let robot = Moving { pose: *pose, velocity, radius: self.radius + spare };
        let window = DynamicWindow { size: window.size - spare, ..*window };
        Some(window.choose(&robot, &flat(&aim), &self.limits, &sight, dt).order)
    }

    /// How far along its way something stands, and whether the map had said that it changed
    /// there. The whole way is looked at where the map changed. The next few metres are always
    /// looked at, so the robot also stops for what nobody told it about.
    fn first_block(&self, way: &Following<T>, world: &dyn Occupancy<D, T>, changed: &[Bounds<D, T>]) -> Option<(T, bool)> {
        let reach = self.radius + self.room * T::lit(0.5); // less than was planned with, so that rounding is no block
        let top = self.limits.top;
        let soon = way.done() + top * top / (self.limits.slow_down * T::lit(2.0)) + top; // to a stop, and a second more
        let (mut far, mut tight) = (T::zero(), true);
        for two in way.path().poses.windows(2) {
            let long = (two[1].translation - two[0].translation).norm();
            let start = far;
            far += long;
            if far <= way.done() { continue }
            let (from, to) = (flat(&two[0].translation), flat(&two[1].translation));
            let told = changed.iter().any(|area| area.grown(reach).may_meet(&from, &to));
            if start > soon && !told { continue }
            // Out of a tight place it may go as long as it gets no tighter.
            tight = tight && !world.is_sweep_free(&from, &from, reach);
            let free = if tight { world.clearance(&to) >= world.clearance(&from) } else { world.is_sweep_free(&from, &to, reach) };
            if !free { return Some((start.max(way.done()), told)) }
        }
        None
    }

    /// Puts the robot on a way at the speed it has now. Nothing if that way is already at its end.
    fn onto(&self, trip: &Trip<D, T>, mut places: Vec<Vector3<T>>) -> Option<Following<T>> {
        places.dedup_by(|b, a| (*b - *a).norm() <= T::lit(1e-4));
        let bare = |places: &[Vector3<T>]| Path { speeds: Some(vec![T::zero(); places.len()]), ..Path::through(places) };
        let mut way = Following::new(bare(&places)).ok()?;
        way.locate(&trip.pose.translation).ok()?;
        let mut places = rest(&way, way.length());
        // A way sets out at a speed of zero. One that begins a little ahead of the robot would
        // leave it creeping there, so it begins at the robot.
        if way.done() == T::zero() { places[0] = trip.pose.translation }
        if way.left() <= T::lit(END) { return None }
        let order = Vector3::new(trip.order.forward, trip.order.sideways, trip.order.up);
        let along = (places[1] - places[0]).normalize();
        let now = trip.pose.direction_to_parent(order).dot(&along).max(T::zero());
        Following::new(self.limits.along(&Path::through(&places), now, T::zero())).ok()
    }
}

/// A path with less than this left is driven.
const END: f64 = 0.01; // m

/// The places of a way from the robot on, up to so many metres from its start.
pub(crate) fn rest<T: Float>(way: &Following<T>, until: T) -> Vec<Vector3<T>> {
    let (from, until, mut far) = (way.done(), until.min(way.length()).max(way.done()), T::zero());
    let mut places = vec![way.at(from).point];
    for two in way.path().poses.windows(2) {
        far += (two[1].translation - two[0].translation).norm();
        if far > from && far < until { places.push(two[1].translation) }
    }
    places.push(way.at(until).point);
    places
}
