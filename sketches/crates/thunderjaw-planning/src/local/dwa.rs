use crate::SpeedLimits;
use thunderjaw_core::{Duration, Float, Occupancy, Point, TrackedObject, Transform3, Vector3, VelocityCommand, angle_between};

/// Picks how to move for the next moment, so that a robot gets on without touching what it sees.
/// It tries many ways to go on, looks where each would lead, and takes the quickest. After Fox,
/// Burgard and Thrun (1997), who hold one velocity for as long as they look ahead. Here a robot
/// turns first and goes straight after, or it would never leave a spot where it has to turn
/// around. It looks a few seconds ahead and no further, so it needs a place to aim for, such as
/// one a little way along a path.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, bound = "", deny_unknown_fields))]
pub struct DynamicWindow<T: Float = f64> {
    pub ahead: Duration, // how far it looks
    pub tick: Duration,  // and in which steps
    pub back: T,     // m/s, how fast it may back away. Zero if it cannot see behind it
    pub sideways: T, // m/s, zero for wheels that do not slide
    pub up: T,       // m/s, zero on the ground
    pub circle: T,   // m, the radius of the smallest circle it can drive. Zero if it turns on the spot
    pub turn_up: T,  // rad/s², how quickly it starts and stops turning
    /// What a tracked thing is taken to measure, from its middle, since a track does not tell. A
    /// person in mid-stride reaches 0.4 m.
    pub size: T, // m
    /// Nearer than this to anything it would rather not be, and `price` says how much rather: so
    /// many seconds of detour for each second it does not have to spend all but touching.
    pub room: T, // m
    pub price: T,
    pub directions: usize, // to try, all the way round
    pub speeds: usize,     // to try in each, up to the fastest
}

/// A robot, as far as moving goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Moving<T: Float = f64> {
    pub pose: Transform3<T>,
    pub velocity: VelocityCommand<T>, // as it moves now
    pub radius: T,
}

/// Everything there is to run into.
#[derive(Clone, Copy)]
pub struct Sight<'a, const D: usize = 2, T: Float = f64> {
    /// What stands still.
    pub world: &'a dyn Occupancy<D, T>,
    /// What a lidar or a camera hits right now, in the world's frame. Those on a tracked thing
    /// are the track's business and left out.
    pub points: &'a [Point<T, D>],
    /// What moves, taken to go on as it does.
    pub tracks: &'a [TrackedObject<T>],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Choice<T: Float = f64> {
    pub order: VelocityCommand<T>,
    /// How near it will come to anything if things go on as they do.
    pub room: T, // m
    /// Nothing for as long as it looks ahead, or else when it would touch something.
    pub touches: Option<Duration>,
}

impl<T: Float> Default for DynamicWindow<T> {
    fn default() -> Self {
        let lit = T::lit;
        Self {
            ahead: Duration::from_millis(2500),
            tick: Duration::from_millis(100),
            back: lit(0.2),
            sideways: T::zero(),
            up: T::zero(),
            circle: T::zero(),
            turn_up: lit(4.0),
            size: lit(0.4),
            room: lit(0.3),
            price: lit(1.0),
            directions: 24,
            speeds: 5,
        }
    }
}

/// Forward, sideways, up and turn.
type Speeds<T> = [T; 4];

#[derive(Clone, Copy)]
struct Body<T: Float> {
    place: Vector3<T>,
    yaw: T,
    speeds: Speeds<T>,
}

/// One way to go on: turn to a direction, and then go straight.
#[derive(Clone, Copy)]
struct Try<T: Float> {
    along: Vector3<T>, // m/s forward, sideways and up
    yaw: T,
    rate: T, // rad/s
    /// Whether it turns on the spot before it goes.
    pivots: bool,
}

/// What stays the same while the velocities are tried.
struct Scene<'a, const D: usize, T: Float> {
    window: &'a DynamicWindow<T>,
    limits: &'a SpeedLimits<T>,
    world: &'a dyn Occupancy<D, T>,
    aim: Vector3<T>,
    points: Vec<Vector3<T>>,
    tracks: Vec<(Vector3<T>, Vector3<T>)>, // where it is and how it moves, in D dimensions
    radius: T,
    before: T, // the room at the start: a robot that touches something already may still get away
    /// Whether what moves may also stop anywhere on its way, as people do.
    wary: bool,
}

/// Where a velocity leads.
struct Lead<T: Float> {
    end: Body<T>,
    ticks: i64, // until it touches something or is at the aim, or as far as it looks
    there: bool, // at the aim
    room: T,    // the least on the way
    near: T,    // s, spent near something, and the nearer the more
}

impl<T: Float> Lead<T> {
    fn touches(&self, all: i64) -> bool { !self.there && self.ticks < all }
}

fn flat<const D: usize, T: Float>(place: &Vector3<T>) -> Vector3<T> { Vector3::from_fn(|i, _| if i < D { place[i] } else { T::zero() }) }

fn full<const D: usize, T: Float>(place: &Point<T, D>) -> Vector3<T> { Vector3::from_fn(|i, _| if i < D { place[i] } else { T::zero() }) }

impl<T: Float> DynamicWindow<T> {
    /// The velocity for the next `dt` of a robot that wants to get to `aim`.
    pub fn choose<const D: usize>(&self, robot: &Moving<T>, aim: &Point<T, D>, limits: &SpeedLimits<T>, sight: &Sight<D, T>, dt: Duration) -> Choice<T> {
        let v = &robot.velocity;
        let now = Body { place: flat::<D, T>(&robot.pose.translation), yaw: robot.pose.to_planar().angle, speeds: [v.forward, v.sideways, v.up, v.turn] };
        let mut scene = self.scene(now.place, full(aim), limits.top * self.ahead.as_secs() + robot.radius + self.room, robot.radius, limits, sight);
        scene.before = scene.still_room(&now.place).min(scene.moving_room(&now.place, T::zero()));

        let mut leads: Vec<_> = self.tries(&now, &scene.aim, limits).into_iter().map(|way| {
            let lead = scene.lead(now, |_, body| scene.speeds(&way, body, self.tick));
            (scene.seconds(&lead), way, lead)
        }).collect();
        leads.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        // The quickest from which it can still come to a stop in time, also when what moves stops in
        // its way. With somebody coming straight at it there is none, and then stepping aside has
        // to do that is safe if they go on. If that does not exist either it stops.
        let hold = 1 + dt.as_nanos() / self.tick.as_nanos().max(1);
        let still = [T::zero(); 4];
        let safe = [true, false].into_iter().find_map(|wary| {
            scene.wary = wary;
            leads.iter().position(|(_, way, _)| {
                let stop = scene.lead(now, |tick, body| if tick < hold { scene.speeds(way, body, self.tick) } else { still });
                !stop.touches(scene.ticks()) || stop.end.speeds == still
            })
        });
        // Too late to stop, but maybe not to swerve.
        let clear = || leads.iter().position(|(_, _, lead)| !lead.touches(scene.ticks()));
        let safe = safe.or_else(clear).map(|best| leads.swap_remove(best));
        let (wanted, lead) = safe.map_or_else(|| (still, scene.lead(now, |_, _| still)), |(_, way, lead)| (scene.speeds(&way, &now, dt), lead));
        let [forward, sideways, up, turn] = scene.next(&now.speeds, &wanted, dt.as_secs());
        Choice {
            order: VelocityCommand { forward, sideways, up, turn },
            room: lead.room,
            touches: lead.touches(scene.ticks()).then(|| self.tick * lead.ticks),
        }
    }

    /// Every way to go on that it looks at.
    fn tries(&self, now: &Body<T>, aim: &Vector3<T>, limits: &SpeedLimits<T>) -> Vec<Try<T>> {
        let (zero, count) = (T::zero(), self.speeds.max(1));
        let to_aim = (aim.z - now.place.z).clamp(-self.up, self.up);
        // All the way round, counted from the aim: counted from where it faces they would turn with
        // it, and it could not carry on with what it had begun.
        let toward = (aim.y - now.place.y).atan2(aim.x - now.place.x);
        let round = (0..self.directions).map(|k| toward + T::two_pi() * T::lit(k as f64 / self.directions as f64));
        let turns: Vec<T> = round.map(|yaw| angle_between(now.yaw, yaw)).filter(|turn| *turn != zero).collect();
        let climbs = if self.up > zero { vec![to_aim, self.up, -self.up] } else { vec![zero] };
        let mut tries = vec![];
        for climb in climbs {
            let mut add = |forward: T, sideways: T, turn: T, rate: T, pivots: bool| {
                tries.push(Try { along: Vector3::new(forward, sideways, climb), yaw: now.yaw + turn, rate, pivots });
            };
            add(zero, zero, zero, limits.turn, false);
            if self.back > zero { add(-self.back, zero, zero, limits.turn, false) }
            for speed in (1..=count).map(|k| limits.top * T::lit(k as f64 / count as f64)) {
                add(speed, zero, zero, limits.turn, false);
                for turn in turns.iter().copied() {
                    // As tight as it can, slowing down for it, or in a wide curve at full speed.
                    add(speed, zero, turn, limits.turn, false);
                    let wide = limits.sideways / speed;
                    if wide < limits.turn { add(speed, zero, turn, wide, false) }
                    if self.circle == zero { add(speed, zero, turn, limits.turn, true) }
                    let slide = speed * turn.sin();
                    if slide.abs() <= self.sideways { add(speed * turn.cos(), slide, zero, limits.turn, false) }
                }
            }
        }
        tries
    }

    /// Everything in sight that is near enough to matter.
    fn scene<'a, const D: usize>(&'a self, from: Vector3<T>, aim: Vector3<T>, far: T, radius: T, limits: &'a SpeedLimits<T>, sight: &Sight<'a, D, T>) -> Scene<'a, D, T> {
        let secs = self.ahead.as_secs::<T>();
        let tracks = sight.tracks.iter().map(|track| {
            let speed = flat::<D, T>(&track.velocity);
            // A tracker never finds that something stands quite still. What may well be noise is
            // left out, or the robot would dodge people who only wait for it.
            let noise = (3..3 + D).fold(T::zero(), |sum, i| sum + track.covariance[(i, i)]);
            let sure = (T::one() - noise / speed.norm_squared().max(T::lit(1e-6))).max(T::zero());
            (flat::<D, T>(&track.position.coords), speed * sure)
        });
        let tracks: Vec<_> = tracks.filter(|(at, speed)| (at - from).norm() <= far + self.size + speed.norm() * secs).collect();
        let reach = self.size * T::lit(1.5); // a point on a tracked thing, whose track is a little off
        let own = |p: &Vector3<T>| tracks.iter().any(|(at, _)| (at - p).norm() <= reach);
        let points = sight.points.iter().map(full).filter(|p| (p - from).norm() <= far && !own(p)).collect();
        Scene { window: self, limits, world: sight.world, aim, points, tracks, radius, before: T::zero(), wary: false }
    }

    /// How near a robot that keeps to its path comes to what moves and to the points, given where
    /// it will be after each tick. A robot whose path is clear has nothing to steer around.
    pub fn room_along<const D: usize>(&self, places: impl IntoIterator<Item = Point<T, D>>, radius: T, sight: &Sight<D, T>) -> T {
        let limits = SpeedLimits::default();
        let mut scene = self.scene(Vector3::zeros(), Vector3::zeros(), T::INFINITY, radius, &limits, sight);
        scene.wary = true;
        let tick = self.tick.as_secs::<T>();
        let room = |(i, place): (usize, Point<T, D>)| {
            let place = full(&place);
            scene.points_room(&place).min(scene.moving_room(&place, tick * T::lit((i + 1) as f64)))
        };
        places.into_iter().enumerate().map(room).fold(T::INFINITY, |a, b| a.min(b))
    }
}

impl<const D: usize, T: Float> Scene<'_, D, T> {
    fn ticks(&self) -> i64 { self.window.ahead.as_nanos() / self.window.tick.as_nanos().max(1) }

    /// How long it takes to get to the aim this way: all that is lost by touching something, what
    /// is left at the end of what it looks at, and the turns that this still takes.
    fn seconds(&self, lead: &Lead<T>) -> T {
        let (window, limits, zero) = (self.window, self.limits, T::zero());
        let gone = window.tick.as_secs::<T>() * T::lit(lead.ticks as f64);
        let left = self.aim - lead.end.place;
        let long = left.norm();
        let toward = left.y.atan2(left.x);
        let (leftward, rightward) = self.blocked(&lead.end.place, &left, gone);
        // Out to one side of what is in the way, and back in. Without this the robot would stand
        // before a person for ever, because every step aside takes it no nearer.
        let turns = |out: T| angle_between(lead.end.yaw, toward + out).abs() + out.abs();
        let turns = turns(leftward).min(turns(-rightward));
        // An aim at the robot's feet is no reason to turn.
        let turns = turns * (left.xy().norm() / (limits.top * T::lit(0.5))).min(T::one());
        // To be there early is as good as to be stopped early is bad.
        let rest = window.ahead.as_secs::<T>() - gone;
        let lost = if lead.there { -rest } else { rest };
        lost + long / limits.top + (turns / limits.turn).max(zero) + lead.near * window.price
    }

    /// How far it has to turn aside, to the left and to the right, to get past everything that is
    /// still in the way from there to the aim. Zero for both if nothing is.
    fn blocked(&self, from: &Vector3<T>, left: &Vector3<T>, gone: T) -> (T, T) {
        let long = left.norm();
        let (mut leftward, mut rightward) = (T::zero(), T::zero());
        if long <= T::zero() { return (leftward, rightward) }
        let (along, across) = (left / long, Vector3::new(-left.y, left.x, T::zero()) / long);
        let going = along * self.limits.top;
        let points = self.points.iter().map(|p| (*p, Vector3::zeros(), T::zero()));
        let tracks = self.tracks.iter().map(|(at, speed)| (*at, *speed, self.window.size));
        // Where each of them is when it is nearest to a robot that goes on, seen from where it is now.
        let met = |(at, speed, size): (Vector3<T>, Vector3<T>, T)| {
            let (gap, closing) = (at + speed * gone - from, speed - going);
            let when = (-gap.dot(&closing) / closing.norm_squared().max(T::lit(1e-6))).clamp(T::zero(), long / self.limits.top);
            (gap + speed * when, (gap + closing * when).norm(), self.radius + size)
        };
        let all = points.chain(tracks).map(met);
        if all.clone().all(|(_, nearest, reach)| nearest >= reach) { return (leftward, rightward) }
        // From which angle to which it is in the way.
        let sides: Vec<(T, T)> = all.filter(|(there, _, reach)| there.norm() - *reach < long).map(|(there, _, reach)| {
            let far = there.norm();
            let half = if far > reach { (reach / far).asin() } else { T::frac_pi_2() };
            let middle = there.dot(&across).atan2(there.dot(&along));
            (middle - half, middle + half)
        }).collect();
        // Gaps too narrow for the robot join them to one.
        loop {
            let before = (leftward, rightward);
            for (low, high) in &sides {
                if *low < leftward && *high > -rightward {
                    (leftward, rightward) = (leftward.max(*high), rightward.max(-*low));
                }
            }
            if before == (leftward, rightward) { return (leftward.min(T::pi()), rightward.min(T::pi())) }
        }
    }

    /// Moves on tick by tick at the velocities that `wanted` asks for, as quickly as the robot gets
    /// to them, until it touches something.
    fn lead(&self, now: Body<T>, wanted: impl Fn(i64, &Body<T>) -> Speeds<T>) -> Lead<T> {
        let tick = self.window.tick.as_secs::<T>();
        let (mut body, mut least, mut known, mut near) = (now, T::INFINITY, T::zero(), T::zero());
        for i in 0..self.ticks() {
            let speeds = self.next(&body.speeds, &wanted(i, &body), tick);
            let yaw = body.yaw + speeds[3] * tick;
            let (sin, cos) = ((body.yaw + yaw) * T::lit(0.5)).sin_cos();
            let step = Vector3::new(speeds[0] * cos - speeds[1] * sin, speeds[0] * sin + speeds[1] * cos, speeds[2]) * tick;
            let next = Body { place: body.place + step, yaw, speeds };
            // What stands still cannot be nearer than it was, less the way made since.
            known -= step.norm();
            let time = tick * T::lit((i + 1) as f64);
            if known < self.window.room {
                known = self.still_room(&next.place);
            }
            let room = known.min(self.moving_room(&next.place, time));
            if room <= T::zero() && room < self.before {
                return Lead { end: body, ticks: i, there: false, room: T::zero(), near };
            }
            least = least.min(room);
            near += (T::one() - (room / self.window.room).clamp(T::zero(), T::one())) * tick;
            body = next;
            if (self.aim - body.place).norm() < T::lit(0.05) {
                return Lead { end: body, ticks: i + 1, there: true, room: least, near };
            }
        }
        Lead { end: body, ticks: self.ticks(), there: false, room: least, near }
    }

    /// The velocities that go with a way to go on, for a robot that has got as far as `body`.
    fn speeds(&self, way: &Try<T>, body: &Body<T>, dt: Duration) -> Speeds<T> {
        let left = angle_between(body.yaw, way.yaw);
        // No faster than it can stop turning in time.
        let stops = (left.abs() * self.window.turn_up * T::lit(1.6)).sqrt();
        let mut turn = way.rate.min(stops).min(left.abs() / dt.as_secs());
        let mut along = way.along;
        if way.pivots && left.abs() > T::lit(0.1) {
            along = Vector3::new(T::zero(), T::zero(), along.z);
        } else if along.xy().norm() * turn > self.limits.sideways {
            along *= self.limits.sideways / (along.xy().norm() * turn);
        }
        // Nor so fast that it cannot stop at the aim.
        let far = self.aim - body.place;
        let (sin, cos) = body.yaw.sin_cos();
        let toward = (along.x * cos - along.y * sin) * far.x + (along.x * sin + along.y * cos) * far.y + along.z * far.z;
        let most = (far.norm() * self.limits.slow_down * T::lit(1.8)).sqrt();
        if toward > T::zero() && along.norm() > most { along *= most / along.norm() }
        if self.window.circle > T::zero() { turn = turn.min(body.speeds[0].abs() / self.window.circle) }
        [along.x, along.y, along.z, turn * left.signum()]
    }

    fn next(&self, speeds: &Speeds<T>, wanted: &Speeds<T>, secs: T) -> Speeds<T> {
        std::array::from_fn(|i| {
            let slower = wanted[i].abs() < speeds[i].abs();
            let rate = if i == 3 { self.window.turn_up } else if slower { self.limits.slow_down } else { self.limits.speed_up };
            speeds[i] + (wanted[i] - speeds[i]).clamp(-rate * secs, rate * secs)
        })
    }

    fn world_room(&self, place: &Vector3<T>) -> T {
        let at = Point::<T, D>::from(std::array::from_fn(|i| place[i]));
        // A map that does not know how far it is only tells whether it is free.
        let unknown = || if self.world.is_sweep_free(&at, &at, self.radius) { self.window.room } else { -T::one() };
        self.world.clearance(&at).map_or_else(unknown, |clearance| clearance - self.radius)
    }

    fn points_room(&self, place: &Vector3<T>) -> T {
        self.points.iter().map(|p| (p - place).norm_squared()).fold(T::INFINITY, |a, b| a.min(b)).sqrt() - self.radius
    }

    /// To everything that stands still.
    fn still_room(&self, place: &Vector3<T>) -> T { self.world_room(place).min(self.points_room(place)) }

    fn moving_room(&self, place: &Vector3<T>, time: T) -> T {
        let tracks = self.tracks.iter().map(|(at, speed)| {
            let (gone, gap) = (speed * time, place - at);
            let when = if self.wary { (gap.dot(&gone) / gone.norm_squared().max(T::lit(1e-9))).clamp(T::zero(), T::one()) } else { T::one() };
            (gap - gone * when).norm() - self.window.size
        });
        tracks.fold(T::INFINITY, |a, b| a.min(b)) - self.radius
    }
}
