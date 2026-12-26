# Sketch 2: Simulator: world and robots

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

`thunderjaw-sim` moves robots through a world on a fixed clock. This page covers the world, the clock, every robot without joints, and one step of the whole simulation. Sensors are [chunk 3](03-simulator-sensors.md) and scenario files are [chunk 4](04-simulator-scenarios.md).

| Part | Lands in |
| --- | --- |
| World, clock, wheeled robots, `Simulation` | 0.2.0 |
| Targets | 0.3.0 |
| World generator | 0.4.0 |
| Quadrotor | 0.5.0 |
| Movers | 0.9.0 |

## World (`world.rs`)

A world is a list of simple shapes on a flat floor. All of its geometry is worked out in `f64`, so `World` needs no number type and one world answers questions in `f32`, `f64`, 2D and 3D.

```rust
// `Shape`, `Solid` and `SolidId` live in core since chunk 14, and are still offered here.

/// A simple shape, centred on its own origin and standing up along z.
#[non_exhaustive]
pub enum Shape<T: Float = f64> {
    Box { size: Vector3<T> },
    Sphere { radius: T },
    Cylinder { radius: T, height: T },
    Capsule { radius: T, height: T }, // the height includes both round ends
}

/// A shape and where it sits: in the world for a wall, in the body's frame for a robot.
pub struct Solid<T: Float = f64> {
    pub shape: Shape<T>,
    pub at: Transform3<T>,
}

pub struct SolidId(u32);
impl SolidId {
    pub const GROUND: Self = Self(u32::MAX); // the flat floor at z = 0
}

pub struct World {
    /// Each solid as given and as parry3d knows it, and parry's tree of bounding boxes. Copies
    /// of a world share this until one of them changes, so a copy costs nothing.
    solid: Arc<Geometry>,
    /// The heights that count when a 2D planner asks: from just above the floor to 1 m.
    pub band: (f64, f64),
}

pub struct RayHit<T: Float = f64> {
    pub range: T,
    pub normal: Vector3<T>,
    pub solid: SolidId,
}

pub struct Touch<T: Float = f64> {
    pub solid: SolidId,
    pub point: Point3<T>,
    pub normal: Vector3<T>, // out of the solid, toward the body
}

impl World {
    pub fn new() -> Self { /* an empty floor */ }
    pub fn add<T: Float>(&mut self, solid: Solid<T>) -> SolidId { /* ... */ }
    /// Moves a solid, as the movers do each step.
    pub fn place<T: Float>(&mut self, id: SolidId, at: Transform3<T>) { /* ... */ }
    pub fn solids(&self) -> impl Iterator<Item = (SolidId, &Solid<f64>)> { /* for drawing */ }

    /// The nearest thing along a ray. `direction` has length 1.
    pub fn cast_ray<T: Float>(
        &self,
        from: &Point3<T>,
        direction: &Vector3<T>,
        max_range: T,
    ) -> Option<RayHit<T>> {
        let ray = Ray::new(geom::vec(&from.coords), geom::vec(direction));
        let ground = Ground::HIT.cast_local_ray_and_get_normal(&ray, max_range.to_f64(), true);
        let ground = ground.map(|hit| (SolidId::GROUND, hit));
        let reach = ground.map_or(max_range.to_f64(), |(_, hit)| hit.time_of_impact);
        let solid = self.tree.find_best(
            reach,
            |node, best| node.cast_ray(&ray, best),
            |i, best| {
                let p = &self.placed[i as usize];
                p.shape.cast_ray_and_get_normal(&p.pose, &ray, best, true)
            },
        );
        let (solid, hit) = solid.map(|(i, hit)| (SolidId(i), hit)).or(ground)?;
        Some(RayHit { range: T::lit(hit.time_of_impact), normal: geom::vector(hit.normal), solid })
    }

    /// What a body at `pose` runs into, if anything. The deepest touch wins.
    pub fn touch<T: Float>(&self, body: &Solid<T>, pose: &Transform3<T>) -> Option<Touch<T>> {
        /* ... */
    }
}

/// In 3D a point is a point, and the floor counts.
impl<T: Float> Occupancy<3, T> for World { /* ... */ }

/// In 2D a point is an upright line through `band`, and the floor does not count.
impl<T: Float> Occupancy<2, T> for World {
    fn clearance(&self, point: &Point2<T>) -> Option<T> {
        let (line, at) = self.upright(point);
        let distance = |s: &Placed| {
            let apart = query::distance(&at, &line, &s.pose, &*s.shape);
            apart.expect("parry can measure every shape here").distance
        };
        Some(T::lit(self.nearest(&line.aabb(&at), distance)))
    }
    // is_free, is_segment_free, and first_hit, which sweeps the same line along the segment
}
```

`geom.rs` holds the conversions to parry3d's types and nothing else. parry's cylinder lies along y, so that file also stands it up.

## Clock and pace (`clock.rs`)

The clock counts whole steps. How fast those steps are run is a separate matter that belongs to whoever runs them, so pausing and fast-forwarding live in `Pacer`.

```rust
/// Simulation time, counted in whole steps so that it never drifts.
pub struct Clock { step: Duration, steps: i64 }

impl Clock {
    pub fn now(&self) -> Time { Time::ZERO + self.step * self.steps }

    /// How many steps lie between two readings of a sensor: 10 Hz on a 1 ms step gives 100.
    /// A rate that does not divide the step rate moves to the nearest one that does. One that
    /// would move by more than 5% is refused (chunk 3, N4).
    pub fn steps_between(&self, hz: f64) -> Result<i64> { /* ... */ }
    /// Counted from the step a sensor was mounted on.
    pub fn is_due(&self, since: i64, steps_between: i64) -> bool {
        (self.steps - since) % steps_between == 0
    }
}

/// Turns real time into whole steps, for the app and for `link`. The caller measures the real
/// time and passes it in, because no crate reads the wall clock.
pub struct Pacer { pub speed: f64, pub paused: bool, owed: Duration }

impl Pacer {
    pub fn command(&mut self, command: ClockCommand) { /* pause, resume, advance, speed */ }

    /// How many steps to run now. What is left over waits for the next call.
    pub fn steps(&mut self, elapsed: Duration, step: Duration) -> i64 {
        if !self.paused {
            let real = elapsed.as_nanos() as f64 * self.speed;
            self.owed = self.owed + Duration::from_nanos(real.round() as i64);
        }
        let steps = self.owed.div_steps(step);
        self.owed = self.owed - step * steps;
        steps
    }
}
```

## Robots (`robot/mod.rs`)

Every robot answers three calls. The robot of links and joints of 0.5.0 ([chunk 13](13-dynamics-without-contact.md)) is one more `Robot`, which is why `advance` is handed the world.

```rust
pub trait Robot<T: Float = f64>: Send {
    fn state(&self) -> &BodyState<T>;

    /// Takes an order. It stays in force until the next one.
    fn command(&mut self, action: &Action<T>) -> Result<()>;

    /// Refuses an order that it cannot carry out, as the order is given and not a step later.
    fn check(&self, action: &Action<T>) -> Result<()> { Ok(()) } // chunk 19

    /// Moves by one step, and says what it ran into.
    fn advance(&mut self, world: &World, dt: Duration) -> Result<Option<Touch<T>>>;
}

/// Where a robot truly is and how it truly moves. Sensors read this. Algorithms must not.
pub struct BodyState<T: Float = f64> {
    pub pose: Transform3<T>,      // world_to_body
    pub twist: Twist3<T>,         // in the body frame
    pub acceleration: Vector3<T>, // in the world frame, without gravity
}
```

## Wheeled robots (`robot/kinematic.rs`)

The three robots differ in one thing only: how an order becomes a velocity. That is the `Drive` trait, and `Kinematic` does the rest for all of them.

```rust
pub trait Drive<T: Float = f64>: Send {
    const NAME: &'static str = "kinematic robot"; // for error messages
    /// What it remembers from one step to the next. Most drives need only `()`.
    type State: Default + Send;

    /// The body's velocity over the next step, from the order and the velocity now.
    fn twist(
        &self,
        state: &mut Self::State,
        order: &VelocityCommand<T>,
        now: &Twist3<T>,
        dt: T,
    ) -> Result<Twist3<T>>;
}

/// A robot that moves exactly as its `Drive` says, and stops when it runs into something.
pub struct Kinematic<D: Drive<T>, T: Float = f64> {
    pub drive: D, // settings only
    remembered: D::State,
    body: Solid<T>, // in the body frame, clear of the floor
    order: VelocityCommand<T>,
    state: BodyState<T>,
}

impl<D: Drive<T>, T: Float> Robot<T> for Kinematic<D, T> {
    fn advance(&mut self, world: &World, dt: Duration) -> Result<Option<Touch<T>>> {
        let dt = dt.as_secs::<T>();
        let now = self.state;
        let twist = self.drive.twist(&mut self.remembered, &self.order, &now.twist, dt)?;
        // A steady velocity traces an arc, and `plus` follows the arc exactly.
        let pose = now.pose.plus(&(twist * dt));
        let touch = world.touch(&self.body, &pose);
        self.state = match touch {
            None => now.after(pose, twist, dt),
            Some(_) => now.after(now.pose, Twist3::zero(), dt), // stay put, at rest
        };
        Ok(touch)
    }
    // state, and command, which takes Velocity and Stop and refuses the rest
}
pub struct Limits<T: Float = f64> {
    pub speed: T,             // m/s
    pub acceleration: T,      // m/s²
    pub turn: T,              // rad/s
    pub turn_acceleration: T, // rad/s²
}

/// Moves `now` toward `wanted` by at most `step`.
fn approach<T: Float>(now: T, wanted: T, step: T) -> T {
    now + (wanted - now).clamp(-step, step)
}

/// Two driven wheels on one axle. `limits.speed` is the speed of a wheel's rim, so a robot at
/// full speed has to slow down to turn.
pub struct DiffDrive<T: Float = f64> {
    pub wheel_base: T,
    pub wheel_radius: T, // read by the wheel odometry
    pub limits: Limits<T>,
}

impl<T: Float> Drive<T> for DiffDrive<T> {
    type State = ();

    fn twist(&self, _: &mut (), order: &VelocityCommand<T>, now: &Twist3<T>, dt: T) -> Result<Twist3<T>> {
        let max = &self.limits;
        let turn = order.turn.clamp(-max.turn, max.turn);
        // Slowing both by the same share keeps the curve that was asked for.
        let rim = order.forward.abs() + turn.abs() * self.wheel_base * T::lit(0.5);
        let share = if rim > max.speed { max.speed / rim } else { T::one() };
        Ok(Twist3::planar(
            approach(now.linear.x, order.forward * share, max.acceleration * dt),
            T::zero(), // wheels do not slide sideways
            approach(now.angular.z, turn * share, max.turn_acceleration * dt),
        ))
    }
}

/// A car: the front wheels steer, so it cannot turn on the spot.
pub struct Ackermann<T: Float = f64> {
    pub wheel_base: T, // front axle to rear axle
    pub max_steer: T,
    pub steer_rate: T,
    pub limits: Limits<T>,
}

impl<T: Float> Drive<T> for Ackermann<T> {
    type State = T; // where the wheels point now

    fn twist(&self, steering: &mut T, order: &VelocityCommand<T>, now: &Twist3<T>, dt: T) -> Result<Twist3<T>> {
        let max = &self.limits;
        let speed = order.forward.clamp(-max.speed, max.speed);
        // The bicycle model, turned round: which angle gives the turn rate that was asked for?
        // Standing still, no angle does, so the wheels stay where they are.
        let wanted = if speed == T::zero() {
            *steering
        } else {
            (order.turn * self.wheel_base / speed).atan().clamp(-self.max_steer, self.max_steer)
        };
        *steering = approach(*steering, wanted, self.steer_rate * dt);
        let forward = approach(now.linear.x, speed, max.acceleration * dt);
        Ok(Twist3::planar(forward, T::zero(), forward * steering.tan() / self.wheel_base))
    }
}

/// Moves in any direction while turning, as on mecanum wheels.
pub struct Omni<T: Float = f64> { pub limits: Limits<T> }
// Its twist is the order, held within the limits.
```

## Quadrotor (`robot/quadrotor.rs`)

One rigid body with four rotors. It takes rotor thrusts directly, for control demos, or a velocity command, which an inner loop turns into thrusts. The design names Mahony, Kumar and Corke (2012) and Mellinger and Kumar (2011) as the sources.

```rust
pub struct Quadrotor<T: Float = f64> {
    pub mass: T,              // kg
    pub inertia: Vector3<T>,  // about the body's own axes
    pub arm: T,               // m, from the middle to each rotor
    pub torque_per_thrust: T, // m, how hard a rotor twists the body for each newton it lifts
    pub max_thrust: T,        // N, one rotor
    pub drag: T,              // N per m/s
    pub gains: FlightGains<T>, // velocity, attitude and rate gains, and the largest tilt
}

/// A quadrotor in the air: its settings, its order and where it is.
pub struct Flying<T: Float = f64> {
    pub craft: Quadrotor<T>,
    order: Order<T>,
    facing: T, // the heading that velocity mode holds
    state: BodyState<T>,
}

enum Order<T: Float> { Velocity(VelocityCommand<T>), Thrusts([T; 4]) }

impl<T: Float> Quadrotor<T> {
    /// The thrust and the three torques that the four rotors give together. Rotors sit at 45°
    /// to the body's axes, front left first and then anticlockwise.
    fn mixer(&self) -> Matrix<T, 4, 4> {
        let (a, k, one) = (self.arm * T::frac_pi_4().sin(), self.torque_per_thrust, T::one());
        Matrix::<T, 4, 4>::from_rows(&[
            [one, one, one, one].into(), // lift
            [a, a, -a, -a].into(),       // roll
            [-a, a, a, -a].into(),       // pitch
            [k, -k, k, -k].into(),       // yaw: neighbours spin opposite ways
        ])
    }

}

impl<T: Float> Flying<T> {
    /// Velocity in, rotor thrusts out.
    fn fly(&self, order: &VelocityCommand<T>) -> [T; 4] {
        let Quadrotor { mass, inertia, drag, gains, .. } = self.craft;
        let (pose, twist) = (&self.state.pose, &self.state.twist);
        let gravity = T::lit(GRAVITY);

        // 1. Which way should the body push to reach the velocity asked for? The order is level
        //    with the ground, whatever the tilt, and counts from the way the robot faces.
        let heading = Rotation::from_euler_angles(T::zero(), T::zero(), self.facing);
        let wanted = heading * Vector3::new(order.forward, order.sideways, order.up);
        let spin = Vector3::new(T::zero(), T::zero(), order.turn);
        let mut push = (wanted - self.state.velocity()) * gains.velocity
            + wanted * (drag / mass) // holds the speed against drag
            + spin.cross(&wanted); //              and leans into a turn
        push.z = (push.z + gravity).max(gravity * T::lit(0.2)); // never stops pushing up
        let level = push.xy().cap_magnitude(push.z * gains.max_tilt.tan());
        let push = Vector3::new(level.x, level.y, push.z);

        // 2. Tilt until the rotors point that way, still facing the same heading.
        let up = push.normalize();
        let left = up.cross(&(heading * Vector3::x())).normalize();
        let axes = Matrix::<T, 3, 3>::from_columns(&[left.cross(&up), left, up]);
        let target = /* the rotation with those axes */;
        let error = (pose.rotation.inverse() * target).scaled_axis();
        let turn = pose.rotation.inverse() * spin - twist.angular;
        let angular = error * gains.attitude + turn * gains.rate;

        // 3. Share it out between the rotors, within what each can lift.
        let lift = mass * push.dot(&pose.direction_to_parent(Vector3::z()));
        let torque = inertia.component_mul(&angular);
        let wanted = Vector::<T, 4>::new(lift, torque.x, torque.y, torque.z);
        let thrusts = self.craft.mixer().try_inverse().expect("four rotors, four directions") * wanted;
        thrusts.map(|t| t.clamp(T::zero(), self.craft.max_thrust)).into()
    }
}

impl<T: Float> Robot<T> for Flying<T> {
    fn advance(&mut self, world: &World, dt: Duration) -> Result<Option<Touch<T>>> {
        let dt = dt.as_secs::<T>();
        let now = self.state;
        let thrusts = /* fly(), or the thrusts it was given */;
        let Quadrotor { mass, inertia, drag, .. } = self.craft;
        let made = self.craft.mixer() * Vector::<T, 4>::from(thrusts);

        // Newton for the middle of the body, Euler for its turning. Velocities first and then
        // the pose, which is the semi-implicit Euler that dynamics uses as well.
        let lift = now.pose.direction_to_parent(Vector3::z() * made[0]);
        let velocity = now.velocity();
        let mut acceleration = (lift - velocity * drag) / mass;
        acceleration.z -= T::lit(GRAVITY);
        let velocity = velocity + acceleration * dt;

        let spin = now.twist.angular;
        let torque = Vector3::new(made[1], made[2], made[3]);
        let gyro = spin.cross(&inertia.component_mul(&spin));
        let spin = spin + (torque - gyro).component_div(&inertia) * dt;

        let step = Transform3::new(Rotation::from_scaled_axis(spin * dt), Vector3::zeros());
        let mut pose = now.pose * step;
        pose.translation += velocity * dt;
        /* then the same stop on touch as Kinematic */
    }
}
```

## Routes, targets and movers (`route.rs`, `target.rs`, `mover.rs`)

A target is a point that only the detection sensor sees. A mover is solid, so lidar and robots meet it. Both can follow a `Route`.

```rust
/// Where something is at each moment.
pub enum Route<T: Float = f64> {
    Straight { from: Point3<T>, velocity: Vector3<T> },
    /// Corners joined by straight lines, each with the time it is reached. The first is at zero.
    Corners { corners: Vec<(Duration, Point3<T>)>, looped: bool },
}
impl<T: Float> Route<T> {
    /// The position and velocity after some time on the route.
    pub fn at(&self, time: Duration) -> (Point3<T>, Vector3<T>) { /* ... */ }
}

pub struct Target<T: Float = f64> {
    pub position: Point3<T>,
    pub velocity: Vector3<T>,
    motion: TargetMotion<T>,
    age: Duration,
    rng: Rng, // its own stream, so adding a target never changes another one's path
}

pub enum TargetMotion<T: Float = f64> {
    /// Keeps its speed and its turn rate, apart from random pushes. `push` is the same number
    /// as the process noise of the tracker's motion model, so the two can be matched.
    Wander { turn: T, push: T }, // rad/s, and m/s per √s
    Route(Route<T>),
}

// The heart of Target::advance for Wander:
self.velocity = /* turned by turn * dt */;
let deviation = *push * dt.sqrt(); // √dt, so the wandering does not depend on the step
for axis in 0..2 {
    self.velocity[axis] += self.rng.gaussian(T::zero(), deviation);
}
self.position += self.velocity * dt;
/// Something solid that follows a route: a trolley, a door, a person.
pub struct Mover<T: Float = f64> {
    figure: Figure<T>,
    route: Route<T>,
    /// 0 follows the script whatever happens. 1 stops for a robot in its way.
    pub reactivity: T,
    clock: Duration, // time spent on the route, which runs slow while it gives way
    walked: T,       // m, which sets the swing of a person's legs
    pub position: Point3<T>, // with the velocity, its true track, for scoring trackers
    pub velocity: Vector3<T>,
    parts: Vec<SolidId>,
    // ...
}

pub enum Figure<T: Float = f64> {
    Solid(Solid<T>),
    /// A body and two legs that swing in step with the pace.
    Person { height: T },
}

impl<T: Float> Mover<T> {
    /// Moves along the route. `robots` are where the robots stood at the end of the last step,
    /// so the answer never depends on the order in which things move.
    fn advance(&mut self, robots: &[Point3<T>], dt: Duration, world: &mut World) {
        let pace = T::one() - self.reactivity * self.crowding(robots);
        self.clock = self.clock + /* dt * pace, in whole nanoseconds */;
        let (position, along) = self.route.at(self.clock);
        self.walked += (position - self.position).norm();
        self.velocity = along * pace;
        self.position = position;
        for (id, solid) in self.parts.iter().zip(self.solids()) {
            world.place(*id, solid.at);
        }
    }

    /// How much the nearest robot ahead is in the way: 0 from 2 m, up to 1 at 0.8 m.
    fn crowding(&self, robots: &[Point3<T>]) -> T { /* ... */ }

    /// The figure's solids as it stands now. A person's legs are two capsules on a hip joint:
    fn solids(&self) -> Vec<Solid<T>> {
        // One full swing of both legs for every 0.8 body heights walked.
        let swing = (T::two_pi() * self.walked / (height * l(0.8))).sin() * l(0.4);
        /* ... */
        vec![Solid::new(trunk, at * chest), leg(0.1, swing), leg(-0.1, -swing)]
    }
}
```

## World generator (`generate.rs`)

```rust
/// A world by description: the same description always gives the same world.
pub struct WorldGen {
    pub place: Place,
    pub size: [f64; 2], // m, along x and y
    pub seed: u64,
    pub robot_radius: f64, // the gap a robot must be able to pass
}

#[non_exhaustive]
pub enum Place {
    /// Rows of shelving along x, with bays left out here and there.
    Warehouse { aisle_width: f64, shelf_depth: f64 },
    /// Rooms in a grid, joined by doors.
    Office { rooms: [u32; 2], door_width: f64 },
    /// One open hall with scattered crates.
    Hall { crates: u32 },
}

pub struct Generated { pub world: World, pub start: Point2, pub goal: Point2 }

impl WorldGen {
    pub fn build(&self) -> Result<Generated> {
        let mut rng = Rng::new(self.seed);
        let mut world = /* a floor with four outer walls */;
        match self.place {
            Place::Warehouse { aisle_width, shelf_depth } => {
                self.shelves(&mut world, &mut rng, aisle_width, shelf_depth)
            }
            Place::Office { rooms, door_width } => self.rooms(&mut world, &mut rng, rooms, door_width),
            Place::Hall { crates } => self.crates(&mut world, &mut rng, crates),
        }
        let (start, goal) = /* opposite corners */;
        // Reported and never quietly redrawn, so that a seed always names one world.
        if !self.way_through(&world, start, goal) {
            return Err(Error::NoWayThrough { seed: self.seed });
        }
        Ok(Generated { world, start, goal })
    }

    /// A plain flood fill over a coarse grid. `sim` cannot use the planners, which sit beside it.
    fn way_through(&self, world: &World, start: Point2, goal: Point2) -> bool { /* ... */ }
}
```

## One step (`simulation.rs`)

This is the order everything happens in, and the reason a run repeats.

```rust
pub struct Simulation<T: Float = f64> {
    world: World,
    clock: Clock,
    robots: Vec<Box<dyn Robot<T>>>, // visited in the order they were added
    movers: Vec<Mover<T>>,
    targets: Vec<Target<T>>,
    waiting: Vec<(RobotId, Action<T>)>,
    frames: FrameTree<T>,
    seed: Rng, // never drawn from: every part takes a child of it
    // ... sensors come in chunk 3 and the recorder in chunk 4
}

/// What happened in one step, or in all the steps of one `run`.
pub struct Report<T: Float = f64> {
    pub time: Time, // at the end
    pub orders: Vec<(RobotId, Action<T>)>, // as they began the step
    pub asked: Vec<(RobotId, Action<T>)>,  // from a script, for a navigator (chunk 4) or a robot's own loop (chunk 15)
    pub faults_on: bool,
    pub collisions: Vec<Collision<T>>,
    pub readings: Vec<(u16, Stamped<Reading<T>>)>, // from the sensors in chunk 3
}

/// Reported once, on the step it begins. It counts as new again when the robot has been 1 cm
/// away, because a robot that keeps pushing creeps forward and touches many times.
/// Sliding along the same solid is still the same collision.
pub struct Collision<T: Float = f64> {
    pub time: Time,
    pub robot: RobotId,
    pub touch: Touch<T>,
    pub speed: T, // m/s, just before
}

impl<T: Float> Simulation<T> {
    pub fn new(world: World, step: Duration, seed: u64) -> Self { /* ... */ }
    pub fn add_robot(&mut self, name: &str, robot: impl Robot<T> + 'static) -> Result<RobotId> {
        /* also hangs the robot's frame from the world */
    }
    // add_target, add_mover

    /// Queues an order for the start of the next step. Goals and waypoints are refused with
    /// `Error::NeedsNavigator`, because following one takes a planner.
    pub fn send(&mut self, robot: RobotId, action: Action<T>) -> Result<()> { /* ... */ }

    pub fn step(&mut self) -> Result<&Report<T>> {
        let dt = self.clock.step();
        self.report.collisions.clear();

        // 1. Orders, in the order they came.
        self.report.orders = mem::take(&mut self.waiting);
        for (robot, action) in &self.report.orders {
            self.robots[usize::from(robot.0)].command(action)?;
        }
        // 2. Movers, which see the robots as the last step left them.
        let stood: Vec<_> = /* where each robot stands */;
        for mover in &mut self.movers {
            mover.advance(&stood, dt, &mut self.world);
        }
        // 3. Robots.
        for (i, robot) in self.robots.iter_mut().enumerate() {
            let touch = robot.advance(&self.world, dt)?;
            /* report a new collision, and move the robot's frame */
        }
        // 4. Targets.
        for target in &mut self.targets {
            target.advance(dt);
        }
        // 5. The clock, so that a reading carries the time its robot is really there.
        self.clock.tick();
        self.report.time = self.clock.now();
        // 6. Every sensor that is due, and 7. what has arrived (chunk 3). 8. The log (chunk 4).
        Ok(&self.report)
    }

    /// Many steps, and one report of everything that happened in them.
    pub fn run(&mut self, time: Duration) -> Result<Report<T>> { /* ... */ }

    /// One number for the whole state. Two machines agree on it, or the run has diverged.
    pub fn fingerprint(&self) -> u64 { /* a digest of the truth, as a log would hold it */ }
}
```

## From Python: using it

`thunderjaw.sim` arrives with step 2 of the Python track, in 0.6.0. Robots written in Python follow with step 3, in 0.7.0. A simulation is built by hand here. [Chunk 4](04-simulator-scenarios.md) builds one from a scenario.

```python
from math import radians

from thunderjaw import sim
from thunderjaw.core import Transform3, VelocityCommand

# A floor with one wall, and two robots.
world = sim.World()
world.add_box(size=(0.2, 4.0, 1.0), pose=Transform3.from_translation(3.0, 0.0, 0.5))

simulation = sim.Simulation(world, step=0.002, seed=7)
rover = simulation.add_robot("rover", sim.DiffDrive(wheel_base=0.3), start=Transform3.identity())
drone = simulation.add_robot("drone", sim.Quadrotor(), start=Transform3.from_translation(0.0, 1.0, 1.0))

# One command type drives both. An order stays in force until the next one.
rover.drive(VelocityCommand(forward=1.0))
drone.drive(VelocityCommand(forward=0.5, up=0.5))
report = simulation.run(seconds=4.0)

rover.pose.translation             # stopped in front of the wall
drone.velocity                     # still climbing
report.collisions[0].time, report.collisions[0].speed

# A robot of your own: say how an order becomes a velocity, and the rest is done for you.
class Crab(sim.KinematicRobot):
    """Walks sideways only, and slows down as it turns."""

    def twist(self, order, now, dt):
        pace = order.sideways * (1.0 - min(abs(order.turn), 1.0) / 2)
        return (0.0, pace, 0.0, 0.0, 0.0, order.turn)

crab = simulation.add_robot("crab", Crab(), start=Transform3.from_yaw_pitch_roll(radians(90), 0, 0))
crab.drive(VelocityCommand(sideways=0.4))
simulation.run(seconds=1.0)

# A whole office from a seed, for tuning on many worlds.
office, start, goal = sim.generate_office(rooms=(5, 4), size=(25.0, 20.0), seed=4)
```

## From Python: how a robot written in Python is bound

This is a fourth pattern beside the three in [chunk 1](01-core-types.md): behaviour that comes from Python. A small Rust type implements the trait and calls the Python object. Controllers, filter models and sensors written in Python will use it too.

```rust
/// The base class. A subclass gives `twist`.
#[pyclass(subclass, module = "thunderjaw.sim")]
pub struct KinematicRobot;

/// The Rust side of it: one more `Drive`, which asks Python.
struct PythonDrive(Py<PyAny>);

impl sim::Drive<f64> for PythonDrive {
    type State = (); // the Python object keeps its own

    fn twist(
        &self,
        _: &mut (),
        order: &tj::VelocityCommand<f64>,
        now: &tj::Twist3<f64>,
        dt: f64,
    ) -> sim::Result<tj::Twist3<f64>> {
        Python::attach(|py| {
            let now: [f64; 6] = now.to_vector().into();
            let twist = self.0.call_method1(py, "twist", (VelocityCommand(*order), now, dt))?;
            let twist: [f64; 6] = twist.extract(py)?;
            Ok(tj::Twist3::from_vector(&twist.into()))
        })
        .map_err(|error: PyErr| sim::Error::Outside(Box::new(error)))
    }
}
```

An exception raised inside `twist` travels through Rust in `Error::Outside` and comes out of `simulation.run` as the same exception. That is why `Drive::twist` and `Robot::advance` return a `Result`. `run` lets go of the interpreter while it steps, so other Python threads carry on.

## Questions the code raised

All ten were proposals. They were agreed on 22 December 2026 and are in the design.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| S1 | How does the world serve both `f32` and `f64`? | Its geometry is always `f64`, and answers are converted at the door | Build parry3d twice, once for each type. In a quick timing `f32` rays were not clearly faster, so this buys little |
| S2 | Which heights count when a 2D planner asks about a 3D world? | A band set on the world, 5 cm to 1 m unless a scenario says otherwise, so a robot can pass under a high beam | Each robot asks with its own height, which is right for a tall robot and a short one in the same world, but adds a step to every use |
| S3 | What does a collision report? | The robot, what it hit, where, the surface direction and its speed. Once per bump, and the robot stays where it was | A report on every step of the push, which is 500 a second at a 2 ms step |
| S4 | What does a new wheeled robot have to write? | One function, from an order to a velocity. Following the arc, checking for a collision and stopping are shared | Each robot moves itself, which is freer and repeats the same code |
| S5 | How are rotor thrusts sent to the quadrotor? | As one more action in `core`'s `Command`, so a recorded run can be replayed. It would be added to [chunk 1](01-core-types.md) | A method on the robot, which a log would not see |
| S6 | How does a car obey a turn rate? | It works out the steering angle, and holds its wheels when standing still | A steering command of its own. The design's robot table lists a steering angle for the car, so that cell would change |
| S7 | How does a person give way? | They slow down along their own path from 2 m and stop at 0.8 m. The reactivity setting is how much of that they do, so at 0.5 they slow to half pace and can still walk into the robot | They step aside, which looks more natural and needs a steering rule that may itself hit things |
| S8 | What does the simulator do with a goal or a waypoint? | Refuses it and names the Navigator. The design's module list says it applies them, so that line would change | Drive straight at a waypoint, which works only in open space |
| S9 | Who pauses and speeds up a run? | A small `Pacer` that the app and `link` hold, so a headless run has nothing to do with real time | The simulation itself |
| S10 | How do two platforms compare a run? | A fingerprint of the whole state, one number after each step | Compare two logs line by line, which also shows where they part, but needs both files |

## What was checked

The crate compiles, and its thirteen tests pass. They compare each robot with the closed-form answer where there is one, in `f32` and `f64` for the differential drive and the quadrotor, and compare the world's answers with a look at every solid in turn. The Python example runs, and an exception raised in a Python robot comes back as itself.

**The same run on three platforms.** One run of 15,000 steps, with four robots, a walking person and five wandering targets in a generated hall, gave the same fingerprints on x86-64, aarch64 and `wasm32`, in both number types. The aarch64 build ran in an emulator, not on real hardware. This is the match the 0.2.0 check asks for, and it rests on the one maths library from [chunk 1](01-core-types.md), with parry3d's own switch for it turned on as well.

**The world generator.** Of 50 seeds each, every warehouse had a way through, 48 halls did, and 42 offices did. The rest are reported as errors, as the design proposes.

**Added to** `core` **while writing this.** `Twist3::zero`, `Twist3::planar` and a twist times a time; `Duration::from_secs` and sums of durations; and the thrusts in S5.

**Changed on 22 December.** Robots now follow the rule agreed for sensors in [chunk 3](03-simulator-sensors.md): settings and running state are separate types. `Drive` therefore has a `State`, the car's steering angle moved into it, and `Quadrotor` is the settings of the robot `Flying`. A `Report` also holds the orders and whether faults were on, for the log.

**Changed on 23 December.** A ray that starts exactly on the ground and points up no longer hits the ground at once. In Python, `add_target` takes `turn` and `push`, and `simulation.targets` gives the true places, one row each.

**Changed on 24 December.** The shapes moved to `core`, and a world can have uneven ground and a friction of its own. A robot that slides along a wall counts as one collision, and no longer as a new one every centimetre.
