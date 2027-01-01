//! Solids and worlds for the tests, at random, and robots to carry a sensor.
#![allow(dead_code, reason = "each test file uses a part of it")]

pub mod bits;
pub mod draw;
pub mod played;

use std::f64::consts::FRAC_PI_2;
use std::io;
use std::sync::{Arc, Mutex};
use thunderjaw_core::{
    Action, Duration, Float, Point3, Rng, RobotId, Rotation, Shape, Solid, Transform2, Transform3,
    Twist3, Vector3, VelocityCommand,
};
use thunderjaw_sim::{
    BodyState, Kinematic, Limits, Omni, Result, Robot, SensorId, Simulation, Touch, World,
};

/// A number between two others.
pub fn between(rng: &mut Rng, low: f64, high: f64) -> f64 {
    low + (high - low) * rng.uniform::<f64>()
}

/// One of the four shapes, by its number.
pub fn some_shape(rng: &mut Rng, kind: usize) -> Shape<f64> {
    let mut size = |low, high| between(rng, low, high);
    match kind {
        0 => Shape::Box {
            size: Vector3::new(size(0.05, 5.0), size(0.05, 0.6), size(0.05, 2.0)),
        },
        1 => Shape::Sphere {
            radius: size(0.03, 0.8),
        },
        2 => Shape::Cylinder {
            radius: size(0.03, 0.6),
            height: size(0.05, 2.0),
        },
        _ => {
            let radius = size(0.03, 0.4);
            Shape::Capsule {
                radius,
                height: 2.0 * radius + size(0.0, 2.0),
            }
        }
    }
}

/// How a solid is turned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Turn {
    /// About z alone.
    Upright,
    /// On one of its sides or upside down, by quarter turns, and some by a
    /// hair more. Seen from above, two corners of a box are then at one place,
    /// but for the rounding.
    Lying,
    /// Any way at all.
    Leaning,
}

impl Turn {
    pub const ALL: [Self; 3] = [Self::Upright, Self::Lying, Self::Leaning];
}

pub fn some_turn(rng: &mut Rng, turn: Turn) -> Rotation<f64> {
    let (roll, pitch) = match turn {
        Turn::Upright => (0.0, 0.0),
        Turn::Lying => {
            let hair = [0.0, 0.0, 1e-15, 1e-12, 1e-9, 1e-6][rng.below(6) as usize];
            let mut quarters = || FRAC_PI_2 * rng.below(4) as f64;
            (quarters() + hair, quarters())
        }
        Turn::Leaning => (between(rng, -3.0, 3.0), between(rng, -1.5, 1.5)),
    };
    Rotation::from_euler_angles(roll, pitch, between(rng, -3.1, 3.1))
}

/// A world of so many solids on a square floor with a corner at the origin.
/// All four shapes are in it, turned in all three ways. Every fifth hangs at
/// some height over the floor, where the others stand on it.
pub fn some_world<T: Float>(seed: u64, count: usize, size: f64) -> World {
    let mut rng = Rng::new(seed).named("world");
    let mut world = World::new();
    for i in 0..count {
        let shape = some_shape(&mut rng, i % 4);
        let rotation = some_turn(&mut rng, Turn::ALL[i / 4 % 3]);
        let (x, y) = (between(&mut rng, 0.0, size), between(&mut rng, 0.0, size));
        let mut solid = Solid {
            shape,
            at: Transform3::new(rotation, Vector3::new(x, y, 0.0)),
        };
        let over_the_floor = match i % 5 {
            0 => between(&mut rng, 0.0, 1.5),
            _ => 0.0,
        };
        solid.at.translation.z = solid.extent(&Vector3::z()) + over_the_floor;
        world.add(solid.cast::<T>()).expect("it makes sense");
    }
    world
}

/// How far a place is from a solid, in closed form, and zero within it.
pub fn outside(solid: &Solid<f64>, place: &Point3<f64>) -> f64 {
    let place = solid.at.to_child(*place).coords;
    let up = place.z.abs();
    match solid.shape {
        Shape::Box { size } => (place.abs() - size * 0.5).map(|off| off.larger(0.0)).norm(),
        Shape::Sphere { radius } => (place.norm() - radius).larger(0.0),
        Shape::Cylinder { radius, height } => {
            let (side, end) = (place.xy().norm() - radius, up - height * 0.5);
            Vector3::new(side.larger(0.0), end.larger(0.0), 0.0).norm()
        }
        Shape::Capsule { radius, height } => {
            let over = (up - (height * 0.5 - radius)).larger(0.0);
            (Vector3::new(place.x, place.y, over).norm() - radius).larger(0.0)
        }
    }
}

/// A robot that is where a function of the time says, with a velocity along
/// its own axes, so a test knows its motion in closed form. It goes through
/// everything.
pub struct Puppet<F, T: Float> {
    motion: F,
    time: Duration,
    state: BodyState<T>,
}

impl<F: Fn(f64) -> (Transform3<f64>, Twist3<f64>), T: Float> Puppet<F, T> {
    /// The motion is in seconds from 0 on.
    pub fn new(motion: F) -> Self {
        let mut puppet = Self {
            motion,
            time: Duration::ZERO,
            state: BodyState::at_rest(Transform3::identity()),
        };
        puppet.goes_on(Duration::ZERO);
        puppet
    }

    fn goes_on(&mut self, step: Duration) {
        self.time += step;
        let (pose, twist) = (self.motion)(self.time.as_secs());
        (self.state.pose, self.state.twist) = (pose.cast(), twist.cast());
    }
}

impl<F: Fn(f64) -> (Transform3<f64>, Twist3<f64>) + Send, T: Float> Robot<T> for Puppet<F, T> {
    fn state(&self) -> &BodyState<T> {
        &self.state
    }

    fn body(&self) -> &[Solid<T>] {
        &[]
    }

    fn check(&self, _: &Action<T>) -> Result<()> {
        Ok(())
    }

    fn command(&mut self, _: &Action<T>) -> Result<()> {
        Ok(())
    }

    fn advance(&mut self, _: &World, step: Duration, _: &mut Vec<Touch<T>>) -> Result<()> {
        self.goes_on(step);
        Ok(())
    }
}

/// A robot 40 cm long that goes any way, and has any speed within a step.
pub fn nimble<T: Float>(start: Transform2<f64>) -> Kinematic<Omni<T>, T> {
    let at_once = T::lit(1e6);
    let limits = Limits {
        speed: at_once,
        acceleration: at_once,
        turn: at_once,
        turn_acceleration: at_once,
    };
    let body = Solid::block([0.4, 0.3, 0.3], 0.0, 0.0, 0.0);
    Kinematic::new(Omni { limits }, body.cast(), start.cast()).expect("it makes sense")
}

pub fn velocity<T: Float>(forward: f64, sideways: f64, turn: f64) -> Action<T> {
    Action::Velocity(VelocityCommand {
        forward: T::lit(forward),
        sideways: T::lit(sideways),
        up: T::zero(),
        turn: T::lit(turn),
    })
}

/// A simulation with this one robot, whose name is `rover`.
pub fn alone<T: Float>(
    world: World,
    step: Duration,
    seed: u64,
    robot: impl Robot<T> + 'static,
) -> (Simulation<T>, RobotId) {
    let mut simulation = Simulation::new(world, step, seed).expect("it is a step");
    let rover = simulation.add_robot("rover", robot).expect("it fits");
    (simulation, rover)
}

/// Makes so many steps, and gives all that one sensor read in them.
pub fn listen<T: Float, M: thunderjaw_core::Measurement<T> + Clone>(
    simulation: &mut Simulation<T>,
    sensor: SensorId<M>,
    steps: usize,
) -> Vec<M> {
    let mut heard = Vec::new();
    for _ in 0..steps {
        let report = simulation.step().expect("nothing is wrong");
        heard.extend(
            report
                .readings_of(sensor)
                .map(|reading| reading.value.clone()),
        );
    }
    heard
}

/// The mean of some numbers, and how far they spread around it.
pub fn spread(numbers: impl Iterator<Item = f64> + Clone) -> (f64, f64) {
    let count = numbers.clone().count() as f64;
    let mean = numbers.clone().sum::<f64>() / count;
    let squares = numbers.map(|number| (number - mean) * (number - mean));
    (mean, (squares.sum::<f64>() / count).sqrt())
}

/// Takes what is written, and can be looked into meanwhile. It is full after
/// so many bytes, if it is to be.
#[derive(Clone, Default)]
pub struct Shared {
    pub bytes: Arc<Mutex<Vec<u8>>>,
    pub room: Option<usize>,
}

impl Shared {
    pub fn taken(&self) -> Vec<u8> {
        self.bytes.lock().expect("no test fails with it").clone()
    }
}

impl io::Write for Shared {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        let mut taken = self.bytes.lock().expect("no test fails with it");
        let room = self.room.map_or(bytes.len(), |room| room - taken.len());
        if room == 0 && !bytes.is_empty() {
            return Err(io::ErrorKind::StorageFull.into());
        }
        let bytes = &bytes[..bytes.len().min(room)];
        taken.extend_from_slice(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}
