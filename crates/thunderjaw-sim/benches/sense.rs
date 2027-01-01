//! How long a sensor takes. `just bench sim` runs this.
//!
//! Each case is a whole step of a simulation, in which the sensor reads once
//! unless its name says otherwise. What a step takes without one is the first
//! case, to be taken off the others.

use criterion::{BenchmarkId, Criterion};
use thunderjaw_core::{
    Action, Duration, Float, RobotId, Shape, Solid, Transform2, VelocityCommand,
};
use thunderjaw_sim::{
    DiffDrive, Faults, Gps, Imu, Kinematic, Lidar2, Sensor, Simulation, WheelOdometry, World,
};

/// A square room with so many things in it, its walls included. They stand
/// 2.5 m apart, and all four shapes take turns.
fn room(things: u32) -> World {
    let across = f64::from(things - 4).sqrt().ceil();
    let side = across * 2.5;
    let (low, middle) = (-1.25, side * 0.5 - 1.25);
    let high = low + side;
    let mut world = World::new();
    for (x, y) in [(low, middle), (high, middle), (middle, low), (middle, high)] {
        let size = if x == middle {
            [side, 0.1, 2.0]
        } else {
            [0.1, side, 2.0]
        };
        world
            .add(Solid::block(size, x, y, 0.0))
            .expect("it makes sense");
    }
    for i in 0..things - 4 {
        let x = 2.5 * (f64::from(i) % across);
        let y = 2.5 * (f64::from(i) / across).floor();
        let mut thing = Solid::block([0.5, 0.5, 1.2], x, y, f64::from(i));
        thing.shape = match i % 4 {
            0 => thing.shape,
            1 => Shape::Cylinder {
                radius: 0.25,
                height: 1.2,
            },
            2 => Shape::Capsule {
                radius: 0.25,
                height: 1.2,
            },
            _ => Shape::Sphere { radius: 0.6 },
        };
        world.add(thing).expect("it makes sense");
    }
    world
}

/// A robot that turns on the spot among four things in the middle of the
/// room, so that a step late in the run does what an early one does.
fn turning<T: Float>(things: u32) -> (Simulation<T>, RobotId) {
    let step = Duration::from_millis(1);
    let mut simulation = Simulation::new(room(things), step, 1).expect("it is a step");
    let body = Solid::block([0.4, 0.4, 0.3], 0.0, 0.0, 0.0).cast();
    let middle = (f64::from(things - 4).sqrt() * 0.5).floor() * 2.5 - 1.25;
    let start = Transform2::new(0.0, middle, middle).cast();
    let robot = Kinematic::new(DiffDrive::default(), body, start).expect("it makes sense");
    let robot = simulation.add_robot("rover", robot).expect("it fits");
    let order = Action::Velocity(VelocityCommand {
        turn: T::one(),
        ..Default::default()
    });
    simulation.send(robot, order).expect("it can do so");
    (simulation, robot)
}

struct Bench<'a> {
    criterion: &'a mut Criterion,
    /// The number type, by its name.
    number: &'static str,
}

impl Bench<'_> {
    fn time<T: Float>(&mut self, name: &str, mut simulation: Simulation<T>) {
        let mut group = self.criterion.benchmark_group("sense");
        group.bench_function(BenchmarkId::new(name, self.number), |bencher| {
            bencher.iter(|| simulation.step().expect("nothing is wrong").readings.len())
        });
        group.finish();
    }

    fn sensor<T: Float>(
        &mut self,
        name: &str,
        things: u32,
        hz: f64,
        sensor: impl Sensor<T> + 'static,
    ) {
        self.faulty(name, things, hz, sensor, Faults::default());
    }

    fn faulty<T: Float>(
        &mut self,
        name: &str,
        things: u32,
        hz: f64,
        sensor: impl Sensor<T> + 'static,
        faults: Faults<T>,
    ) {
        let (mut simulation, robot) = turning::<T>(things);
        // The wheels can be at no other place.
        let up = if name.starts_with("wheels") { 0.0 } else { 0.5 };
        let at = Transform2::identity().to_spatial(T::lit(up));
        let sensor = simulation.mount(robot, "it", at, hz, sensor);
        simulation
            .set_faults(sensor.expect("it can be mounted"), faults)
            .expect("they make sense");
        self.time(name, simulation);
    }

    fn all<T: Float>(&mut self) {
        let (simulation, _) = turning::<T>(60);
        self.time("no sensor", simulation);
        let wheels = WheelOdometry::<T>::default();
        self.sensor("wheels", 60, 1000.0, wheels);
        self.sensor("wheels, read once in 1,000 steps", 60, 1.0, wheels);
        self.sensor("IMU", 60, 1000.0, Imu::<T>::default());
        // With 30 to 50 of its readings on their way at any time.
        let faults = Faults {
            delay: Duration::from_millis(30),
            jitter: Duration::from_millis(20),
            loss: T::lit(0.05),
        };
        self.faulty("IMU, late", 60, 1000.0, Imu::<T>::default(), faults);
        self.sensor("GPS", 60, 1000.0, Gps::<T>::default());
        let lidar = Lidar2::<T>::default();
        self.sensor("360 beams among 60 things", 60, 1000.0, lidar);
        self.sensor("360 beams among 1,000", 1000, 1000.0, lidar);
        let fine = Lidar2 {
            beams: 1081,
            ..lidar
        };
        self.sensor("1,081 beams among 60", 60, 1000.0, fine);
    }
}

fn main() {
    let mut criterion = Criterion::default().configure_from_args();
    let criterion = &mut criterion;
    Bench {
        criterion,
        number: "f64",
    }
    .all::<f64>();
    Bench {
        criterion,
        number: "f32",
    }
    .all::<f32>();
    criterion.final_summary();
}
