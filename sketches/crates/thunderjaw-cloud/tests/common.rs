#![allow(dead_code)]
use thunderjaw_core::*;
use thunderjaw_sim::{Generated, Kinematic, Lidar3, Omni, Place, Sensor, Simulation, World, WorldGen};

pub fn at<T: Float>(x: f64, y: f64, z: f64, yaw: f64) -> Transform3<T> {
    let l = T::lit;
    Transform3::new(Rotation::from_euler_angles(l(0.0), l(0.0), l(yaw)), Vector3::new(l(x), l(y), l(z)))
}

pub fn hall(crates: u32, seed: u64) -> Generated {
    WorldGen { place: Place::Hall { crates }, size: [20.0, 14.0], seed, robot_radius: 0.3 }.build().unwrap()
}

/// What a sensor sees from a place in a world.
pub fn look<T: Float, S: Sensor<T, Output: Clone> + 'static>(world: &World, from: &Transform3<T>, sensor: S, seed: u64) -> S::Output {
    let mut sim = Simulation::<T>::new(world.clone(), Duration::from_millis(10), seed);
    let robot = sim.add_robot("rover", Kinematic::new(Omni::default(), Transform3::identity())).unwrap();
    let id = sim.mount(robot, "eye", *from, 100.0, sensor).unwrap();
    let report = sim.step().unwrap();
    report.readings_of(id).next().unwrap().value.clone()
}

/// Whether nothing stands within a distance of a place, at the height of the place.
pub fn clear(world: &World, from: &Transform3, around: f64) -> bool {
    let at = from.translation;
    (0..32).all(|i| {
        let way = Vector3::new((f64::from(i) * 0.19635).cos(), (f64::from(i) * 0.19635).sin(), 0.0);
        world.cast_ray(&at.into(), &way, around).is_none()
    }) && Occupancy::<3>::is_free(world, &at.into())
}

/// A lidar with 64 rings, from 25° below the level to 15° above it.
pub fn fine<T: Float>(beams: u32) -> Lidar3<T> {
    let rings = (0..64).map(|i| T::lit((-25.0 + 40.0 * f64::from(i) / 63.0).to_radians())).collect();
    Lidar3 { rings, beams, ..Lidar3::default() }
}
