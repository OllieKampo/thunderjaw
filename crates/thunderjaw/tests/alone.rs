//! What a program does that depends on `thunderjaw` and on none of the
//! crates behind it.
#![cfg(feature = "alloc")]

use thunderjaw::{Float, FrameId, FrameTree, Point3, Result, Transform3, nalgebra};

/// Where a lidar 0.5 m ahead of a rover's middle and 0.3 m up sees something
/// 4 m ahead of it, in the world.
fn seen_in_the_world<T: Float>() -> Result<Point3<T>> {
    let at = |x, y, z| Transform3::from_translation(T::lit(x), T::lit(y), T::lit(z));
    let mut frames = FrameTree::new();
    let rover = frames.add(FrameId::WORLD, "rover", at(2.0, 1.0, 0.0))?;
    let lidar = frames.add(rover, "rover/lidar", at(0.5, 0.0, 0.3))?;
    let seen = Point3::new(T::lit(4.0), T::zero(), T::zero());
    Ok(frames.between(FrameId::WORLD, lidar)?.to_parent(seen))
}

#[test]
fn a_program_places_a_sensor_in_the_world() {
    let double = seen_in_the_world::<f64>().expect("the frames meet");
    assert!(nalgebra::distance(&double, &Point3::new(6.5, 1.0, 0.3)) < 1e-12);
    let single = seen_in_the_world::<f32>().expect("the frames meet");
    assert!(nalgebra::distance(&single, &Point3::new(6.5, 1.0, 0.3)) < 1e-6);
}

#[cfg(feature = "serde")]
#[test]
fn a_program_reads_a_pose_from_a_file() {
    let text = "rotation = [0, 0, 0, 1]\ntranslation = [2, 1, 0]";
    let read: Transform3 = toml::from_str(text).expect("it is a pose");
    assert_eq!(read, Transform3::from_translation(2.0, 1.0, 0.0));
}
