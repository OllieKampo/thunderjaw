//! What a ray met, written and read back with the `serde` feature on.
#![cfg(feature = "serde")]

use thunderjaw_core::{Point3, Solid, Vector3};
use thunderjaw_sim::{RayHit, SolidId, World};

#[test]
fn what_a_ray_met_comes_back_as_it_was() {
    let mut world = World::new();
    let wall = Solid::block([0.2, 4.0, 1.0], 3.0, 0.0, 0.1);
    world.add(wall).expect("it makes sense");
    for along in [Vector3::new(1.0, 0.1, 0.0), -Vector3::z()] {
        let hit = world.cast_ray(&Point3::new(0.0, 0.0, 0.3), &along, 10.0);
        let hit: RayHit = hit.expect("the ray is fine").expect("it meets something");
        let text = serde_json::to_string(&hit).expect("it can be written");
        let back: RayHit = serde_json::from_str(&text).expect("it can be read");
        assert_eq!(back, hit, "{text}");
    }
    let number = serde_json::to_string(&SolidId::GROUND).expect("it can be written");
    assert_eq!(number, "4294967295");
}
