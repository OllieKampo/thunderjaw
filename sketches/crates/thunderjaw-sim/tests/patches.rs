use thunderjaw_sim::*;

#[test]
fn the_last_patch_counts_where_they_overlap() {
    let ice = Patch { center: [1.0, 0.0], size: [2.0, 1.0], yaw: 0.0, friction: 0.1 };
    let mat = Patch { center: [1.0, 0.0], size: [1.0, 0.2], yaw: core::f64::consts::FRAC_PI_4, friction: 1.2 };
    let mut world = World::new();
    (world.friction, world.patches) = (Some(0.8), vec![ice, mat]);
    let at = |x: f64, y: f64| world.grip_at(x, y).unwrap();
    assert_eq!([at(-0.1, 0.0), at(0.1, 0.4), at(1.0, 0.0), at(1.3, 0.3), at(1.3, -0.3), at(1.0, 0.6)], [0.8, 0.1, 1.2, 1.2, 0.1, 0.8]);
    world.friction = None;
    assert_eq!(world.grip_at(5.0, 5.0), None);
}

#[test]
fn a_scenario_keeps_its_patches() {
    let mut s = Scenario::<f64>::default();
    s.world.patches.push(Patch { center: [1.0, 0.0], size: [2.0, 1.0], yaw: 0.3, friction: 0.1 });
    let text = s.to_toml().unwrap();
    assert!(text.contains("[[world.patches]]"), "{text}");
    assert_eq!(Scenario::from_toml(&text).unwrap(), s);
    assert_eq!(s.build().unwrap().world().patches, s.world.patches);
}
