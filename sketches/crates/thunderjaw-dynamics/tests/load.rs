//! What the loaders read, and above all what they refuse.
mod common;
use common::{LEAVE_OUT, any_state, quadruped};
use thunderjaw_core::{Rng, Shape, Twist3, Vector3};
use thunderjaw_dynamics::*;

const ARM: &str = r#"<mujoco><compiler angle="degree"/><default><geom contype="0" conaffinity="0"/></default><worldbody>
  <body name="shoulder" pos="0.1 0 0.5" euler="0 0 90"><inertial pos="0 0 0.05" mass="2" diaginertia="0.02 0.02 0.01"/>
    <joint name="turn" axis="0 0 1" damping="0.2"/>
    <body name="elbow" pos="0 0 0.1" euler="90 0 0"><inertial pos="0.2 0 0" mass="1" fullinertia="0.001 0.01 0.01 0.0005 0 0"/>
      <joint name="bend" axis="0 0 1"/>
      <body name="plate" pos="0.4 0 0"><inertial pos="0 0 0" mass="0.1" diaginertia="0.0001 0.0001 0.0001"/>
        <body name="slider" pos="0 0.02 0"><inertial pos="0 0 0" mass="0.2" diaginertia="0.0001 0.0001 0.0001"/>
          <joint name="slide" type="slide" axis="1 0 0"/></body></body></body></body>
  </worldbody></mujoco>"#;

const THE_SAME_ARM: &str = r#"<robot name="arm"><link name="world"/>
  <link name="shoulder"><inertial><origin xyz="0 0 0.05"/><mass value="2"/><inertia ixx="0.02" iyy="0.02" izz="0.01"/></inertial></link>
  <link name="elbow"><inertial><origin xyz="0.2 0 0"/><mass value="1"/><inertia ixx="0.001" iyy="0.01" izz="0.01" ixy="0.0005" ixz="0" iyz="0"/></inertial></link>
  <link name="plate"><inertial><mass value="0.1"/><inertia ixx="0.0001" iyy="0.0001" izz="0.0001"/></inertial></link>
  <link name="slider"><inertial><mass value="0.2"/><inertia ixx="0.0001" iyy="0.0001" izz="0.0001"/></inertial></link>
  <joint name="slide" type="prismatic"><parent link="plate"/><child link="slider"/><origin xyz="0 0.02 0"/><limit lower="0" upper="1"/></joint>
  <joint name="glue" type="fixed"><parent link="elbow"/><child link="plate"/><origin xyz="0.4 0 0"/></joint>
  <joint name="turn" type="continuous"><parent link="world"/><child link="shoulder"/><origin xyz="0.1 0 0.5" rpy="0 0 1.5707963267948966"/><axis xyz="0 0 1"/><dynamics damping="0.2"/></joint>
  <joint name="bend" type="continuous"><parent link="shoulder"/><child link="elbow"/><origin xyz="0 0 0.1" rpy="1.5707963267948966 0 0"/><axis xyz="0 0 1"/></joint>
</robot>"#;

#[test]
fn both_formats_give_the_same_robot() {
    let (one, two) = (load::mjcf_text(ARM, &[]).unwrap(), load::urdf_text(THE_SAME_ARM, false, &[]).unwrap());
    assert_eq!(one.body.links().len(), 3); // the plate is part of the elbow
    let (mut a, mut b) = (Scratch::default(), Scratch::default());
    let mut state = any_state(&one.body, &mut Rng::new(1));
    (state.pose, state.twist) = (one.start.pose, Twist3::zero());
    let (mut x, mut y) = (one.body.look(&state, &mut a).unwrap(), two.body.look(&state, &mut b).unwrap());
    let plates = (x.pose(&one.body.find("plate").unwrap()), y.pose(&two.body.find("plate").unwrap()));
    assert!((plates.0.translation - plates.1.translation).amax() < 1e-14);
    let (x, y) = (x.forward_dynamics(&[1.0, 2.0, 3.0], &[]).unwrap(), y.forward_dynamics(&[1.0, 2.0, 3.0], &[]).unwrap());
    for (x, y) in x.joints.iter().zip(&y.joints) { assert!((x - y).abs() < 1e-11 * (1.0 + x.abs()), "{x} {y}") }
}

#[test]
fn a_quadruped_is_read_whole() {
    let load::Loaded { body, motors, start, postures } = quadruped();
    assert!(body.is_floating() && body.freedoms() == 18 && body.name() == "trunk");
    assert!((body.mass() - 2.8).abs() < 1e-12);
    assert!((start.pose.translation.z - 0.21).abs() < 1e-12);
    let knee = &body.links()[body.joint("RL knee").unwrap()].joint;
    assert_eq!((knee.kind, knee.damping, knee.rotor_inertia, knee.axis), (JointKind::Revolute, 0.05, 0.002, Vector3::y()));
    assert_eq!((knee.range, knee.friction, motors[2]), (Some([-2.6, 2.6]), 0.0, Motor { peak: 3.0, ..Motor::default() }));
    // Of its shapes only the feet touch anything.
    let feet: Vec<_> = body.feet().iter().map(|&foot| (body.parts()[foot].name.as_str(), body.parts()[foot].solid.shape)).collect();
    let round = Shape::Sphere { radius: 0.015 };
    assert_eq!(feet, [("FL foot", round), ("FR foot", round), ("RL foot", round), ("RR foot", round)]);
    // It stands on its feet in the posture that the file calls so.
    let (name, stand) = &postures[0];
    assert_eq!(name, "stand");
    let mut scratch = Scratch::default();
    let now = body.look(stand, &mut scratch).unwrap();
    let feet: Vec<f64> = ["FL foot", "FR foot", "RL foot", "RR foot"].iter().map(|foot| now.point(&body.find(foot).unwrap()).z).collect();
    assert!(feet.iter().all(|z| (z - feet[0]).abs() < 1e-12 && (0.0..0.05).contains(z)), "{feet:?}");
}

fn refused(xml: &str) -> String { load::mjcf_text(xml, &[]).unwrap_err().to_string() }
fn body(inside: &str) -> String { format!(r#"<mujoco><default><geom contype="0" conaffinity="0"/></default><worldbody><body name="b"><freejoint/><geom size="0.1"/>{inside}</body></worldbody></mujoco>"#) }

#[test]
fn everything_that_is_not_read_is_said_at_once() {
    let xml = include_str!("models/quadruped.xml");
    let Err(Error::Unsupported(list)) = load::mjcf_text(xml, &[]) else { panic!() };
    let what: Vec<_> = list.iter().map(|u| (u.what.as_str(), u.at.len())).collect();
    assert_eq!(what, [("own contact", 54)]);
    assert_eq!(list[0].at[0], "trunk and FL shin");
    assert!(load::mjcf_text(xml, &LEAVE_OUT).is_ok());

    for (inside, what) in [
        ("<composite/>", "composite (line 1)"), ("<plugin/>", "plugin"), ("<nonsense/>", "nonsense"), ("<include file='x.xml'/>", "include"),
        ("<body><joint actuatorfrcrange='0 1'/></body>", "joint actuatorfrcrange"), ("<body><joint ref='1'/></body>", "joint ref"),
        ("<geom type='mesh' mesh='x' contype='1' mass='0'/>", "mesh contact"), ("<geom size='1 1 1' type='ellipsoid' contype='1'/>", "ellipsoid contact"),
        ("<geom size='1' condim='6'/>", "geom condim"), ("<geom size='1' margin='0.001'/>", "geom margin"), ("<geom size='1' solref='0.1 1'/>", "geom solref"),
        ("<body gravcomp='1'><geom size='0.1'/></body>", "body gravcomp"), ("<geom size='1' fluidshape='ellipsoid'/>", "geom fluidshape"),
    ] {
        let said = refused(&body(inside));
        assert!(said.contains(what), "{said}");
    }
    for (root, what) in [
        ("<option wind='1 0 0'/>", "option wind"), ("<option><flag gravity='disable'/></option>", "flag gravity"), ("<deformable><flex/></deformable>", "deformable"),
        ("<compiler settotalmass='3'/>", "compiler settotalmass"), ("<default><joint stiffness='2'/></default>", "joint stiffness"), ("<contact><pair/></contact>", "contact pair"),
        ("<actuator><motor tendon='t'/></actuator>", "motor tendon"), ("<actuator><velocity joint='x'/></actuator>", "velocity"), ("<worldbody><geom type='plane' size='1 1 1'/></worldbody>", "world contact"),
    ] {
        let said = refused(&format!("<mujoco>{root}</mujoco>"));
        assert!(said.contains(what), "{said}");
    }
    // Zero of something is nothing, and so is what only a picture or a solver uses.
    let fine = body("<body><joint frictionloss='0' stiffness='0' springref='3'/><geom size='0.1' solmix='2' rgba='1 0 0 1'/></body><light/><camera/>");
    load::mjcf_text(&fine, &[]).unwrap();
}

#[test]
fn what_is_not_one_robot_of_simple_joints_is_refused() {
    assert!(refused(&body("<body name='c'><joint type='ball'/><geom size='0.1'/></body>")).contains("turns every way"));
    assert!(refused(&body("<body name='c'><joint/><geom type='mesh' mesh='x'/></body>")).contains("from a mesh"));
    let two = "<mujoco><default><geom contype='0' conaffinity='0'/></default><worldbody><body name='a'><freejoint/><geom size='1'/></body><body name='b'>%<geom size='1'/></body></worldbody></mujoco>";
    assert!(refused(&two.replace('%', "<freejoint/>")).contains("two bodies"));
    assert!(refused(&two.replace('%', "<joint/>")).contains("one robot"));
    // A crate beside it is scenery.
    assert_eq!(load::mjcf_text(&two.replace('%', ""), &[]).unwrap().body.name(), "a");
    assert!(refused("<mujoco><worldbody>").contains("never closed"));
    assert!(load::mjcf("/nowhere/robot.xml", &[]).unwrap_err().to_string().contains("/nowhere/robot.xml"));
    let heavy = body("<body name='c'><joint/><inertial pos='0 0 0' mass='1' diaginertia='1 1 3'/></body>");
    assert!(refused(&heavy).contains("\"c\" cannot exist"));
    let rough = THE_SAME_ARM.replace("xyz=\"0.4 0 0\"", "xyz=\"${long} 0 0\"");
    assert!(load::urdf_text(&rough, false, &[]).unwrap_err().to_string().contains("${long}"));
    let tied = THE_SAME_ARM.replace("<dynamics damping", "<mimic joint=\"bend\"/><dynamics friction=\"0.1\" damping");
    let said = load::urdf_text(&tied, false, &[]).unwrap_err().to_string();
    assert!(said.contains("joint mimic"), "{said}");
}

#[test]
fn a_joint_beside_the_origin_and_two_joints_in_one_body_are_read() {
    let xml = body("<body name='c' pos='0 0 1'><joint name='swing' pos='0.1 0 0' axis='0 1 0'/><joint name='push' type='slide' axis='1 0 0'/><geom size='0.1' pos='0 0 0.2'/><site name='tip' pos='0 0 0.3'/></body>");
    let l = load::mjcf_text(&xml, &[]).unwrap();
    assert_eq!(l.body.links().iter().map(|link| link.name.as_str()).collect::<Vec<_>>(), ["c at swing", "c"]);
    let (mut state, mut scratch) = (l.start.clone(), Scratch::default());
    state.positions = vec![core::f64::consts::FRAC_PI_2, 0.5];
    let now = l.body.look(&state, &mut scratch).unwrap();
    // A quarter turn about a pin 0.1 m away, and then half a metre along its own x, which now points down.
    let tip = now.point(&l.body.find("tip").unwrap());
    assert!((tip - Vector3::new(0.1 + 0.3, 0.0, 1.0 + 0.1 - 0.5)).coords.norm() < 1e-12, "{tip}");
}

#[test]
fn motors_and_shapes_are_read_from_mjcf() {
    let xml = r#"<mujoco><default><position kp="20" kv="0.5"/><geom friction="0.6"/></default>
      <worldbody><body name="b"><freejoint/><geom name="trunk" type="box" size="0.1 0.2 0.3" pos="0 0 1"/>
        <body name="c"><joint name="one" range="-90 90"/><geom type="capsule" size="0.02" fromto="0 0 0 0 0 -0.4" condim="1"/>
          <body name="d"><joint name="two" frictionloss="0.1"/><geom type="cylinder" size="0.03 0.1"/><geom type="sphere" size="0.05" contype="2" conaffinity="2"/>
            <body name="e"><joint name="three" limited="false" range="-1 1"/><geom size="0.1" contype="0" conaffinity="0"/></body></body></body></body></worldbody>
      <actuator><position joint="one" gear="2" forcerange="-5 5"/><general joint="two" gainprm="30" biastype="affine" biasprm="0 -30 -2"/></actuator></mujoco>"#;
    let l = load::mjcf_text(xml, &["own contact"]).unwrap();
    // Seen from the joint, everything is geared: twice the torque, for half the turn.
    assert_eq!(l.motors, [Motor::servo(80.0, 2.0, 10.0), Motor { gains: Some(Gains { stiffness: 30.0, damping: 2.0 }), ..Motor::default() }, Motor::none()]);
    let joints: Vec<_> = l.body.links().iter().map(|link| (link.joint.range.is_some(), link.joint.friction)).collect();
    assert_eq!(joints, [(true, 0.0), (false, 0.1), (false, 0.0)]);
    let parts: Vec<_> = l.body.parts().iter().map(|part| (part.name.as_str(), part.link, part.solid.shape, part.friction)).collect();
    let [_, (_, _, Shape::Capsule { height, .. }, _), _] = parts[..] else { panic!("{parts:?}") };
    assert!((height - 0.44).abs() < 1e-12);
    // The last sphere only meets other parts of the robot.
    assert_eq!(parts, [
        ("trunk", None, Shape::Box { size: Vector3::new(0.2, 0.4, 0.6) }, 0.6), ("c", Some(0), Shape::Capsule { radius: 0.02, height }, 0.0),
        ("d", Some(1), Shape::Cylinder { radius: 0.03, height: 0.2 }, 0.6),
    ]);
    // Told to leave the motors out, it has some that give whatever is asked.
    assert_eq!(load::mjcf_text(xml, &["own contact", "actuator"]).unwrap().motors, [Motor::default(); 3]);
}

#[test]
fn motors_and_shapes_are_read_from_urdf() {
    let own = r#"<collision><origin xyz="0 0 0.1"/><geometry><box size="0.1 0.2 0.3"/></geometry></collision><collision name="tip"><geometry><sphere radius="0.05"/></geometry></collision>"#;
    let xml = THE_SAME_ARM.replacen(r#"<link name="slider">"#, &format!(r#"<link name="slider">{own}"#), 1)
        .replace(r#"upper="1"/>"#, r#"upper="1" effort="40" velocity="2"/>"#).replace(r#"damping="0.2""#, r#"damping="0.2" friction="0.3""#);
    let l = load::urdf_text(&xml, false, &[]).unwrap();
    let (slide, turn) = (l.body.joint("slide").unwrap(), l.body.joint("turn").unwrap());
    assert_eq!((l.body.links()[slide].joint.range, l.motors[slide]), (Some([0.0, 1.0]), Motor { peak: 40.0, no_load: 2.0, ..Motor::default() }));
    assert_eq!((l.body.links()[turn].joint.friction, l.motors[turn]), (0.3, Motor::default()));
    assert_eq!(l.body.parts().iter().map(|part| (part.name.as_str(), part.link)).collect::<Vec<_>>(), [("slider", Some(slide)), ("tip", Some(slide))]);
    let mesh = xml.replace(r#"<sphere radius="0.05"/>"#, r#"<mesh filename="x.stl"/>"#);
    assert!(load::urdf_text(&mesh, false, &[]).unwrap_err().to_string().contains("mesh contact"));
    assert_eq!(load::urdf_text(&mesh, false, &["mesh contact"]).unwrap().body.parts().len(), 1);
}
