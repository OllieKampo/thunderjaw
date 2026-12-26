use super::{Loaded, Notes, is_zero, line, read};
use crate::{ArticulatedBody, Base, Error, Gains, Inertia, Joint, JointKind, Link, Motor, Part, Result, Site, State};
use mjcf_rs::body::{Body, Geom, GeomType, InertiaSpec, JointType};
use mjcf_rs::extras::{Actuator, ActuatorKind};
use mjcf_rs::{Pose, compiler::InertiaFromGeom, model::Model, types::Tristate};
use nalgebra::{Matrix3, Quaternion, UnitQuaternion};
use roxmltree::{Document, Node};
use std::path::Path;
use thunderjaw_core::{Shape, Solid, Transform3, Twist3, Vector3};

/// A robot from a file in MuJoCo's format, with whatever that includes.
pub fn mjcf(path: impl AsRef<Path>, leave_out: &[&str]) -> Result<Loaded> {
    let path = path.as_ref();
    load(&read(path)?, Some(path), leave_out)
}

/// The same from memory. Here it cannot include other files.
pub fn mjcf_text(xml: &str, leave_out: &[&str]) -> Result<Loaded> { load(xml, None, leave_out) }

fn load(xml: &str, path: Option<&Path>, leave_out: &[&str]) -> Result<Loaded> {
    let mut notes = Notes { leave_out, found: vec![] };
    inspect(xml, path, &mut notes, 0)?;
    let dir = path.and_then(Path::parent).unwrap_or(Path::new(""));
    let model = match Model::from_str(xml, dir) {
        Ok(model) => model,
        // What was noted explains more than the first thing that mjcf-rs falls over.
        Err(e) => return Err(notes.done().err().unwrap_or(Error::Model(e.to_string()))),
    };
    let has_motors = !leave_out.contains(&"actuator");
    let mut loaded = build(&model, &mut notes)?;
    if has_motors && !model.actuators.is_empty() { loaded.motors = motors(&model, &loaded.body, &mut notes) }
    notes.done()?;
    Ok(loaded)
}

/// Which shapes MuJoCo lets touch one another.
fn meet(a: &Geom, b: &Geom) -> bool { a.contype & b.conaffinity | b.contype & a.conaffinity != 0 }

fn parts(model: &Model, places: &[Option<Site>], root: usize, robot: &mut ArticulatedBody, notes: &mut Notes) -> Result<()> {
    let floor = Geom { contype: 1, conaffinity: 1, ..Geom::default() };
    let called = |id: usize| model.bodies[id].body.name.clone().unwrap_or_else(|| "world".into());
    let excluded = |a: usize, b: usize| model.contact.excludes.iter().any(|e| {
        let (a, b) = (&model.bodies[a].body.name, &model.bodies[b].body.name);
        [(&e.body1, &e.body2), (&e.body2, &e.body1)].iter().any(|(one, two)| a.as_ref() == Some(one) && b.as_ref() == Some(two))
    });
    let related = |a: usize, b: usize| model.bodies[a].parent == Some(b) || model.bodies[b].parent == Some(a);
    let mut solid: Vec<(usize, &Geom)> = vec![];
    for (id, entry) in model.bodies.iter().enumerate() {
        for geom in entry.body.geoms.iter().filter(|geom| geom.contype | geom.conaffinity != 0) {
            // What stands in the world is the simulator's to say, and the robot only its own.
            let (Some(at), true) = (places[id], id != 0 || root == 0 && !matches!(geom.type_, GeomType::Plane | GeomType::Hfield)) else { notes.note("world contact", geom.name.clone().unwrap_or_else(|| called(id))); continue };
            for &(other, _) in solid.iter().filter(|(_, with)| meet(geom, with)) {
                let apart = places[other].map(|place| place.link) != Some(at.link);
                if apart && !related(id, other) && !excluded(id, other) { notes.note("own contact", format!("{} and {}", called(other), called(id))) }
            }
            solid.push((id, geom));
            if !meet(geom, &floor) { continue }
            let (pose, [x, y, z]) = shape(geom);
            let shape = match geom.type_ {
                _ if geom.mesh.is_some() => { notes.note("mesh contact", called(id)); continue }
                GeomType::Sphere => Shape::Sphere { radius: x },
                GeomType::Capsule => Shape::Capsule { radius: x, height: 2.0 * (x + y) },
                GeomType::Cylinder => Shape::Cylinder { radius: x, height: 2.0 * y },
                GeomType::Box => Shape::Box { size: Vector3::new(x, y, z) * 2.0 },
                other => { notes.note(&format!("{} contact", format!("{other:?}").to_lowercase()), called(id)); continue }
            };
            let mut name = geom.name.clone().unwrap_or_else(|| called(id));
            if robot.part(&name).is_ok() { name = (2..).map(|i| format!("{name} {i}")).find(|name| robot.part(name).is_err()).expect("numbers do not end") }
            robot.cover(Part { name, link: at.link, solid: Solid { shape, at: at.place * transform(&pose) }, friction: if geom.condim == 1 { 0.0 } else { geom.friction[0] } })?;
        }
    }
    Ok(())
}

/// What drives each joint. One that nothing drives has a motor that gives nothing.
fn motors(model: &Model, robot: &ArticulatedBody, notes: &mut Notes) -> Vec<Motor> {
    let mut motors = vec![None; robot.links().len()];
    for actuator in &model.actuators {
        let Actuator { kind, joint, gear, ctrl_range, force_range, ctrl_limited, force_limited, .. } = actuator;
        let called = actuator.name.as_ref().or(joint.as_ref()).cloned().unwrap_or_else(|| format!("{kind:?}").to_lowercase());
        let Some(place) = joint.as_ref().and_then(|joint| robot.joint(joint).ok()) else { notes.note("actuator without joint", called); continue };
        let number = |list: &[f64], i: usize| list.get(i).copied().unwrap_or(0.0);
        let is = |word: &Option<String>, wanted: &str, otherwise: bool| word.as_ref().map_or(otherwise, |word| word == wanted);
        let (gain, bias) = (if actuator.gainprm.is_empty() { 1.0 } else { actuator.gainprm[0] }, &actuator.biasprm);
        let plain = is(&actuator.gain_type, "fixed", true) && is(&actuator.dyn_type, "none", true);
        // What it does with its order: a gain on it, and a pull back to it if it is a place.
        let (gain, hold) = match kind {
            ActuatorKind::Motor => (1.0, None),
            ActuatorKind::Position => (actuator.kp.unwrap_or(1.0), Some(actuator.kv.unwrap_or(0.0))),
            ActuatorKind::General if plain && is(&actuator.bias_type, "none", true) => (gain, None),
            ActuatorKind::General if plain && is(&actuator.bias_type, "affine", false) && number(bias, 0) == 0.0 && number(bias, 1) == -gain => (gain, Some(-number(bias, 2))),
            _ => { notes.note("actuator kind", called); continue }
        };
        let ratio = gear[0];
        let limited = |range: &Option<[f64; 2]>, on: &Tristate| range.filter(|_| match on { Tristate::True => true, Tristate::False => false, Tristate::Auto => model.compiler.autolimits });
        let most = |range: [f64; 2], gain: f64, notes: &mut Notes| {
            if range[0] != -range[1] { notes.note("actuator lopsided", called.clone()) }
            range[1].abs().max(range[0].abs()) * (gain * ratio).abs()
        };
        let mut motor = Motor::<f64>::default();
        if let Some(range) = limited(force_range, force_limited) { motor.peak = motor.peak.min(most(range, 1.0, notes)) }
        match hold {
            Some(damping) => motor.gains = Some(Gains { stiffness: gain * ratio * ratio, damping: damping * ratio * ratio }),
            None => if let Some(range) = limited(ctrl_range, ctrl_limited) { motor.peak = motor.peak.min(most(range, gain, notes)) },
        }
        if motors[place].replace(motor).is_some() { notes.note("actuator twice", called) }
    }
    motors.into_iter().map(|motor| motor.unwrap_or_else(Motor::none)).collect()
}

/// What is read, and what changes nothing about how a robot moves. Everything else is reported,
/// and so is whatever MJCF gains after this was written. mjcf-rs would pass over it in silence.
const KNOWN: &[(&str, &str)] = &[
    ("compiler", "angle eulerseq coordinate autolimits inertiafromgeom meshdir texturedir assetdir strippath discardvisual convexhull exactmeshinertia fitaabb usethread fusestatic saveinertial"),
    ("actuator", ""),
    ("motor", "name class group joint gear ctrlrange ctrllimited forcerange forcelimited user"),
    ("position", "name class group joint gear ctrlrange ctrllimited forcerange forcelimited user kp kv inheritrange"),
    ("general", "name class group joint gear ctrlrange ctrllimited forcerange forcelimited user gaintype biastype dyntype gainprm biasprm dynprm"),
    ("option", "gravity timestep apirate impratio tolerance ls_tolerance noslip_tolerance ccd_tolerance sleep_tolerance integrator cone jacobian solver iterations ls_iterations noslip_iterations ccd_iterations sdf_iterations sdf_initpoints actuatorgroupdisable magnetic o_margin o_solref o_solimp o_friction"),
    ("flag", "constraint equality frictionloss limit contact clampctrl warmstart filterparent actuation refsafe sensor midphase nativeccd eulerdamp autoreset island multiccd override energy fwdinv invdiscrete sleep"),
    ("default", "class"),
    ("worldbody", ""),
    ("body", "name class childclass pos quat axisangle xyaxes zaxis euler user sleep"),
    ("frame", "name childclass pos quat axisangle xyaxes zaxis euler"),
    ("inertial", "pos quat axisangle xyaxes zaxis euler mass diaginertia fullinertia"),
    ("joint", "name class type group pos axis damping armature limited range frictionloss springref user actuatorfrclimited actuatorgravcomp"),
    ("freejoint", "name group"),
    ("geom", "name class type group size pos quat axisangle xyaxes zaxis euler fromto mass density mesh hfield fitscale material rgba user contype conaffinity priority friction solmix"),
];

fn inspect(xml: &str, path: Option<&Path>, notes: &mut Notes, depth: usize) -> Result<()> {
    let document = Document::parse(xml).map_err(|e| Error::Model(e.to_string()))?;
    for node in elements(document.root_element()) {
        match node.tag_name().name() {
            "include" if depth > 20 => return Err(Error::Model("the files include one another".into())),
            "include" => {
                let (Some(from), Some(file)) = (path, node.attribute("file")) else { return Err(Error::Model("a file is included that cannot be found".into())) };
                let file = from.parent().unwrap_or(Path::new("")).join(file);
                inspect(&read(&file)?, Some(&file), notes, depth + 1)?;
            }
            "size" | "statistic" | "visual" | "custom" | "asset" | "sensor" | "keyframe" | "extension" => {}
            "contact" => elements(node).filter(|n| !n.has_tag_name("exclude")).for_each(|n| notes.note("contact pair", line(n, path))),
            "actuator" if notes.leave_out.contains(&"actuator") => {}
            "compiler" | "option" | "default" | "worldbody" | "actuator" => walk(node, path, notes),
            other => elements(node).for_each(|n| notes.note(other, line(n, path))),
        }
    }
    Ok(())
}

fn elements<'a, 'i>(node: Node<'a, 'i>) -> impl Iterator<Item = Node<'a, 'i>> { node.children().filter(Node::is_element) }

fn walk(node: Node, path: Option<&Path>, notes: &mut Notes) {
    let name = node.tag_name().name();
    let Some((_, known)) = KNOWN.iter().find(|(known, _)| *known == name) else { return notes.note(name, line(node, path)) };
    for a in node.attributes() {
        let harmless = known.split(' ').any(|known| known == a.name()) || match (a.name(), a.value()) {
            ("condim", rows) => ["1", "3"].contains(&rows.trim()),
            ("settotalmass", mass) => mass.trim().starts_with('-'),
            ("mocap" | "balanceinertia" | "alignfree" | "align" | "shellinertia", "false") | ("fluidshape", "none") | (_, "enable") => true,
            (_, value) => is_zero(value),
        };
        if !harmless { notes.note(&format!("{name} {}", a.name()), line(node, path)) }
    }
    for child in elements(node) {
        match (name, child.tag_name().name()) {
            ("worldbody" | "body" | "frame", "site" | "light" | "camera") => {}
            // What the others do by default matters once there is one, and that is reported.
            ("default", other) if !["default", "joint", "geom", "motor", "position", "general"].contains(&other) => {}
            ("default", "motor" | "position" | "general") if notes.leave_out.contains(&"actuator") => {}
            _ => walk(child, path, notes),
        }
    }
}

fn build(model: &Model, notes: &mut Notes) -> Result<Loaded> {
    let name = |id: usize| model.bodies[id].body.name.clone().unwrap_or_else(|| format!("body {id}"));
    let is_free = |body: &Body| body.joints.iter().any(|joint| joint.type_ == JointType::Free);
    let mut free = model.bodies.iter().enumerate().filter(|(_, entry)| is_free(&entry.body)).map(|(id, _)| id);
    let root = free.next().unwrap_or(0);
    if free.next().is_some() { return Err(Error::Model("two bodies move freely, and a file is one robot".into())) }

    let inertia = |id: usize| inertia(&model.bodies[id].body, &name(id), model.compiler.inertia_from_geom);
    let mut robot = match root {
        0 => ArticulatedBody::new("world", Base::Fixed)?,
        _ => ArticulatedBody::new(&name(root), Base::Floating(inertia(root)?))?,
    };
    robot.gravity = model.option.gravity.into();
    // Where every body of the file is on the robot. One that is not part of it is nowhere.
    let mut places: Vec<Option<Site>> = vec![None; model.bodies.len()];
    places[root] = Some(Site { link: None, place: Transform3::identity() });
    for (id, entry) in model.bodies.iter().enumerate().skip(1) {
        let (body, called) = (&entry.body, name(id));
        if id == root { continue }
        let Some(mut at) = entry.parent.and_then(|parent| places[parent]) else {
            if body.joints.is_empty() { continue }
            return Err(Error::Model(format!("\"{called}\" moves too, and a file is one robot")));
        };
        at.place = at.place * transform(&body.pose);
        // A body with several joints is a chain of links, and the last of them carries it all.
        let mut from = Vector3::zeros();
        for (i, joint) in body.joints.iter().enumerate() {
            let named = joint.name.clone().unwrap_or_else(|| if i == 0 { called.clone() } else { format!("{called} {i}") });
            let kind = match joint.type_ {
                JointType::Hinge => JointKind::Revolute,
                JointType::Slide => JointKind::Prismatic,
                _ => return Err(Error::Model(format!("the joint \"{named}\" turns every way, and a joint here moves one way only"))),
            };
            let to = Vector3::from(joint.pos);
            let (is_last, is_apart) = (i + 1 == body.joints.len(), to != Vector3::zeros());
            let place = at.place * shifted(to - from);
            let axis = Vector3::from(joint.axis).normalize();
            let link = Link {
                name: if is_last && !is_apart { called.clone() } else { format!("{called} at {named}") }, parent: at.link, place,
                joint: Joint { name: named, kind, axis, damping: joint.damping, rotor_inertia: joint.armature, friction: joint.frictionloss, range: limits(model, joint) },
                inertia: if is_last { inertia(id)?.moved(&shifted(-to)) } else { Inertia::none() },
            };
            at = Site { link: Some(robot.add(link)?), place: Transform3::identity() };
            from = to;
        }
        at.place.translation -= from;
        if body.joints.is_empty() { robot.weld(&called, at, &inertia(id)?)?; } else if from != Vector3::zeros() { robot.mark(&called, at)? }
        places[id] = Some(at);
    }

    parts(model, &places, root, &mut robot, notes)?;
    // Sites and shapes with a name are places to ask for. Where a body has that name already, they
    // are called "site imu" or "geom imu".
    for (entry, at) in model.bodies.iter().zip(&places).filter_map(|(entry, at)| Some((entry, (*at)?))) {
        let sites = entry.body.sites.iter().map(|s| ("site", &s.name, s.pose));
        let geoms = entry.body.geoms.iter().map(|g| ("geom", &g.name, shape(g).0));
        for (kind, name, pose) in sites.chain(geoms) {
            let Some(name) = name else { continue };
            let name = if robot.find(name).is_ok() { format!("{kind} {name}") } else { name.clone() };
            robot.mark(&name, Site { place: at.place * transform(&pose), ..at })?;
        }
    }

    let start = robot.at_rest(transform(&model.bodies[root].body.pose));
    let posture = |(i, key): (usize, &mjcf_rs::extras::Keyframe)| {
        let name = key.name.clone().unwrap_or_else(|| format!("key {i}"));
        let state = state(&start, robot.is_floating(), &key.qpos, &key.qvel).ok_or_else(|| Error::Model(format!("the keyframe \"{name}\" is of another size than the robot")))?;
        Ok((name, state))
    };
    let postures = model.keyframes.iter().enumerate().map(posture).collect::<Result<_>>()?;
    let motors = vec![Motor::default(); robot.links().len()];
    Ok(Loaded { body: robot, motors, start, postures })
}

fn limits(model: &Model, joint: &mjcf_rs::body::Joint) -> Option<[f64; 2]> {
    let given = match joint.limited { Tristate::True => true, Tristate::False => false, Tristate::Auto => model.compiler.autolimits };
    joint.range.filter(|_| given)
}

fn shifted(by: Vector3<f64>) -> Transform3 { Transform3::new(UnitQuaternion::identity(), by) }

fn transform(pose: &Pose) -> Transform3 {
    let (r, t) = (pose.rotation, pose.translation);
    Transform3::new(UnitQuaternion::new_normalize(Quaternion::new(r.w, r.x, r.y, r.z)), Vector3::new(t.x, t.y, t.z))
}

fn state(start: &State, floating: bool, places: &[f64], speeds: &[f64]) -> Option<State> {
    let (mut state, n) = (start.clone(), start.positions.len());
    if !places.is_empty() {
        let (base, joints) = places.split_at_checked(if floating { 7 } else { 0 })?;
        if let [x, y, z, w, i, j, k] = *base { state.pose = Transform3::new(UnitQuaternion::new_normalize(Quaternion::new(w, i, j, k)), Vector3::new(x, y, z)) }
        state.positions = joints.to_vec();
    }
    if !speeds.is_empty() {
        let (base, joints) = speeds.split_at_checked(if floating { 6 } else { 0 })?;
        // MuJoCo gives the first three along the world's axes and the others along the body's.
        if let [x, y, z, p, q, r] = *base { state.twist = Twist3 { linear: state.pose.rotation.inverse() * Vector3::new(x, y, z), angular: Vector3::new(p, q, r) } }
        state.velocities = joints.to_vec();
    }
    (state.positions.len() == n && state.velocities.len() == n).then_some(state)
}

fn inertia(body: &Body, name: &str, from_geoms: InertiaFromGeom) -> Result<Inertia> {
    match (&body.inertial, from_geoms) {
        (Some(given), InertiaFromGeom::Auto | InertiaFromGeom::False) => {
            let moment = match given.inertia {
                InertiaSpec::Diagonal(d) => Matrix3::from_diagonal(&d.into()),
                InertiaSpec::Full([xx, yy, zz, xy, xz, yz]) => Matrix3::new(xx, xy, xz, xy, yy, yz, xz, yz, zz),
            };
            Ok(Inertia { mass: given.mass, center: Vector3::zeros(), moment }.moved(&transform(&given.pose)))
        }
        (None, InertiaFromGeom::False) => Ok(Inertia::none()),
        _ => body.geoms.iter().try_fold(Inertia::none(), |sum, geom| {
            let (pose, size) = shape(geom);
            let [x, y, z] = size;
            let (volume, one) = match geom.type_ {
                _ if geom.mass == Some(0.0) || (geom.mass.is_none() && geom.density == Some(0.0)) => return Ok(sum),
                GeomType::Plane | GeomType::Hfield => return Ok(sum),
                _ if geom.mesh.is_some() => return Err(Error::Model(format!("the mass of \"{name}\" would follow from a mesh. Give it an <inertial>"))),
                GeomType::Sphere => (BALL * x.powi(3), Inertia::sphere(1.0, x)),
                GeomType::Ellipsoid => (BALL * x * y * z, Inertia::ellipsoid(1.0, size.into())),
                GeomType::Capsule => (BALL * x.powi(3) + BALL * 1.5 * x * x * y, Inertia::capsule(1.0, x, 2.0 * y)),
                GeomType::Cylinder => (BALL * 1.5 * x * x * y, Inertia::cylinder(1.0, x, 2.0 * y)),
                GeomType::Box => (8.0 * x * y * z, Inertia::cuboid(1.0, Vector3::from(size) * 2.0)),
                GeomType::Mesh | GeomType::Sdf => return Err(Error::Model(format!("the mass of \"{name}\" would follow from a mesh. Give it an <inertial>"))),
            };
            let mass = geom.mass.unwrap_or(volume * geom.density.unwrap_or(1000.0));
            Ok(sum.with(&Inertia { mass, moment: one.moment * mass, ..one }.moved(&transform(&pose))))
        }),
    }
}

const BALL: f64 = 4.0 / 3.0 * core::f64::consts::PI;

/// Where a shape is and its three sizes, also when only its two ends are given.
fn shape(geom: &Geom) -> (Pose, [f64; 3]) {
    let Some([a, b, c, d, e, f]) = geom.fromto else { return (geom.pose, geom.size) };
    let (from, to) = (Vector3::new(a, b, c), Vector3::new(d, e, f));
    let (middle, along) = ((from + to) / 2.0, from - to);
    let turn = UnitQuaternion::rotation_between(&Vector3::z(), &along).unwrap_or_else(|| UnitQuaternion::from_axis_angle(&Vector3::x_axis(), core::f64::consts::PI));
    let mut pose = Pose::IDENTITY;
    (pose.translation.x, pose.translation.y, pose.translation.z) = (middle.x, middle.y, middle.z);
    (pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z) = (turn.w, turn.i, turn.j, turn.k);
    let half = along.norm() / 2.0;
    let size = match geom.type_ { GeomType::Capsule | GeomType::Cylinder => [geom.size[0], half, 0.0], _ => [geom.size[0], geom.size[1], half] };
    (pose, size)
}
