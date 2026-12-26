use super::{Loaded, Notes, line, read};
use crate::{ArticulatedBody, Base, Error, Inertia, Joint, JointKind, Link, Motor, Part, Result, Site};
use nalgebra::{Matrix3, UnitQuaternion};
use roxmltree::{Document, Node};
use std::path::Path;
use thunderjaw_core::{Shape, Solid, Transform3, Vector3};

/// A robot from a file in ROS's format. That does not say whether the robot is bolted down.
pub fn urdf(path: impl AsRef<Path>, floating: bool, leave_out: &[&str]) -> Result<Loaded> {
    let path = path.as_ref();
    load(&read(path)?, Some(path), floating, leave_out)
}

pub fn urdf_text(xml: &str, floating: bool, leave_out: &[&str]) -> Result<Loaded> { load(xml, None, floating, leave_out) }

fn load(xml: &str, path: Option<&Path>, floating: bool, leave_out: &[&str]) -> Result<Loaded> {
    let document = Document::parse(xml).map_err(|e| Error::Model(e.to_string()))?;
    let robot = document.root_element();
    let mut notes = Notes { leave_out, found: vec![] };
    // Everything else at this level is about looks, or meant for other programs.
    for part in robot.children().filter(|n| n.has_tag_name("link") || n.has_tag_name("joint")) {
        for child in part.children().filter(Node::is_element) {
            let harmless = match (part.tag_name().name(), child.tag_name().name()) {
                ("link", "inertial" | "visual") | ("joint", "origin" | "parent" | "child" | "axis" | "limit" | "dynamics" | "calibration" | "safety_controller") => true,
                ("link", "collision") => match geometry(child) {
                    Some(shape) if ["box", "cylinder", "sphere"].contains(&shape.tag_name().name()) => true,
                    Some(shape) => { notes.note(&format!("{} contact", shape.tag_name().name()), line(child, path)); true }
                    None => true,
                },
                _ => false,
            };
            if !harmless { notes.note(&format!("{} {}", part.tag_name().name(), child.tag_name().name()), line(child, path)) }
        }
    }
    notes.done()?;
    build(robot, floating)
}

fn build(robot: Node, floating: bool) -> Result<Loaded> {
    let joints: Vec<Node> = robot.children().filter(|n| n.has_tag_name("joint")).collect();
    let end = |joint: Node<'_, '_>, which| part(joint, which).and_then(|n| n.attribute("link")).map(str::to_owned).unwrap_or_default();
    let inertia = |name: &str| {
        let link = robot.children().find(|n| n.has_tag_name("link") && n.attribute("name") == Some(name)).ok_or_else(|| Error::NoSuchName(name.to_owned()))?;
        let Some(given) = part(link, "inertial") else { return Ok(Inertia::none()) };
        let of = |name| part(given, "inertia").map_or(Ok(0.0), |n| numbers(n, name, [0.0]).map(|[v]| v));
        let (xy, xz, yz) = (of("ixy")?, of("ixz")?, of("iyz")?);
        let moment = Matrix3::new(of("ixx")?, xy, xz, xy, of("iyy")?, yz, xz, yz, of("izz")?);
        let [mass] = part(given, "mass").map_or(Ok([0.0]), |n| numbers(n, "value", [0.0]))?;
        Ok(Inertia { mass, center: Vector3::zeros(), moment }.moved(&origin(given)?))
    };
    let links = robot.children().filter(|n| n.has_tag_name("link")).filter_map(|n| n.attribute("name"));
    let mut roots = links.filter(|name| joints.iter().all(|&joint| end(joint, "child") != *name));
    let (Some(root), None) = (roots.next(), roots.next()) else { return Err(Error::Model("a robot has one link that nothing carries, and only one".into())) };
    let mut body = ArticulatedBody::new(root, if floating { Base::Floating(inertia(root)?) } else { Base::Fixed })?;

    let mut motors = vec![];
    // Outward from the base, whatever the order in the file.
    let mut open = vec![(root.to_owned(), Site { link: None, place: Transform3::identity() })];
    while let Some((parent, at)) = open.pop() {
        for &joint in joints.iter().filter(|&&joint| end(joint, "parent") == parent) {
            let (name, child, place) = (joint.attribute("name").unwrap_or(""), end(joint, "child"), at.place * origin(joint)?);
            let kind = match joint.attribute("type").unwrap_or("") {
                "revolute" | "continuous" => JointKind::Revolute,
                "prismatic" => JointKind::Prismatic,
                "fixed" => {
                    let site = body.weld(&child, Site { place, ..at }, &inertia(&child)?)?;
                    open.push((child, site));
                    continue;
                }
                other => return Err(Error::Model(format!("the joint \"{name}\" is \"{other}\", and a joint here moves one way only"))),
            };
            let axis = part(joint, "axis").map_or(Ok([1.0, 0.0, 0.0]), |n| numbers(n, "xyz", [1.0, 0.0, 0.0]))?;
            let [damping] = part(joint, "dynamics").map_or(Ok([0.0]), |n| numbers(n, "damping", [0.0]))?;
            let [friction] = part(joint, "dynamics").map_or(Ok([0.0]), |n| numbers(n, "friction", [0.0]))?;
            let mut own = Joint { friction, damping, kind, ..Joint::revolute(name, Vector3::from(axis)) };
            let mut motor = Motor::default();
            if let Some(limit) = part(joint, "limit") {
                let of = |name| numbers(limit, name, [0.0]).map(|[v]| v);
                if joint.attribute("type") != Some("continuous") { own.range = Some([of("lower")?, of("upper")?]) }
                // Both must be given, and a zero stands for not knowing.
                let (effort, speed) = (of("effort")?, of("velocity")?);
                if effort > 0.0 { motor.peak = effort }
                if speed > 0.0 { motor.no_load = speed }
            }
            motors.push(motor);
            let link = body.add(Link { name: child.clone(), parent: at.link, place, joint: own, inertia: inertia(&child)? })?;
            open.push((child, Site { link: Some(link), place: Transform3::identity() }));
        }
    }
    for link in robot.children().filter(|n| n.has_tag_name("link")) {
        let name = link.attribute("name").unwrap_or("");
        for (i, solid) in link.children().filter(|n| n.has_tag_name("collision")).enumerate() {
            let Some(shape) = geometry(solid) else { continue };
            let one = |name| numbers(shape, name, [0.0]).map(|[v]| v);
            let shape = match shape.tag_name().name() {
                "box" => Shape::Box { size: numbers(shape, "size", [0.0; 3])?.into() },
                "sphere" => Shape::Sphere { radius: one("radius")? },
                "cylinder" => Shape::Cylinder { radius: one("radius")?, height: one("length")? },
                _ => continue,
            };
            let (at, called) = (body.find(name)?, solid.attribute("name").filter(|name| body.part(name).is_err()));
            let name = called.map_or_else(|| if i == 0 { name.to_owned() } else { format!("{name} {}", i + 1) }, str::to_owned);
            body.cover(Part { name, link: at.link, solid: Solid { shape, at: at.place * origin(solid)? }, friction: 1.0 })?;
        }
    }
    let start = body.at_rest(Transform3::identity());
    Ok(Loaded { body, motors, start, postures: vec![] })
}

fn geometry<'a, 'i>(solid: Node<'a, 'i>) -> Option<Node<'a, 'i>> { part(solid, "geometry")?.children().find(Node::is_element) }

fn part<'a, 'i>(node: Node<'a, 'i>, name: &'static str) -> Option<Node<'a, 'i>> { node.children().find(|n| n.has_tag_name(name)) }

fn numbers<const N: usize>(node: Node, name: &str, otherwise: [f64; N]) -> Result<[f64; N]> {
    let Some(text) = node.attribute(name) else { return Ok(otherwise) };
    let read = text.split_whitespace().map(|v| v.parse().ok()).collect::<Option<Vec<f64>>>().and_then(|v| v.try_into().ok());
    read.ok_or_else(|| Error::Model(format!("{}: \"{text}\" is not what \"{name}\" should be", line(node, None))))
}

fn origin(node: Node) -> Result<Transform3> {
    let Some(origin) = part(node, "origin") else { return Ok(Transform3::identity()) };
    let [roll, pitch, yaw] = numbers(origin, "rpy", [0.0; 3])?;
    Ok(Transform3::new(UnitQuaternion::from_euler_angles(roll, pitch, yaw), numbers(origin, "xyz", [0.0; 3])?.into()))
}
