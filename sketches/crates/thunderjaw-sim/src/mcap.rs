//! A log as an MCAP file, for Foxglove, Rerun and whatever else reads one. What a viewer knows
//! how to draw goes out in Foxglove's message types, and the rest as JSON.
use crate::{Error, Replay, Result, Shape, Solid};
use foxglove::messages::packed_element_field::NumericType;
use foxglove::messages::{
    Color, CubePrimitive, CylinderPrimitive, FrameTransform, FrameTransforms, JointState, JointStates,
    LaserScan, Odometry, PackedElementField, Point3, PointCloud, Pose, Quaternion, RawImage, SceneEntity,
    SceneUpdate, SpherePrimitive, Timestamp, TriangleListPrimitive, Vector3 as Vec3,
};
use foxglove::{Context, Encode, PartialMetadata};
use serde_json::{Value, json};
use std::io::{Read, Seek, Write};
use std::sync::Arc;
use thunderjaw_core::{Float, Reading, Time, Transform3, Vector3};

const NAME: &str = "log.mcap"; // for error messages only

/// Writes a whole log out: `/world` and `/tf` for drawing, one topic for each sensor under its
/// own name, and `/orders`, `/pushes`, `/collisions` and `/notes`.
pub fn export<R: Read + Seek, W: Write + Seek + Send + 'static, T: Float>(log: &mut Replay<R, T>, to: W) -> Result<W> {
    let context = Context::new();
    let told = |error: foxglove::FoxgloveError| Error::Outside(format!("{NAME}: {error}").into());
    let file = context.mcap_writer().create(to).map_err(told)?;
    let out = Out { context: &context };
    log.seek(Time::ZERO)?;

    let mut entities: Vec<_> = log.world().solids().map(|(id, solid)| entity(id.0, solid, Time::ZERO)).collect();
    entities.extend(log.world().ground().map(|uneven| {
        let mut points = vec![];
        uneven.all(|t| points.extend([t.a, t.b, t.c].map(|p| Point3 { x: p.x, y: p.y, z: p.z })));
        let pose = Some(pose(&Transform3::<f64>::identity()));
        let color = Some(Color { r: 0.45, g: 0.5, b: 0.42, a: 1.0 });
        let triangles = vec![TriangleListPrimitive { pose, points, color, ..Default::default() }];
        SceneEntity { timestamp: stamp(Time::ZERO), frame_id: "world".into(), id: "ground".into(), triangles, ..Default::default() }
    }));
    out.put("/world", Time::ZERO, &SceneUpdate { entities, deletions: vec![] });
    while let Some(entry) = log.step()? {
        let time = entry.report.time;
        if let Some(truth) = &entry.truth {
            let step = |(child, parent, at): (&str, &str, &Transform3<T>)| FrameTransform {
                timestamp: stamp(time),
                parent_frame_id: parent.into(),
                child_frame_id: child.into(),
                translation: Some(vector(at.translation)),
                rotation: pose(at).orientation,
            };
            let transforms = log.frames().iter().map(step).collect();
            out.put("/tf", time, &FrameTransforms { transforms });
            let moved = |(id, _): &(crate::SolidId, _)| entity(id.0, log.world().solid(*id), time);
            let entities: Vec<_> = truth.movers.iter().map(moved).collect();
            if !entities.is_empty() {
                out.put("/world", time, &SceneUpdate { entities, deletions: vec![] });
            }
        }
        let names = &log.header().sensors;
        for (from, reading) in &entry.report.readings {
            // At the time it was taken, which is what a viewer lines things up by.
            out.reading(&names[usize::from(*from)], reading.time, &reading.value);
        }
        for (robot, order) in &entry.report.orders {
            let robot = &log.header().robots[usize::from(robot.0)];
            out.json("/orders", time, json!({ "robot": robot, "order": order }));
        }
        for (robot, shove) in &entry.report.shoves {
            let robot = &log.header().robots[usize::from(robot.0)];
            out.json("/pushes", time, json!({ "robot": robot, "push": shove }));
        }
        for hit in &entry.report.collisions {
            let robot = &log.header().robots[usize::from(hit.robot.0)];
            out.json("/collisions", hit.time, json!({ "robot": robot, "speed": hit.speed }));
        }
        for (name, value) in &entry.notes {
            out.json(&format!("/notes/{name}"), time, json!({ "value": value }));
        }
    }
    file.close().map_err(told)
}

struct Out<'a> {
    context: &'a Arc<Context>,
}

impl Out<'_> {
    /// The first message of a topic makes its channel, and the later ones find it.
    fn put<M: Encode>(&self, topic: &str, time: Time, message: &M) {
        let channel = self.context.channel_builder(topic).build::<M>();
        channel.log_with_meta(message, PartialMetadata::with_log_time(time.as_nanos() as u64));
    }

    fn json(&self, topic: &str, time: Time, value: Value) {
        let channel = self.context.channel_builder(topic).message_encoding("json").build_raw().expect("it has one");
        channel.log_with_meta(value.to_string().as_bytes(), PartialMetadata::with_log_time(time.as_nanos() as u64));
    }

    fn reading<T: Float>(&self, name: &str, time: Time, reading: &Reading<T>) {
        let (topic, timestamp, frame_id) = (&*format!("/{name}"), stamp(time), name.to_owned());
        match reading {
            Reading::Scan(scan) => self.put(topic, time, &LaserScan {
                timestamp,
                frame_id,
                pose: None,
                start_angle: scan.start_angle.to_f64(),
                end_angle: scan.angle(scan.ranges.len().saturating_sub(1)).to_f64(),
                ranges: scan.ranges.iter().map(|range| range.to_f64()).collect(),
                intensities: vec![],
            }),
            Reading::Odometry(odometry) => self.put(topic, time, &Odometry {
                timestamp,
                frame_id,
                body_frame_id: name.split('/').next().unwrap_or_default().to_owned(),
                pose: Some(pose(&odometry.pose)),
                linear_velocity: Some(vector(odometry.twist.linear)),
                angular_velocity: Some(vector(odometry.twist.angular)),
                velocity_covariance: odometry.twist_covariance.iter().map(|c| c.to_f64()).collect(),
                ..Default::default()
            }),
            Reading::Cloud(cloud) => {
                let field = |(i, name): (u32, &str)| PackedElementField { name: name.into(), offset: i * 4, r#type: NumericType::Float32 as i32 };
                let numbers = cloud.points.iter().flat_map(|p| p.coords.data.0[0]);
                let data: Vec<u8> = numbers.flat_map(|n| (n.to_f64() as f32).to_le_bytes()).collect();
                self.put(topic, time, &PointCloud {
                    timestamp,
                    frame_id,
                    pose: None,
                    point_stride: 12,
                    fields: (0..).zip(["x", "y", "z"]).map(field).collect(),
                    data: data.into(),
                });
            }
            Reading::Depth(image) => {
                let data: Vec<u8> = image.depths.iter().flat_map(|d| (d.to_f64() as f32).to_le_bytes()).collect();
                let (width, height) = (image.camera.width, image.camera.height);
                let encoding = "32FC1".to_owned();
                self.put(topic, time, &RawImage { timestamp, frame_id, width, height, encoding, step: width * 4, data: data.into() });
            }
            Reading::Joints(joints) => {
                let of = |list: &[T], i: usize| list.get(i).map(|value| value.to_f64());
                let joint = |i: usize| JointState {
                    name: format!("joint {i}"),
                    position: of(&joints.positions, i),
                    velocity: of(&joints.velocities, i),
                    acceleration: None,
                    effort: of(&joints.efforts, i),
                };
                self.put(topic, time, &JointStates { timestamp, joints: (0..joints.positions.len()).map(joint).collect() });
            }
            // An IMU, a position, detections, beacons and feet have no drawing of their own.
            other => self.json(topic, time, json!(other)),
        }
    }
}

fn stamp(time: Time) -> Option<Timestamp> {
    let nanos = time.as_nanos();
    Some(Timestamp::new((nanos / 1_000_000_000) as u32, (nanos % 1_000_000_000) as u32))
}

fn vector<T: Float>(v: Vector3<T>) -> Vec3 { Vec3 { x: v.x.to_f64(), y: v.y.to_f64(), z: v.z.to_f64() } }

fn pose<T: Float>(at: &Transform3<T>) -> Pose {
    let [x, y, z, w] = at.rotation.coords.data.0[0].map(|part| part.to_f64());
    Pose { position: Some(vector(at.translation)), orientation: Some(Quaternion { x, y, z, w }) }
}

fn entity(id: u32, solid: &Solid<f64>, time: Time) -> SceneEntity {
    let color = Some(Color { r: 0.6, g: 0.62, b: 0.66, a: 1.0 });
    let pose = Some(pose(&solid.at));
    let round = |radius: f64, height: f64| Some(Vec3 { x: 2.0 * radius, y: 2.0 * radius, z: height });
    let mut entity = SceneEntity { timestamp: stamp(time), frame_id: "world".into(), id: id.to_string(), ..Default::default() };
    match solid.shape {
        Shape::Box { size } => entity.cubes.push(CubePrimitive { pose, size: Some(vector(size)), color }),
        Shape::Sphere { radius } => entity.spheres.push(SpherePrimitive { pose, size: round(radius, 2.0 * radius), color }),
        // A viewer has no capsule, so it is drawn as a cylinder.
        Shape::Cylinder { radius, height } | Shape::Capsule { radius, height } => {
            entity.cylinders.push(CylinderPrimitive { pose, size: round(radius, height), bottom_scale: 1.0, top_scale: 1.0, color });
        }
    }
    entity
}
