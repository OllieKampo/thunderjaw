//! Experiments: which way of matching scans drifts least.
mod common;
use common::*;
use std::time::Instant;
use thunderjaw_cloud::*;
use thunderjaw_core::*;
use thunderjaw_mapping::*;
use thunderjaw_sim::Lidar2;

struct OnField<'a>(&'a DistanceField<2>);
impl Surface for OnField<'_> {
    fn near(&self, to: &Point3<f64>, within: f64) -> Option<OnSurface<f64>> {
        let (far, slope) = self.0.slope(&to.xy())?;
        if far >= within { return None }
        let steep = slope.norm();
        let normal = if steep > 0.3 { slope / steep } else { Vector2::zeros() };
        let normal = Vector3::new(normal.x, normal.y, 0.0);
        Some(OnSurface { place: to - normal * far, normal, distance: far })
    }
    fn has_normals(&self) -> bool { true }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum How { Wheels, Last, Kept, Window(usize), Field(f64) }

fn cloud_of(scan: &LaserScan, eye: &Transform3) -> PointCloud {
    let flat = eye.to_planar().to_spatial(0.0);
    scan_to_cloud(scan, &Sampling::default()).unwrap().to_parent(&flat)
}

fn run(d: &Driven, how: How) -> (f64, f64, f64, f64, usize) {
    let normals = Normals { flat: true, ..Default::default() };
    let icp = Icp { reach: 0.5, ..Default::default() };
    let first = d.at(d.readings.iter().find(|r| matches!(r.value, Reading::Scan(_))).unwrap().time);
    let (mut wheels, mut seen_wheels): (Option<Transform3>, Option<Transform3>) = (None, None);
    let mut pose = Transform3::identity();
    let mut kept: Vec<(Transform3, PointCloud)> = vec![];
    let mut index: Option<CloudIndex> = None;
    let mut grid = OccupancyGrid::new(MapSettings { cell: if let How::Field(c) = how { c } else { 0.05 }, ..Default::default() }).unwrap();
    let area = Bounds::new([-32.0, -32.0], [32.0, 32.0]);
    let mut field = DistanceField::new(&grid.hopeful(), grid.grid_over(&area), 0.6).unwrap();
    let (mut sum, mut worst, mut ms, mut n) = (0.0, 0.0f64, 0.0, 0);
    let mut last = 0.0;
    for reading in &d.readings {
        match &reading.value {
            Reading::Odometry(o) => wheels = Some(o.pose),
            Reading::Scan(scan) => {
                let now = wheels.unwrap_or(Transform3::identity());
                let clock = Instant::now();
                let cloud = cloud_of(scan, &d.eye);
                let mut keep = kept.is_empty();
                if let Some(before) = seen_wheels {
                    let guess = pose * (before.inverse() * now);
                    pose = guess;
                    if how != How::Wheels {
                        let found = match how {
                            How::Field(_) => icp.align(&cloud, &OnField(&field), guess),
                            _ => icp.align(&cloud, index.as_ref().unwrap(), guess),
                        };
                        if let Ok(found) = found { let p = found.fixed_to_moving.to_planar(); pose = p.to_spatial(0.0) } else { println!("lost at {:?}", reading.time) }
                    }
                    let back = kept.last().unwrap().0.inverse() * pose;
                    keep = how == How::Last || back.translation.norm() > 0.3 || back.rotation.angle() > 0.3;
                }
                seen_wheels = Some(now);
                if keep {
                    let mut own = CloudIndex::new(cloud).unwrap();
                    normals.add_to(&mut own).unwrap();
                    let own = own.into_cloud();
                    match how {
                        How::Last | How::Kept => { index = Some(CloudIndex::new(own.to_parent(&pose)).unwrap()); kept = vec![(pose, own)] }
                        How::Window(size) => {
                            kept.push((pose, own));
                            if kept.len() > size { kept.remove(0); }
                            let mut all = PointCloud::default();
                            for (pose, cloud) in &kept { all.append(&cloud.to_parent(pose)) }
                            index = Some(CloudIndex::new(all).unwrap());
                        }
                        How::Field(_) => { kept = vec![(pose, own)]; let changed = grid.add_scan(scan, &(pose * d.eye)).unwrap(); field.update(&grid.hopeful(), &changed); }
                        How::Wheels => kept = vec![(pose, own)],
                    }
                }
                ms += clock.elapsed().as_secs_f64() * 1e3;
                let truth = (first.inverse() * d.at(reading.time)).to_planar();
                let off = (truth.translation - pose.translation.xy()).norm();
                sum += off * off; worst = worst.max(off); n += 1; last = off;
            }
            _ => {}
        }
    }
    ((sum / n as f64).sqrt(), worst, last, ms / n as f64, n)
}

#[test]
#[ignore]
fn drift() {
    let trip = Trip::default();
    std::thread::scope(|threads| for kind in 0..3u64 { let trip = &trip; threads.spawn(move || {
        for seed in 0..3 {
            let Some((made, size)) = made(kind, seed) else { continue };
            let d = drive(&made, size, seed, trip);
            let mut line = format!("{kind}/{seed}: {:.0} m, {} scans\n", d.long(), d.readings.iter().filter(|r| matches!(r.value, Reading::Scan(_))).count());
            for how in [How::Wheels, How::Last, How::Kept, How::Window(5), How::Window(10), How::Window(20), How::Window(40), How::Field(0.05)] {
                let (rms, worst, last, ms, _) = run(&d, how);
                line += &format!("    {how:?}: rms {:.1} cm, worst {:.1}, last {:.1}, {ms:.2} ms\n", rms * 100.0, worst * 100.0, last * 100.0);
            }
            print!("{line}");
        }
    }); });
    let _ = Lidar2::<f64>::default();
}
