//! Cleans, takes apart and aligns point clouds. Everything works on core's `PointCloud`.
//!
//! ```
//! use thunderjaw_cloud::{Clusters, CloudIndex, Icp, Normals, PlaneFit, Voxels};
//! use thunderjaw_core::{PointCloud, Rng, Transform3};
//! # fn main() -> thunderjaw_cloud::Result<()> {
//! # let lidar = |x: f64| { let mut all = vec![]; for i in 0..60 { for j in 0..60 { let (a, b) = (i as f64 * 0.1, j as f64 * 0.1);
//! #     all.push([a - x, b, 0.0].into()); if j < 20 { all.push([a - x, 6.0, b].into()); all.push([6.0 - x, a, b].into()) } } }
//! #     PointCloud { seen_from: [3.0 - x, 3.0, 1.0].into(), ..PointCloud::new(all) } };
//! let voxels = Voxels { size: 0.1 };
//! let mut before = CloudIndex::new(voxels.thin(&lidar(0.0))?)?;
//! Normals::default().add_to(&mut before)?;
//! let now = voxels.thin(&lidar(0.05))?;
//! let found = Icp::default().align(&now, &before, Transform3::identity())?;
//! println!("moved {:.3} m, {:.0} % overlap", found.fixed_to_moving.translation.norm(), found.overlap * 100.0);
//!
//! let ground = PlaneFit::ground().find(&now, &mut Rng::new(7))?.expect("a floor");
//! let above = CloudIndex::new(now.without(&ground.points))?;
//! for cluster in Clusters::default().find(&above)? {
//!     println!("{} points around {}", cluster.points.len(), cluster.detection.position);
//! }
//! # assert!((found.fixed_to_moving.translation.x - 0.05).abs() < 1e-3);
//! # Ok(()) }
//! ```
mod convert;
mod eigen;
mod error;
mod filter;
mod index;
mod normals;
mod register;
mod segment;
mod spread;
mod tree;

pub use convert::{Sampling, ToScan, depth_to_cloud, scan_to_cloud, steady};
pub use error::{Error, Result};
pub use filter::{RadiusOutliers, StatisticalOutliers, Voxels};
pub use index::{CloudIndex, Near};
pub use normals::Normals;
pub use register::{Icp, OnSurface, Pairing, Registration, Surface};
pub use segment::{Cluster, Clusters, Facing, OnPlane, Plane, PlaneFit};
