//! Maps of what a robot has seen, and how far everything is from the nearest thing in the way.
//!
//! ```
//! use thunderjaw_core::*;
//! use thunderjaw_mapping::*;
//!
//! // A wall two metres ahead of a robot that stands in the middle of nowhere.
//! let mut map = OccupancyGrid::new(MapSettings::default())?;
//! let wall: Vec<_> = (-20..=20).map(|i| Point2::new(2.02, f64::from(i) * 0.05)).collect();
//! let changed = map.add(Point2::new(0.0, 0.0), &wall, &[])?;
//! assert!(map.is_free(&[1.0, 0.0].into()) && !map.is_free(&[2.02, 0.0].into()));
//!
//! // Behind the wall nobody has looked. A map is careful there, and a hopeful one is not.
//! assert_eq!(map.state(&[3.0, 0.0].into()), CellState::Unknown);
//! assert!(!map.is_free(&[3.0, 0.0].into()) && map.hopeful().is_free(&[3.0, 0.0].into()));
//!
//! // For a planner, which asks for many distances, the field has them ready.
//! let around = map.grid_over(&Bounds::new([-1.0, -2.0], [4.0, 2.0]));
//! let mut field = DistanceField::new(&map.hopeful(), around, 1.0)?;
//! assert!((field.clearance(&[1.5, 0.0].into()).unwrap() - 0.5_f64).abs() < 1e-9);
//! field.update(&map.hopeful(), &changed); // after each scan
//! # Ok::<(), thunderjaw_mapping::Error>(())
//! ```
mod answer;
mod distance;
mod error;
mod map;
#[cfg(feature = "serde")]
mod saved;
mod settings;
mod update;

pub use answer::Hopeful;
pub use distance::DistanceField;
pub use error::{Error, Result};
pub use map::{OccupancyGrid, OccupancyMap, VoxelMap};
pub use settings::MapSettings;
