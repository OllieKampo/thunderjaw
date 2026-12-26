//! Finds a way from one place to another through anything that implements `Occupancy`.
//!
//! ```
//! use thunderjaw_core::{Bounds, Path};
//! use thunderjaw_planning::{Budget, DStarLite, Inflated, Planner, Request, Smooth, SpeedLimits, ThetaStar};
//! # let world = thunderjaw_sim::World::new();
//! # fn follow(_: Path) {}
//! let mut request = Request::new([1.0, 1.0], [28.0, 18.0], Bounds::new([0.0, 0.0], [30.0, 20.0]));
//! let world = Inflated::new(&world, 0.3); // a round robot, 60 cm across
//! let limits = SpeedLimits::default();
//! let planner = ThetaStar { cell: 0.1, ..Default::default() };
//! match planner.plan(&request, &world, &Budget::nodes(50_000)) {
//!     Ok(plan) => {
//!         let path = Smooth::default().path(&plan, &limits, &world);
//!         follow(limits.along(&path, 0.0, 0.0));
//!     }
//!     Err(no) => println!("{no}"),
//! }
//!
//! let planner = DStarLite { cell: 0.1 };
//! let mut route = planner.route();
//! let mut robot = request.start;
//! while robot != request.goal {
//!     request.start = robot;
//!     let plan = route.replan(&request, &[], &world, &Budget::default())?;
//!     robot = plan.points[1];
//! }
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
mod cell_map;
mod grid;
mod inflate;
mod local;
mod near;
mod plan;
mod profile;
mod sample;
mod smooth;
mod waiting;

pub use cell_map::CellMap;
pub use grid::{AStar, DStarLite, ThetaStar};
pub use inflate::Inflated;
pub use local::{Choice, DynamicWindow, Moving, Sight};
#[cfg(not(target_family = "wasm"))]
pub use plan::after;
pub use plan::{Again, Budget, NoPlan, Outcome, Plan, Planner, Request, Route, SearchStats, Step, Why};
pub use profile::SpeedLimits;
pub use sample::{Prm, Roadmap, Rrt, RrtStar};
pub use smooth::Smooth;
