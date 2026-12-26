//! Takes a robot to a goal, and says where the robot is.
//!
//! ```
//! use thunderjaw_control::PurePursuit;
//! use thunderjaw_core::{Bounds, Duration, PositionFix, Reading, Stamped, TrackedObject, VelocityCommand};
//! use thunderjaw_nav::{Around, Goal, Navigator, PoseFusion, State};
//! use thunderjaw_planning::{DStarLite, DynamicWindow};
//! # fn main() -> thunderjaw_nav::Result<()> { Ok(()) }
//! # fn drive(world: thunderjaw_sim::World, first: Stamped<PositionFix>, readings: impl Fn() -> Vec<Stamped<Reading>>, people: impl Fn() -> Vec<TrackedObject>, send: impl Fn(VelocityCommand), now: impl Fn() -> thunderjaw_core::Time) -> thunderjaw_nav::Result<()> {
//! let hall = Bounds::new([0.0, 0.0], [20.0, 10.0]);
//! let mut navigator = Navigator::new(DStarLite { cell: 0.1 }, PurePursuit::default(), 0.3, hall);
//! navigator.window = Some(DynamicWindow::default()); // steers round people
//! let mut trip = navigator.start(Goal::at([19.0, 2.0]).facing(1.57))?;
//!
//! let fusion = PoseFusion::default(); // wheels, a gyro and GPS
//! let mut whereabouts = fusion.start(&first, 0.0, 0.05)?;
//!
//! let dt = Duration::from_millis(20);
//! while !trip.state().is_over() {
//!     for reading in readings() {
//!         fusion.hear(&mut whereabouts, &reading)?;
//!     }
//!     let Some(here) = fusion.at(&whereabouts, now()) else { continue };
//!     let tracks = people(); // from a tracker
//!     let order = navigator.step(&mut trip, &here.pose, &Around::new(&world).tracks(&tracks), dt)?;
//!     send(order);
//! }
//! assert_eq!(trip.state(), State::Arrived);
//! # Ok(()) }
//! ```
mod aside;
mod error;
mod explore;
mod goal;
mod localize;
mod navigator;
mod parked;
mod pilot;
mod search;
mod share;
mod trip;

pub use error::{Error, Result};
pub use explore::{Among, Explorer, Frontier, Outing};
pub use goal::{Around, Goal};
pub use localize::{Drift, Estimate, Heard, Motion, PoseFusion, Whereabouts};
pub use navigator::Navigator;
pub use pilot::{Pilot, Scene, Shift};
pub use search::{Found, Search};
pub use share::FrontierBoard;
pub use trip::{Failure, State, Status, Trip};
