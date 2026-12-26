//! Where a robot is, on a map that it makes on the way or already has.
//!
//! [`Slam2d`] holds the settings and [`Survey`] what the robot knows. It hears every reading, and
//! can be asked at any time for the pose, the map and the graph behind them.
//!
//! ```
//! use thunderjaw_core::{Duration, FrameId, LaserScan, Reading, Stamped, Time};
//! use thunderjaw_slam::{Localizer, Place, Slam2d, Start};
//!
//! let slam = Slam2d::<f64>::default();
//! let mut survey = slam.start()?;
//! # // A room of 6 by 4 m, seen from its middle.
//! # let angle = |i: usize| i as f64 * std::f64::consts::TAU / 360.0;
//! # let scan = LaserScan {
//! #     start_angle: 0.0, angle_step: angle(1), min_range: 0.1, max_range: 12.0, sweep: Duration::ZERO,
//! #     ranges: (0..360).map(|i| (3.0 / angle(i).cos().abs()).min(2.0 / angle(i).sin().abs())).collect(),
//! # };
//! # let readings = (1..=5).map(|i| Stamped { time: Time::ZERO + Duration::from_millis(100 * i), frame: FrameId::named("lidar"), value: Reading::Scan(scan.clone()) });
//! for reading in readings { // from the robot
//!     let news = slam.hear(&mut survey, &reading)?;
//!     if let Some(old) = news.closed { println!("this is where it was at pose {old}") }
//! }
//! println!("{:?} on a map of {} cells", survey.pose(), survey.map().grid().len());
//!
//! // Another day, on that map.
//! let place = Place::new(survey.map(), 0.3)?;
//! let localizer = Localizer::default();
//! let tracked = localizer.start(&place, &Start::Search)?;
//! assert!(localizer.located(&tracked).is_none()); // it has not looked around yet
//! # Ok::<(), thunderjaw_slam::Error>(())
//! ```
//!
//! Its parts can be used alone: [`PoseGraph`] and [`Solve`] for any graph of poses, [`Search`] to
//! find a scan without a first guess, [`LoopClosure`] to look for places seen before.
mod error;
mod graph;
mod localize;
mod loop_closure;
mod pace;
mod place;
mod rig;
mod search;
mod slam2d;
mod solve;
mod travel;

pub use error::{Error, Result};
pub use graph::{Edge, Graph, Pose, PoseGraph, PoseGraph3};
pub use localize::{Localizer, Located, Start, Tracked};
pub use loop_closure::LoopClosure;
pub use place::Place;
pub use rig::{FlatScan, Level, Rig};
pub use search::{Found, Picture, Search};
pub use slam2d::{News, Slam2d, Survey};
pub use solve::{Method, Solve, Solved};
