//! Robots made of links and joints, and how they move under gravity, with motors, on the ground.
//!
//! ```
//! # use thunderjaw_core::{Duration, JointCommand};
//! # use thunderjaw_dynamics::*;
//! # let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/models/quadruped.xml");
//! // Everything in the file that cannot be done yet has to be left out by name.
//! let walker = load::mjcf(path, &["own contact"])?;
//! let (_, stand) = walker.postures[0].clone();
//! let mut machine = walker.machine();
//! machine.motors.fill(Motor::servo(60.0, 0.5, 3.0)); // N·m/rad, N·m per rad/s, and N·m at most
//!
//! let hold = JointCommand::Targets { positions: stand.positions.clone(), feed_forward: None };
//! let (mut motion, mut scratch) = (Motion::new(stand), Scratch::default());
//! for _ in 0..1000 {
//!     machine.step(&mut motion, &hold, &[], &Floor::default(), Duration::from_millis(2), &mut scratch)?;
//! }
//! let up: f64 = motion.contacts.iter().map(|contact| contact.force.z).sum();
//! assert!((up - 2.8 * 9.81).abs() < 1e-3);
//!
//! // Everything that follows from one state is asked of a look at it.
//! let body = machine.body();
//! let foot = body.find("FL foot")?;
//! let height = body.look(&motion.state, &mut scratch)?.point(&foot).z;
//! assert!((height - 0.015).abs() < 1e-4);
//! # Ok::<(), Error>(())
//! ```
mod algorithm;
pub mod contact;
mod error;
mod integrate;
mod leg_odometry;
#[cfg(any(feature = "mjcf", feature = "urdf"))]
pub mod load;
mod machine;
mod model;
mod motor;
mod reach;
mod snapshot;
mod spatial;

pub use error::{Error, Result, Unsupported};
pub use contact::{Contact, Floor, Surroundings};
pub use leg_odometry::{LegOdometry, Walked};
pub use machine::{Machine, Motion};
pub use model::{Acceleration, ArticulatedBody, Base, Joint, JointKind, Link, Part, Site, State};
pub use motor::{Gains, Motor};
pub use reach::{Aim, Reach, Reached};
pub use snapshot::{Push, Scratch, Snapshot};
pub use spatial::{Inertia, Wrench3};
