//! Filters that turn noisy readings into a belief about a state.
//!
//! ```
//! # use thunderjaw_core::*;
//! use thunderjaw_filters::{DeadReckoning, Ekf, Filter, Position};
//! # fn main() -> thunderjaw_filters::Result<()> {
//! # let twist_covariance = Matrix::identity() * 0.01;
//! # let wheels = [Odometry { pose: Transform3::identity(), twist: Twist3::planar(0.5, 0.0, 0.1), twist_covariance }; 50];
//! # let gps = |i: usize| (i % 10 == 0).then(|| PositionFix { position: Point3::origin(), covariance: Matrix::identity() });
//!
//! let filter = Ekf;
//! let model = DeadReckoning::default();
//! let mut belief = Gaussian { mean: Vector::zeros(), covariance: Matrix::from_diagonal(&[1.0, 1.0, 0.1].into()) };
//!
//! for (i, turned) in wheels.iter().enumerate() {
//!     filter.predict(&mut belief, &model, turned, Duration::from_millis(20))?;
//!     if let Some(fix) = gps(i) {
//!         let (sensor, place) = Position::<2>::of(&fix);
//!         filter.update(&mut belief, &sensor, &place)?;
//!     }
//! }
//! let [x, y, heading] = belief.mean.into();
//! # assert!(x > 0.0 && y.abs() < 1.0 && heading > 0.0);
//! # Ok(())
//! # }
//! ```
#![no_std]
#[cfg(feature = "alloc")]
extern crate alloc;

mod attitude;
#[cfg(feature = "alloc")]
pub mod dynamic;
mod ekf;
mod equations;
mod error;
pub mod error_state;
mod filter;
mod gate;
mod kalman;
mod model;
mod models;
#[cfg(feature = "alloc")]
mod particle;
mod signal;
mod ukf;

pub use attitude::{Attitude, ComplementaryAttitude, level};
pub use ekf::Ekf;
pub use error::{Error, Result};
pub use error_state::ErrorStateEkf;
pub use filter::{Filter, Innovation};
pub use gate::gate;
pub use kalman::KalmanFilter;
pub use model::{MeasurementModel, MotionModel};
pub use models::*;
#[cfg(feature = "alloc")]
pub use particle::{ParticleFilter, Particles, Resampling};
pub use signal::{Complementary, LowPass, Signal};
pub use ukf::Ukf;
pub use thunderjaw_core::Angles;
