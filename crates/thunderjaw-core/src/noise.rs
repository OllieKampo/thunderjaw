//! Seeded random draws: the generator, and what it draws.
//!
//! How each draw is made from ChaCha8 is written down in the design,
//! `docs/core.md`, for a change to it changes what every seed means.

mod generator;
mod layers;

pub use generator::Rng;
