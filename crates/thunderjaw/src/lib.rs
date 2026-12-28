//! Thunderjaw is a robotics stack written from scratch in Rust. This is the
//! crate to depend on: it has no code of its own and passes on that of the
//! others.
//!
//! So far that is `thunderjaw-core`, the types that all of it shares, which
//! are here at the root: where things are ([`Transform3`], `FrameTree`), when
//! ([`Time`]), how sure that is ([`Gaussian`]), what sensors give
//! (`LaserScan`, `PointCloud`), and random draws that a seed repeats
//! ([`Rng`]). From release 0.4.0 the crates for filters, planning, control
//! and more join it, each as a module behind a feature of its own.
//!
//! Where an example says `thunderjaw_core`, write `thunderjaw`.
//!
//! The features are those of `thunderjaw-core`. Without `std` it builds
//! without the standard library, and without `alloc` it needs no allocator
//! either. `serde` reads and writes the types that hold data.
#![no_std]

#[doc(inline)]
pub use thunderjaw_core::*;

/// Runs the README's example as a test.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;
