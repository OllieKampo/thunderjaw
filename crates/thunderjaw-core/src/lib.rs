//! The shared types every Thunderjaw crate builds on. Types only, no
//! algorithms.
//!
//! The crate is empty so far: its first types arrive with release 0.1.0.
//! It builds without the standard library when the `std` feature is off,
//! and without an allocator when `alloc` is off too.
#![no_std]

#[cfg(feature = "alloc")]
extern crate alloc;
#[cfg(feature = "std")]
extern crate std;
