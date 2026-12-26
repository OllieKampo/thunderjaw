# thunderjaw-core

The shared types every [Thunderjaw](../../README.md) crate builds on.
Types only, no algorithms.

> **Status: empty.** The first types arrive with release 0.1.0, which is
> also the first to publish the crate.

It builds `no_std` when the `std` feature is off, and without an allocator
when `alloc` is off too.
