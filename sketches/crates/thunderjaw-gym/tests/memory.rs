//! A step needs no new memory, once there is room for the most contacts that an attempt has, and for
//! the orders that the motors have yet to hear.
mod common;
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use thunderjaw_gym::*;

struct Counting;
static COUNT: AtomicUsize = AtomicUsize::new(0);
// SAFETY: it passes everything on.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 { COUNT.fetch_add(1, Relaxed); unsafe { System.alloc(layout) } }
    unsafe fn dealloc(&self, at: *mut u8, layout: Layout) { unsafe { System.dealloc(at, layout) } }
    unsafe fn realloc(&self, at: *mut u8, layout: Layout, size: usize) -> *mut u8 { COUNT.fetch_add(1, Relaxed); unsafe { System.realloc(at, layout, size) } }
}
#[global_allocator]
static MEMORY: Counting = Counting;

#[test]
fn a_step_needs_no_new_memory() {
    let mut walk = common::walking().env::<f64>().unwrap();
    let mut seen = vec![0.0; walk.sizes().observation()];
    let [first, _, third] = [(); 3].map(|_| {
        walk.reset(1, &mut seen).unwrap();
        let mut steps = |range: std::ops::Range<u16>| {
            let before = COUNT.load(Relaxed);
            for i in range { walk.step(&[0.3 * (f32::from(i) * 0.6).sin(); 12], &mut seen).unwrap(); }
            COUNT.load(Relaxed) - before
        };
        steps(0..2);
        steps(2..1000)
    });
    assert_eq!(third, 0, "after {first} in the same attempt the first time");
}
