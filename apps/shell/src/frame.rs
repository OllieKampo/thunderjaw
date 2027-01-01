//! One picture of a scene, packed into bytes for the front end.

use thunderjaw_core::{Duration, Point3, Time, Transform3};

/// What the window shows at one moment.
///
/// Packed, every number is little-endian, and `apps/ui/src/frame.ts` reads
/// them at the same places:
///
/// | Byte | Number | What |
/// | --- | --- | --- |
/// | 0 | `u32` | The layout's [version](Self::VERSION) |
/// | 4 | `u32` | 1 while time stands still, else 0 |
/// | 8 | `u32` | How many markers |
/// | 12 | `u32` | How many points |
/// | 16 | `f64` | The frame's number |
/// | 24 | `f64` | Steps since the start |
/// | 32 | `f64` | Time, in seconds |
/// | 40 | `f64` | The length of a step, in seconds |
/// | 48 | 3 `f64` | The origin |
/// | 72 | 7 `f32` each | The markers: x, y, z, then the rotation x, y, z, w |
/// | then | 3 `f32` each | The points: x, y, z |
///
/// What is read is `f64`, and what is drawn is `f32`. A count is an `f64`
/// too, which is exact up to 2^53, because JavaScript has no other number.
/// The places are such that a typed array can lie over the bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame<'a> {
    /// The frame's number, by which the window says that it was drawn.
    pub number: u64,
    /// How many steps were made since the start.
    pub step: u64,
    /// The moment that it shows.
    pub time: Time,
    /// The length of a step.
    pub step_length: Duration,
    /// Whether time stands still.
    pub paused: bool,
    /// The place in the world that what is drawn is measured from. An `f32`
    /// has seven digits, so 1,000 km out it is off by 6 cm, but by no more
    /// than 0.03 mm within 500 m of this place.
    pub origin: Point3<f64>,
    /// Where each robot is, and which way it faces, in the world.
    pub markers: Vec<Transform3>,
    /// Loose points, in the world. They are only lent, for there may be a
    /// hundred thousand of them in each frame.
    pub points: &'a [Point3<f64>],
}

impl Frame<'_> {
    /// The layout that [`pack`](Self::pack) writes. The front end refuses
    /// any other, so it goes up with every change to the layout.
    pub const VERSION: u32 = 1;

    /// The bytes before the first marker.
    const HEAD: usize = 72;

    /// The place to measure a scene from that lies around `middle`: a whole
    /// number of kilometres, so the lines of a grid stay where they are.
    pub fn origin_near(middle: &Point3<f64>) -> Point3<f64> {
        middle.map(|along| (along / 1_000.0).round() * 1_000.0)
    }

    /// The frame as bytes.
    pub fn pack(&self) -> Vec<u8> {
        let drawn = 7 * self.markers.len() + 3 * self.points.len();
        let mut bytes = Vec::with_capacity(Self::HEAD + 4 * drawn);
        let counts = [self.markers.len() as u32, self.points.len() as u32];
        for number in [Self::VERSION, self.paused.into(), counts[0], counts[1]] {
            bytes.extend(number.to_le_bytes());
        }
        let read = [
            self.number as f64,
            self.step as f64,
            (self.time - Time::ZERO).as_secs(),
            self.step_length.as_secs(),
        ];
        for number in read.iter().chain(self.origin.iter()) {
            bytes.extend(number.to_le_bytes());
        }
        for marker in &self.markers {
            let place = marker.translation - self.origin.coords;
            // nalgebra keeps a quaternion as x, y, z, w, and so does three.js.
            let turn = marker.rotation.coords;
            for number in place.iter().chain(turn.iter()) {
                bytes.extend((*number as f32).to_le_bytes());
            }
        }
        for point in self.points {
            for number in (point - self.origin).iter() {
                bytes.extend((*number as f32).to_le_bytes());
            }
        }
        bytes
    }
}
