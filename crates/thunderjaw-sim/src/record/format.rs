//! What the bytes of a log are.
//!
//! ```text
//! TJLOG, format number       9 bytes
//! header                     length, checksum, then TOML: who wrote it, the names, the scenario
//! a block with the world     a head, then the record
//! blocks of about a second   the same, with the records one after the other
//! a block with the verdict   the same
//! index                      a head of length 0, then the time and the place of every block
//! the end                    the place of the index, TJLOG
//! ```
//!
//! A head is the length, the time as the block begins, a checksum of that time
//! and of the block, and one of these three. So a length that was changed is
//! told from a log that was cut off.
//!
//! Lengths are `u32`, and checksums, times and places have 64 bits, all with
//! the lowest byte first. The records and the index are in postcard. A length
//! does not count itself, nor what stands between it and the bytes.
//!
//! In every format all up to the header and the `thunderjaw` in it stay as
//! they are, so that any version can say which one wrote a log that it cannot
//! read.

use crate::fingerprint::Fingerprint;
use crate::{BodyState, Collision, Keep, Scenario, Simulation, Verdict, World, scenario};
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
use thunderjaw_core::{Action, Duration, Float, FrameTree, Reading, RobotId, Solid, Stamped, Time};

/// What a log begins and ends with.
pub(crate) const MAGIC: &[u8; 5] = b"TJLOG";

/// It goes up with any change to what follows, and with one to a type that a
/// record holds.
pub(crate) const FORMAT: u32 = 1;

/// A block ends with the first step that is so long after its begin.
pub(crate) const BLOCK: Duration = Duration::from_millis(1000);

/// What is known of a run as it starts.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct Header<T: Float = f64> {
    /// The version of Thunderjaw that wrote the log.
    pub thunderjaw: String,
    /// What that was built for, such as `x86_64-linux`.
    pub built_for: String,
    /// How long a step is.
    pub step: Duration,
    /// What the log keeps.
    pub keep: Keep,
    /// The names of the robots. A [`RobotId`] is a place in this list.
    pub robots: Vec<String>,
    /// The names of the sensors with those of their robots, such as
    /// `rover/lidar`. A report has the place in this list beside a reading.
    pub sensors: Vec<String>,
    /// What was played. None if the simulation was put together by a program.
    pub scenario: Option<Scenario<T>>,
}

/// The same as it is written.
#[derive(Serialize)]
#[serde(bound = "")]
struct Written<'a, T: Float> {
    thunderjaw: &'a str,
    built_for: String,
    number: &'a str,
    step: Duration,
    robots: Vec<&'a str>,
    sensors: Vec<&'a str>,
    keep: Keep,
    #[serde(skip_serializing_if = "Option::is_none")]
    scenario: Option<scenario::Written<'a, T>>,
}

/// The number type that a log is in.
pub(crate) fn number<T: Float>() -> &'static str {
    match T::BITS {
        24 => "f32",
        _ => "f64",
    }
}

/// The text of a header.
pub(crate) fn header<T: Float>(
    simulation: &Simulation<T>,
    keep: Keep,
    scenario: Option<&Scenario<T>>,
) -> Result<String, toml::ser::Error> {
    let system = match std::env::consts::OS {
        "" => "unknown",
        system => system,
    };
    toml::to_string(&Written {
        thunderjaw: env!("CARGO_PKG_VERSION"),
        built_for: format!("{}-{system}", std::env::consts::ARCH),
        number: number::<T>(),
        step: simulation.clock().step(),
        robots: simulation.robots().map(|(_, name)| name).collect(),
        sensors: simulation.sensors().map(|(_, name)| name).collect(),
        keep,
        scenario: scenario.map(Scenario::written),
    })
}

/// What a block holds. Written from what is there, and read as its own.
// A log holds the place of a kind in this list and not its name.
#[derive(Serialize, Deserialize)]
#[serde(bound = "")]
pub(crate) enum Record<'a, T: Float> {
    /// The first one, in a block of its own.
    Start(Start<'a, T>),
    /// How the robots are as a block begins. Every later block has it first,
    /// so that whoever begins to read there knows where they stand.
    Stands(Cow<'a, [BodyState<T>]>),
    /// A step.
    Step(Step<'a, T>),
    /// A number of the program's own, from after the step before it.
    Note(Cow<'a, str>, T),
    /// The last one. A run that was stopped early has no verdict.
    End(Option<Cow<'a, Verdict<T>>>),
}

#[derive(Serialize, Deserialize)]
#[serde(bound = "")]
pub(crate) struct Start<'a, T: Float> {
    /// The world itself and not how it was made, so that a later version
    /// cannot make another one of it.
    pub(crate) band: (f64, f64),
    pub(crate) solids: Vec<Solid<f64>>,
    pub(crate) frames: Cow<'a, FrameTree<T>>,
}

impl<'a, T: Float> Start<'a, T> {
    pub(crate) fn new(world: &World, frames: &'a FrameTree<T>) -> Self {
        Self {
            band: world.band(),
            solids: world.solids().map(|(_, solid)| *solid).collect(),
            frames: Cow::Borrowed(frames),
        }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(bound = "")]
pub(crate) struct Step<'a, T: Float> {
    pub(crate) time: Time,
    pub(crate) orders: Cow<'a, [(RobotId, Action<T>)]>,
    pub(crate) faults_on: bool,
    pub(crate) collisions: Cow<'a, [Collision<T>]>,
    pub(crate) readings: Cow<'a, [(u16, Stamped<Reading<T>>)]>,
    pub(crate) fingerprint: u64,
    /// In place of readings that the log is not to keep.
    pub(crate) heard: Option<u64>,
    pub(crate) truth: Option<Cow<'a, [BodyState<T>]>>,
}

/// What stands before each block, and before the index.
pub(crate) struct Head {
    /// Zero before the index, which ends where the log does.
    pub(crate) length: u32,
    /// The time as the block begins. Its steps come after it.
    pub(crate) began: Time,
    /// Of the time and the block.
    pub(crate) checksum: u64,
}

impl Head {
    /// With its own checksum, which comes last.
    pub(crate) const SIZE: usize = 28;

    /// None if the block is too long for its length to be written.
    pub(crate) fn of(block: &[u8], began: Time) -> Option<Self> {
        Some(Self {
            length: u32::try_from(block.len()).ok()?,
            checksum: Self::checksum(block, began),
            began,
        })
    }

    pub(crate) fn checksum(block: &[u8], began: Time) -> u64 {
        checksum(began.as_nanos() as u64, block)
    }

    /// None if it is not as it was written.
    pub(crate) fn from_bytes(bytes: &[u8; Self::SIZE]) -> Option<Self> {
        let (length, rest) = bytes.split_first_chunk()?;
        let (began, rest) = rest.split_first_chunk()?;
        let (checksum, own) = rest.split_first_chunk()?;
        let is_whole = own == self::checksum(0, &bytes[..20]).to_le_bytes();
        is_whole.then(|| Self {
            length: u32::from_le_bytes(*length),
            began: Time::from_nanos(i64::from_le_bytes(*began)),
            checksum: u64::from_le_bytes(*checksum),
        })
    }

    pub(crate) fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut bytes = [0; Self::SIZE];
        bytes[..4].copy_from_slice(&self.length.to_le_bytes());
        bytes[4..12].copy_from_slice(&self.began.as_nanos().to_le_bytes());
        bytes[12..20].copy_from_slice(&self.checksum.to_le_bytes());
        let own = self::checksum(0, &bytes[..20]);
        bytes[20..].copy_from_slice(&own.to_le_bytes());
        bytes
    }
}

/// A checksum of some bytes, and of a number that comes before them.
///
/// It takes eight bytes at a time. A [`Fingerprint`] takes each by itself, and
/// that would be a large part of what a log costs. Each step of this one can
/// be undone, so bytes that differ in one bit never have the same sum.
pub(crate) fn checksum(first: u64, bytes: &[u8]) -> u64 {
    /// 2^64 by the golden ratio, which spreads each bit over many.
    const FACTOR: u64 = 0x9e37_79b9_7f4a_7c15;
    let (words, rest) = bytes.as_chunks::<8>();
    let mut last = [0; 8];
    last[..rest.len()].copy_from_slice(rest);
    let words = words.iter().chain([&last]);
    let words = words.map(|word| u64::from_le_bytes(*word));
    let numbers = [first, bytes.len() as u64].into_iter().chain(words);
    numbers.fold(FACTOR, |sum, number| {
        (sum.rotate_left(23) ^ number).wrapping_mul(FACTOR)
    })
}

/// One number for what was heard in a step: the hash of the bytes that the
/// readings take in a log.
pub(crate) fn heard<'a, T: Float>(
    readings: impl ExactSizeIterator<Item = &'a (u16, Stamped<Reading<T>>)> + Clone,
) -> u64 {
    struct Readings<I>(I);

    impl<I: Iterator<Item: Serialize> + Clone> Serialize for Readings<I> {
        fn serialize<S: serde::Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
            to.collect_seq(self.0.clone())
        }
    }

    let sum = postcard::serialize_with_flavor(&Readings(readings), Hashed(Fingerprint::new()));
    sum.expect("a hash takes any bytes")
}

/// Takes the bytes of a value into a hash, and stores them nowhere.
struct Hashed(Fingerprint);

impl postcard::ser_flavors::Flavor for Hashed {
    type Output = u64;

    fn try_push(&mut self, byte: u8) -> postcard::Result<()> {
        self.0.bytes(&[byte]);
        Ok(())
    }

    fn try_extend(&mut self, bytes: &[u8]) -> postcard::Result<()> {
        self.0.bytes(bytes);
        Ok(())
    }

    fn finalize(self) -> postcard::Result<u64> {
        Ok(self.0.number())
    }
}

#[cfg(test)]
mod tests {
    use super::checksum;

    #[test]
    fn a_checksum_is_the_same_everywhere_and_shows_each_bit() {
        // By a second program, in Python.
        assert_eq!(checksum(0, b""), 0xbec8_feef_c0ca_56c0);
        let text = *b"thunderjaw logs";
        let sum = checksum(7, &text);
        assert_eq!(sum, 0x7676_b13c_9b6f_6b01);
        for bit in 0..8 * text.len() {
            let mut other = text;
            other[bit / 8] ^= 1 << (bit % 8);
            assert_ne!(checksum(7, &other), sum, "bit {bit}");
        }
        assert_ne!(checksum(6, &text), sum);
        // Zeros at the end count too.
        assert_ne!(checksum(7, b"thunderjaw logs\0"), sum);
    }
}
