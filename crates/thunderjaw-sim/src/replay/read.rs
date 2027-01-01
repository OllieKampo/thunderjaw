//! Finding the parts of a log and taking them apart.

use crate::record::format::{Head, MAGIC, Record, Start, checksum, number};
use crate::scenario::mistake;
use crate::{Error, Header, Keep, Result, Scenario, World};
use serde::Deserialize;
use std::collections::VecDeque;
use std::io::{self, Read, Seek, SeekFrom};
use thunderjaw_core::{Duration, Float, FrameTree, Time};
use toml::Spanned;
use toml::de::{DeTable, DeValue};

/// What a header holds beside the scenario.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Names {
    thunderjaw: String,
    built_for: String,
    number: String,
    step: Duration,
    robots: Vec<String>,
    sensors: Vec<String>,
    keep: Keep,
}

/// What a log is read from.
pub(super) struct Source<R> {
    from: R,
    /// How many bytes there are.
    length: u64,
    /// How many of them are read.
    pub(super) place: u64,
}

impl<R: Read + Seek> Source<R> {
    pub(super) fn new(mut from: R) -> Result<Self> {
        let length = from
            .seek(SeekFrom::End(0))
            .map_err(|error| cannot_read(&error))?;
        let mut new = Self {
            from,
            length,
            place: 0,
        };
        new.go(0)?;
        Ok(new)
    }

    fn go(&mut self, place: u64) -> Result<()> {
        self.place = place;
        if place > self.length {
            // There is nothing to read, and a file refuses a place that is
            // far too large.
            return Ok(());
        }
        let gone = self.from.seek(SeekFrom::Start(place));
        gone.map(drop).map_err(|error| cannot_read(&error))
    }

    /// The next so many bytes. None if there are not so many, and then no
    /// memory is taken for them, for a length can be wrong.
    fn bytes(&mut self, count: u64) -> Result<Option<Vec<u8>>> {
        let has_them = count <= self.length.saturating_sub(self.place);
        let Ok(size) = usize::try_from(count) else {
            return Ok(None);
        };
        if !has_them {
            return Ok(None);
        }
        let mut bytes = vec![0; size];
        let read = self.from.read_exact(&mut bytes);
        read.map_err(|error| cannot_read(&error))?;
        self.place += count;
        Ok(Some(bytes))
    }

    fn array<const N: usize>(&mut self) -> Result<Option<[u8; N]>> {
        let bytes = self.bytes(N as u64)?;
        Ok(bytes.and_then(|bytes| bytes.try_into().ok()))
    }
}

fn cannot_read(error: &io::Error) -> Error {
    Error::LogNotRead {
        kind: error.kind(),
        reason: error.to_string(),
    }
}

pub(super) fn damaged(part: impl Into<String>) -> Error {
    Error::Damaged { part: part.into() }
}

/// What a log of any format begins with.
pub(super) struct Opening {
    pub(super) format: u32,
    pub(super) header: Vec<u8>,
    /// Whether the header is as it was written.
    pub(super) is_whole: bool,
}

/// None if the log ends before its header does.
pub(super) fn read_opening<R: Read + Seek>(from: &mut Source<R>) -> Result<Option<Opening>> {
    match from.array()? {
        Some(magic) if magic == *MAGIC => {}
        _ => return Err(Error::NotALog),
    }
    let numbers = (from.array()?, from.array()?, from.array()?);
    let (Some(format), Some(length), Some(sum)) = numbers else {
        return Ok(None);
    };
    let header = from.bytes(u32::from_le_bytes(length).into())?;
    Ok(header.map(|header| Opening {
        format: u32::from_le_bytes(format),
        is_whole: checksum(0, &header) == u64::from_le_bytes(sum),
        header,
    }))
}

/// Where a block is, and when it begins.
pub(super) struct Block {
    pub(super) began: Time,
    place: u64,
    end: u64,
}

impl Block {
    /// What an error calls it.
    fn name(&self) -> String {
        let began = (self.began - Time::ZERO).as_secs::<f64>();
        format!("the part that begins at {began} s")
    }
}

/// How many bytes come after the index: where it is, and the end of a log.
const TAIL: u64 = 8 + MAGIC.len() as u64;

/// Whether the log ends as one does that was closed.
pub(super) fn is_closed<R: Read + Seek>(from: &mut Source<R>) -> Result<bool> {
    let magic = MAGIC.len() as u64;
    // Of one that was cut off right after its begin, that is also its end.
    if from.length < magic + TAIL {
        return Ok(false);
    }
    from.go(from.length - magic)?;
    Ok(from.array()? == Some(*MAGIC))
}

/// The blocks of a log, and whether it was cut off. If it was, these are the
/// ones that are there as a whole. The header has just been read.
pub(super) fn find_blocks<R: Read + Seek>(from: &mut Source<R>) -> Result<(Vec<Block>, bool)> {
    let first = from.place;
    let is_closed = is_closed(from)?;
    if is_closed {
        from.go(from.length - TAIL)?;
        let place = from.array()?.map_or(0, u64::from_le_bytes);
        if let Some(index) = index_at(from, place)? {
            let ends = index.iter().skip(1).map(|(_, place)| *place).chain([place]);
            let blocks = index.iter().zip(ends);
            let blocks = blocks.map(|(&(began, place), end)| Block { began, place, end });
            return Ok((blocks.collect(), false));
        }
    }
    // It was cut off, maybe where it just looks as if it ended, or its end was
    // changed. That shows on the way from block to block.
    let (mut blocks, mut place) = (Vec::<Block>::new(), first);
    loop {
        from.go(place)?;
        let Some(head) = from.array()? else {
            return Ok((blocks, true));
        };
        let Some(head) = Head::from_bytes(&head) else {
            return Err(match &blocks[..] {
                _ if is_closed => damaged("its index"),
                [] => damaged("its world"),
                [_] => damaged("what comes after its world"),
                [.., last] => damaged(format!("what comes after {}", last.name())),
            });
        };
        if head.length == 0 {
            return match index_at(from, place)? {
                _ if is_closed => Err(damaged("its index")),
                Some(_) => Err(damaged("its last bytes")),
                None => Ok((blocks, true)),
            };
        }
        let end = from.place + u64::from(head.length);
        if end > from.length {
            return Ok((blocks, true));
        }
        let began = head.began;
        blocks.push(Block { began, place, end });
        place = end;
    }
}

/// The index that begins at this byte. None if it does not, or not whole.
fn index_at<R: Read + Seek>(from: &mut Source<R>, place: u64) -> Result<Option<Vec<(Time, u64)>>> {
    from.go(place)?;
    let head = from.array()?.and_then(|head| Head::from_bytes(&head));
    let size = (from.length.saturating_sub(TAIL)).saturating_sub(from.place);
    let (Some(head), Some(index)) = (head, from.bytes(size)?) else {
        return Ok(None);
    };
    let is_whole = head.checksum == Head::checksum(&index, head.began);
    Ok(postcard::from_bytes(&index).ok().filter(|_| is_whole))
}

pub(super) fn read_block<R: Read + Seek, T: Float>(
    from: &mut Source<R>,
    block: &Block,
) -> Result<VecDeque<Record<'static, T>>> {
    let broken = || damaged(block.name());
    from.go(block.place)?;
    let head = from.array()?.and_then(|head| Head::from_bytes(&head));
    let head = head.ok_or_else(broken)?;
    let size = block.end.saturating_sub(from.place);
    let bytes = from.bytes(size)?.ok_or_else(broken)?;
    if size != u64::from(head.length) || head.checksum != Head::checksum(&bytes, head.began) {
        return Err(broken());
    }
    let (mut records, mut rest) = (VecDeque::new(), &bytes[..]);
    while !rest.is_empty() {
        let (record, after) = postcard::take_from_bytes(rest).map_err(|_| broken())?;
        records.push_back(record);
        rest = after;
    }
    Ok(records)
}

/// The version that wrote a log, which stands in the same place in every
/// format.
pub(super) fn version(header: &[u8]) -> Option<String> {
    #[derive(Deserialize)]
    struct Version {
        thunderjaw: String,
    }
    let version: Version = toml::from_slice(header).ok()?;
    Some(version.thunderjaw)
}

pub(super) fn read_header<T: Float>(text: &[u8]) -> Result<Header<T>> {
    let text = std::str::from_utf8(text).map_err(|_| damaged("its header"))?;
    let told = |error: toml::de::Error| mistake(text, &error).within("the header".to_owned());
    let mut table = DeTable::parse(text).map_err(told)?;
    let scenario = table.get_mut().remove("scenario");
    let names = Names::deserialize(toml::de::Deserializer::from(table)).map_err(told)?;
    if names.number != number::<T>() {
        return Err(Error::OtherNumbers {
            found: names.number,
            asked: number::<T>(),
        });
    }
    let scenario = scenario.map(|scenario| {
        let (place, DeValue::Table(table)) = (scenario.span(), scenario.into_inner()) else {
            return Err(damaged("its header"));
        };
        Scenario::from_table(text, Spanned::new(place, table))
            .map_err(|error| error.within("the scenario in the header".to_owned()))
    });
    Ok(Header {
        thunderjaw: names.thunderjaw,
        built_for: names.built_for,
        step: names.step,
        keep: names.keep,
        robots: names.robots,
        sensors: names.sensors,
        scenario: scenario.transpose()?,
    })
}

pub(super) fn place<T: Float>(start: Start<'static, T>) -> Result<(World, FrameTree<T>)> {
    let mut world = World::new();
    world.set_band(start.band.0, start.band.1)?;
    for solid in start.solids {
        solid.validate()?;
        world.keep(solid);
    }
    Ok((world, start.frames.into_owned()))
}
