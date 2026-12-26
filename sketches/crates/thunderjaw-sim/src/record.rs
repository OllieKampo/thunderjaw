//! A log, from start to end:
//!
//! ```text
//! TJLOG, format number        9 bytes
//! header                      length, then TOML: who wrote it, the names, the scenario
//! a block with the world      length, checksum, first time, then the record
//! blocks of about a second    the same, with the records one after the other
//! index                       length 0, then the time and place of every block
//! ```
//!
//! A log that was cut off has no index. Its blocks are then found one by one.
use crate::{BodyState, Error, Patch, Report, Result, Scenario, Simulation, Solid, SolidId, Terrain, World};
use postcard::ser_flavors::Flavor;
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::io::{Read, Seek, SeekFrom, Write};
use std::mem;
use thunderjaw_core::{Duration, Float, FrameId, FrameTree, JointState, Point3, RobotId, Time, Transform3, Vector3};

const MAGIC: &[u8; 5] = b"TJLOG";
const FORMAT: u32 = 1;
const BLOCK: Duration = Duration::from_millis(1000);

/// How much a log keeps. Orders, collisions and fingerprints are always there, so even the
/// smallest log can be run again and checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Keep {
    pub truth_every: Duration, // for drawing. Between two of them a pose is interpolated
    pub readings: bool,
}

impl Default for Keep {
    fn default() -> Self { Self { truth_every: Duration::from_millis(20), readings: true } }
}

/// Everything that moves, as it truly is.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "")]
pub struct Truth<T: Float = f64> {
    pub robots: Vec<BodyState<T>>,
    pub movers: Vec<(SolidId, Transform3<T>)>, // each solid they are made of
    pub targets: Vec<(Point3<T>, Vector3<T>)>,
    pub joints: Vec<(RobotId, JointState<T>)>, // of the robots that have them
}

/// One step, as the log has it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "")]
pub struct Entry<T: Float = f64> {
    /// The same report the live run gave, so an algorithm can be fed from either.
    pub report: Report<T>,
    pub state: u64, // a fingerprint of the truth
    pub heard: u64, // and one of the readings
    pub truth: Option<Truth<T>>, // missing on most steps, and always from a real robot
    #[serde(skip)]
    pub notes: Vec<(String, T)>, // made after this step
}

impl<T: Float> Entry<T> {
    pub(crate) fn new(report: Report<T>, truth: Option<Truth<T>>) -> Self {
        let (state, heard) = (truth.as_ref().map_or(0, digest), digest(&report.readings));
        Self { report, state, heard, truth, notes: vec![] }
    }
}

/// New kinds go at the end, so that the ones before keep their numbers.
#[derive(Serialize, Deserialize)]
#[serde(bound = "")]
enum Record<T: Float> {
    /// The world itself and not how it was made, so a later generator cannot change an old log.
    Start { solids: Vec<Solid<f64>>, terrain: Option<Terrain>, friction: Option<f64>, patches: Vec<Patch>, band: (f64, f64), frames: FrameTree<T> },
    Step(Entry<T>),
    Note(String, T),
    /// What was put into the world just before the step that follows.
    Put(Vec<Solid<T>>),
    /// All that has been put there by now, at the start of a block, so that `seek` can begin there.
    Stands(Vec<Solid<T>>),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "")]
pub struct Header<T: Float = f64> {
    pub thunderjaw: String, // the version that wrote it
    pub built_for: String,  // `x86_64-linux`
    pub number: String,     // `f64` or `f32`
    pub robots: Vec<String>,
    pub sensors: Vec<String>, // in the order of the numbers that readings carry
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scenario: Option<Scenario<T>>, // missing from a real robot
}

/// FNV-1a over the bytes a value takes in a log, without writing them anywhere.
pub(crate) fn digest(value: &impl Serialize) -> u64 {
    postcard::serialize_with_flavor(value, Fnv(0xcbf2_9ce4_8422_2325)).expect("nothing to run out of")
}

struct Fnv(u64);

impl Flavor for Fnv {
    type Output = u64;
    fn try_push(&mut self, byte: u8) -> postcard::Result<()> {
        self.0 = (self.0 ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3);
        Ok(())
    }
    fn finalize(self) -> postcard::Result<u64> { Ok(self.0) }
}

pub(crate) struct Recorder<T: Float> {
    to: Box<dyn Write + Send>,
    keep: Keep,
    written: u64,              // bytes so far
    blocks: Vec<(Time, u64)>,  // when each begins, and where
    block: Vec<u8>,            // the one being filled
    began: Time,
    truth_due: Time,
    stands: Vec<Solid<T>>, // put into the world so far
}

impl<T: Float> Recorder<T> {
    pub fn new(
        to: Box<dyn Write + Send>,
        keep: Keep,
        simulation: &Simulation<T>,
        scenario: Option<Scenario<T>>,
    ) -> Result<Self> {
        let (robots, sensors) = (simulation.robot_names().map(str::to_owned).collect(), simulation.sensor_names().map(str::to_owned).collect());
        Self::begin(to, keep, simulation.clock().now(), simulation.world(), simulation.frames(), [robots, sensors], scenario)
    }

    fn begin(
        to: Box<dyn Write + Send>, keep: Keep, now: Time, world: &World, frames: &FrameTree<T>,
        [robots, sensors]: [Vec<String>; 2], scenario: Option<Scenario<T>>,
    ) -> Result<Self> {
        let header = Header {
            thunderjaw: env!("CARGO_PKG_VERSION").to_owned(),
            built_for: format!("{}-{}", std::env::consts::ARCH, std::env::consts::OS),
            number: std::any::type_name::<T>().to_owned(),
            robots, sensors, scenario,
        };
        let header = toml::to_string(&header).map_err(|error| Error::Scenario(error.to_string()))?;
        let mut new = Self {
            to,
            keep,
            written: 0,
            blocks: vec![],
            block: vec![],
            began: now,
            truth_due: now,
            stands: vec![],
        };
        new.write(MAGIC)?;
        new.write(&FORMAT.to_le_bytes())?;
        new.write(&(header.len() as u32).to_le_bytes())?;
        new.write(header.as_bytes())?;
        let solids = world.solids().map(|(_, solid)| *solid).collect();
        let (terrain, friction, patches, band) = (world.terrain().cloned(), world.friction, world.patches.clone(), world.band);
        new.push(&Record::Start { solids, terrain, friction, patches, band, frames: frames.clone() });
        new.end_block()?; // at once, so that no log is without it
        Ok(new)
    }

    /// Writes one step and gives the report back.
    pub fn step(&mut self, mut entry: Entry<T>) -> Result<Report<T>> {
        let time = entry.report.time;
        if time - self.began >= BLOCK {
            self.end_block()?;
            self.began = time;
            if !self.stands.is_empty() { self.push(&Record::Stands(self.stands.clone())) }
        }
        if time < self.truth_due {
            entry.truth = None;
        } else {
            self.truth_due = self.truth_due + self.keep.truth_every;
        }
        let mut unkept = vec![];
        if !self.keep.readings {
            unkept = mem::take(&mut entry.report.readings);
        }
        let put = mem::take(&mut entry.report.put);
        if !put.is_empty() {
            self.stands.extend(&put);
            self.push(&Record::Put(put.clone()));
        }
        let record = Record::Step(entry);
        self.push(&record);
        let Record::Step(Entry { mut report, .. }) = record else { unreachable!() };
        report.readings.append(&mut unkept);
        report.put = put;
        Ok(report)
    }

    pub fn note(&mut self, name: &str, value: T) -> Result<()> {
        self.push(&Record::Note(name.to_owned(), value));
        Ok(())
    }

    pub fn finish(mut self) -> Result<()> {
        self.end_block()?;
        let place = self.written;
        let index = postcard::to_allocvec(&self.blocks).expect("fits in memory");
        self.write(&0_u32.to_le_bytes())?; // a block of no length: the index comes next
        self.write(&index)?;
        self.write(&place.to_le_bytes())?; // last, where a reader looks first
        self.write(MAGIC)?;
        Ok(self.to.flush()?)
    }

    fn push(&mut self, record: &Record<T>) {
        let block = mem::take(&mut self.block);
        self.block = postcard::to_extend(record, block).expect("fits in memory");
    }

    fn end_block(&mut self) -> Result<()> {
        self.blocks.push((self.began, self.written));
        let block = mem::take(&mut self.block);
        let mut head = Vec::with_capacity(Head::SIZE);
        head.extend((block.len() as u32).to_le_bytes());
        head.extend(checksum(&block).to_le_bytes());
        head.extend(self.began.as_nanos().to_le_bytes());
        self.write(&head)?;
        self.write(&block)?;
        self.block = block;
        self.block.clear(); // and use its memory again
        Ok(())
    }

    fn write(&mut self, bytes: &[u8]) -> Result<()> {
        self.written += bytes.len() as u64;
        Ok(self.to.write_all(bytes)?)
    }
}

/// Writes the log of a run that happened elsewhere, on a real robot or in another simulator, so that
/// one reader, one replay and one view serve them all.
pub struct LogWriter<T: Float = f64>(Recorder<T>);

impl<T: Float> LogWriter<T> {
    /// A scenario is only there to tell what the robots look like. Without a truth and an order for
    /// every step such a log can be watched and compared, and not run again.
    pub fn new(to: impl Write + Send + 'static, world: &World, robots: &[&str], sensors: &[&str], scenario: Option<Scenario<T>>) -> Result<Self> {
        let mut frames = FrameTree::new();
        for robot in robots { frames.add(FrameId::WORLD, robot, Transform3::identity())?; }
        let names = [robots, sensors].map(|names| names.iter().map(|&name| name.to_owned()).collect());
        let all = Keep { truth_every: Duration::ZERO, readings: true };
        Recorder::begin(Box::new(to), all, Time::ZERO, world, &frames, names, scenario).map(Self)
    }

    /// What was said, read and seen up to a moment, as much of it as is known.
    pub fn step(&mut self, report: Report<T>, truth: Option<Truth<T>>) -> Result<()> { self.0.step(Entry::new(report, truth)).map(|_| ()) }
    pub fn note(&mut self, name: &str, value: T) -> Result<()> { self.0.note(name, value) }
    pub fn finish(self) -> Result<()> { self.0.finish() }
}

fn checksum(block: &[u8]) -> u64 {
    let mut sum = Fnv(0xcbf2_9ce4_8422_2325);
    block.iter().for_each(|&byte| sum.try_push(byte).expect("never full"));
    sum.0
}

/// What stands before each block.
struct Head {
    length: u32,
    checksum: u64,
    began: Time,
}

impl Head {
    const SIZE: usize = 20;

    fn read(from: &mut impl Read) -> Result<Self> {
        let (length, checksum) = (u32::from_le_bytes(take(from)?), u64::from_le_bytes(take(from)?));
        let began = Time::from_nanos(i64::from_le_bytes(take(from)?));
        Ok(Self { length, checksum, began })
    }
}

fn take<const N: usize>(from: &mut impl Read) -> Result<[u8; N]> {
    let mut bytes = [0; N];
    from.read_exact(&mut bytes)?;
    Ok(bytes)
}

/// A log being read back. It gives the same reports as the run did.
pub struct Replay<R, T: Float = f64> {
    from: R,
    header: Header<T>,
    blocks: Vec<(Time, u64)>,
    next: usize, // which block to load
    loaded: VecDeque<Record<T>>,
    start: World,
    world: World,
    frames: FrameTree<T>,
}

/// The first step where two runs part, and what parted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Difference {
    pub time: Time,
    pub what: What,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum What {
    World,
    Orders,
    Truth,
    Readings,
    /// One of them stops sooner.
    Length,
}

impl<R: Read + Seek, T: Float> Replay<R, T> {
    pub fn open(mut from: R) -> Result<Self> {
        if take(&mut from).ok() != Some(*MAGIC) {
            return Err(Error::NotALog);
        }
        let found = u32::from_le_bytes(take(&mut from)?);
        if found > FORMAT {
            return Err(Error::TooNew { found, known: FORMAT });
        }
        // Each older format keeps a reader of its own here, which gives today's types.
        let length = u32::from_le_bytes(take(&mut from)?);
        let mut header = String::new();
        from.by_ref().take(length.into()).read_to_string(&mut header)?;
        let header: Header<T> = read_header(&header)?;

        let first = from.stream_position()?;
        let blocks = match read_index(&mut from) {
            Ok(blocks) => blocks,
            Err(_) => find_blocks(&mut from, first)?,
        };
        let (loaded, empty) = (VecDeque::new(), World::new());
        let (start, world, frames) = (empty.clone(), empty, FrameTree::new());
        let mut new = Self { from, header, blocks, next: 0, loaded, start, world, frames };
        new.load()?;
        let Some(Record::Start { solids, terrain, friction, patches, band, frames }) = new.loaded.pop_front() else {
            return Err(Error::Damaged { block: 0 });
        };
        (new.start.band, new.start.friction, new.start.patches, new.frames) = (band, friction, patches, frames);
        if let Some(terrain) = terrain { new.start.set_terrain(terrain)? }
        solids.into_iter().for_each(|solid| { new.start.add(solid); });
        new.world = new.start.clone();
        Ok(new)
    }

    pub fn header(&self) -> &Header<T> { &self.header }

    /// The world as it stood at the last truth that was read, for drawing.
    pub fn world(&self) -> &World { &self.world }

    /// Where every robot and sensor was at that same moment.
    pub fn frames(&self) -> &FrameTree<T> { &self.frames }

    /// The next step, or `None` at the end.
    pub fn step(&mut self) -> Result<Option<Entry<T>>> {
        while self.loaded.is_empty() {
            if self.next == self.blocks.len() {
                return Ok(None);
            }
            self.load()?;
        }
        let mut put = vec![];
        let mut entry = loop {
            match self.loaded.pop_front() {
                Some(Record::Step(entry)) => break entry,
                Some(Record::Put(solids)) => put = solids,
                Some(Record::Stands(_)) => {} // only for `seek`
                _ => return Err(Error::NotALog),
            }
        };
        put.iter().for_each(|solid| { self.world.add(*solid); });
        entry.report.put = put;
        while matches!(self.loaded.front(), Some(Record::Note(..))) {
            let Some(Record::Note(name, value)) = self.loaded.pop_front() else { unreachable!() };
            entry.notes.push((name, value));
        }
        if let Some(truth) = &entry.truth {
            truth.movers.iter().for_each(|(id, at)| self.world.place(*id, *at));
            for (name, robot) in self.header.robots.iter().zip(&truth.robots) {
                self.frames.set(FrameId::named(name), robot.pose)?;
            }
        }
        Ok(Some(entry))
    }

    /// Makes the first step at or after `time` the next one. It reads one block and no more.
    pub fn seek(&mut self, time: Time) -> Result<()> {
        self.next = self.blocks.partition_point(|(began, _)| *began <= time).saturating_sub(1);
        self.load()?;
        self.world = self.start.clone();
        if let Some(Record::Stands(solids)) = self.loaded.front() { solids.iter().for_each(|solid| { self.world.add(*solid); }) }
        // A note goes with the step before it, and what was put there with the step after it.
        let late = |record: &Record<T>| matches!(record, Record::Step(entry) if entry.report.time >= time);
        let mut early = self.loaded.iter().position(late).unwrap_or(self.loaded.len());
        if early > 0 && matches!(self.loaded[early - 1], Record::Put(_)) { early -= 1 }
        for record in self.loaded.drain(..early) {
            if let Record::Put(solids) = record { solids.iter().for_each(|solid| { self.world.add(*solid); }) }
        }
        Ok(())
    }

    fn load(&mut self) -> Result<()> {
        let Some(&(_, place)) = self.blocks.get(self.next) else { return Ok(()) };
        self.from.seek(SeekFrom::Start(place))?;
        let head = Head::read(&mut self.from)?;
        let mut block = vec![0; head.length as usize];
        self.from.read_exact(&mut block)?;
        let damaged = Error::Damaged { block: self.next };
        if checksum(&block) != head.checksum {
            return Err(damaged);
        }
        self.loaded.clear();
        let mut rest = &block[..];
        while !rest.is_empty() {
            let Ok((record, after)) = postcard::take_from_bytes(rest) else { return Err(damaged) };
            self.loaded.push_back(record);
            rest = after;
        }
        self.next += 1;
        Ok(())
    }

    /// Runs the scenario again with the orders that were given, and finds the first step that
    /// comes out differently. `None` means that this build repeats the run exactly.
    pub fn rerun(&mut self) -> Result<Option<Difference>> {
        let mut again = self.header.scenario.as_ref().ok_or(Error::NoScenario)?.build()?;
        self.seek(Time::ZERO)?;
        if !same_world(again.world(), &self.start) {
            return Ok(Some(Difference { time: Time::ZERO, what: What::World }));
        }
        // A sensor written for one program is not in the scenario, and changes nothing else.
        let same_sensors = again.sensor_names().eq(self.header.sensors.iter());
        while let Some(then) = self.step()? {
            again.switch_faults(then.report.faults_on);
            for (robot, action) in &then.report.orders {
                again.send(*robot, action.clone())?;
            }
            for (robot, shove) in &then.report.shoves {
                again.push(*robot, shove.clone())?;
            }
            for solid in &then.report.put { again.put(*solid)? }
            let time = again.step()?.time;
            if again.fingerprint() != then.state {
                return Ok(Some(Difference { time, what: What::Truth }));
            }
            if same_sensors && digest(&again.report().readings) != then.heard {
                return Ok(Some(Difference { time, what: What::Readings }));
            }
        }
        Ok(None)
    }

    /// The same question about another log, from the app or from another machine.
    pub fn compare<S: Read + Seek>(&mut self, other: &mut Replay<S, T>) -> Result<Option<Difference>> {
        self.seek(Time::ZERO)?;
        other.seek(Time::ZERO)?;
        if !same_world(&self.start, &other.start) {
            return Ok(Some(Difference { time: Time::ZERO, what: What::World }));
        }
        let same_sensors = self.header.sensors == other.header.sensors; // as in `rerun`
        let mut last = Time::ZERO;
        loop {
            let what = match (self.step()?, other.step()?) {
                (None, None) => return Ok(None),
                (Some(a), Some(b)) => {
                    last = a.report.time;
                    if (&a.report.orders, &a.report.shoves, &a.report.put) != (&b.report.orders, &b.report.shoves, &b.report.put) { What::Orders }
                    else if a.state != b.state { What::Truth }
                    else if same_sensors && a.heard != b.heard { What::Readings }
                    else { continue }
                }
                _ => What::Length,
            };
            return Ok(Some(Difference { time: last, what }));
        }
    }
}

fn same_world(a: &World, b: &World) -> bool {
    (a.band, a.friction, &a.patches, a.terrain()) == (b.band, b.friction, &b.patches, b.terrain()) && a.solids().map(|(_, solid)| solid).eq(b.solids().map(|(_, solid)| solid))
}

fn read_header<T: Float>(text: &str) -> Result<Header<T>> {
    #[derive(Deserialize)]
    struct Number {
        number: String,
    }
    let told = |error: toml::de::Error| Error::Scenario(error.to_string());
    let Number { number } = toml::from_str(text).map_err(told)?;
    if number != std::any::type_name::<T>() {
        return Err(Error::OtherNumber { found: number });
    }
    toml::from_str(text).map_err(told)
}

/// The index is found from the end: a place, and the magic word.
fn read_index(from: &mut (impl Read + Seek)) -> Result<Vec<(Time, u64)>> {
    let tail = from.seek(SeekFrom::End(-(8 + MAGIC.len() as i64)))?;
    let place = u64::from_le_bytes(take(from)?);
    if take(from)? != *MAGIC || place + 4 > tail {
        return Err(Error::NotALog); // cut off
    }
    from.seek(SeekFrom::Start(place + 4))?;
    let mut index = vec![0; (tail - place - 4) as usize];
    from.read_exact(&mut index)?;
    postcard::from_bytes(&index).map_err(|_| Error::NotALog)
}

/// Steps from head to head, up to the last block that is all there.
fn find_blocks(from: &mut (impl Read + Seek), first: u64) -> Result<Vec<(Time, u64)>> {
    let end = from.seek(SeekFrom::End(0))?;
    let (mut place, mut blocks) = (first, vec![]);
    while place + Head::SIZE as u64 <= end {
        from.seek(SeekFrom::Start(place))?;
        let head = Head::read(from)?;
        let next = place + Head::SIZE as u64 + u64::from(head.length);
        if head.length == 0 || next > end {
            break;
        }
        blocks.push((head.began, place));
        place = next;
    }
    Ok(blocks)
}
