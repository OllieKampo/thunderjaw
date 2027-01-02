//! Writing a run down, step by step.

pub(crate) mod format;

use crate::scenario::cannot_write;
use crate::{BodyState, Error, Result, Scenario, Simulation, Verdict};
pub use format::Header;
use format::{BLOCK, FORMAT, Head, MAGIC, Record, Start, Step, checksum, header, heard};
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
use std::io::Write;
use thunderjaw_core::{Duration, Float, Time};

/// How much a log keeps.
///
/// The orders, the collisions and the fingerprints of every step are always
/// there. So even the smallest log can be run again and compared.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Keep {
    /// How often to keep where the robots truly are, which is there to be
    /// drawn. 20 ms unless it is set, and with zero it is every step.
    pub truth_every: Duration,
    /// Whether to keep what the sensors read, as it is unless it is set. The
    /// readings are most of a log.
    pub readings: bool,
}

impl Default for Keep {
    fn default() -> Self {
        Self {
            truth_every: Duration::from_millis(20),
            readings: true,
        }
    }
}

/// Writes a log of a [`Simulation`].
///
/// A [`Run`](crate::Run) has one of its own, which
/// [`Run::record`](crate::Run::record) starts. This one is for a simulation
/// that a program steps itself:
///
/// ```
/// use thunderjaw_core::Duration;
/// use thunderjaw_sim::{Keep, Recorder, Simulation, World};
///
/// let mut simulation = Simulation::<f64>::new(World::new(), Duration::from_millis(2), 7)?;
/// // Add robots and sensors here. The log names them as it starts.
/// let mut log = Recorder::new(Vec::new(), Keep::default(), &simulation, None)?;
/// for _ in 0..500 {
///     simulation.step()?;
///     log.step(&simulation)?;
/// }
/// // Without this, the log counts as one that was cut off.
/// let log: Vec<u8> = log.finish(None)?;
/// assert!(log.starts_with(b"TJLOG"));
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
///
/// It holds up to a second of the run in memory and then writes it in one go,
/// so a `File` needs no buffer round it. If the program ends before its time,
/// that second is lost, and all before it is there.
pub struct Recorder<W, T: Float = f64> {
    to: W,
    keep: Keep,
    /// How many robots and sensors the header names.
    named: [usize; 2],
    step: Duration,
    now: Time,
    /// How many bytes were written.
    written: u64,
    /// When each block begins, and at which byte.
    blocks: Vec<(Time, u64)>,
    /// The one that is being filled.
    block: Vec<u8>,
    began: Time,
    is_full: bool,
    /// How the robots are after the last step.
    truth: Vec<BodyState<T>>,
    truth_due: Time,
    /// What went wrong as it wrote. Nothing is written after that.
    failed: Option<Error>,
}

impl<W: Write, T: Float> Recorder<W, T> {
    /// Starts a log of a simulation that has made no step yet. With the
    /// scenario that gave it, the log can be run again.
    ///
    /// Refused is a simulation that has made a step, and what cannot be
    /// written.
    pub fn new(
        to: W,
        keep: Keep,
        simulation: &Simulation<T>,
        scenario: Option<&Scenario<T>>,
    ) -> Result<Self> {
        let now = simulation.clock().now();
        if now != Time::ZERO {
            return Err(Error::HasBegun { time: now });
        }
        let header = header(simulation, keep, scenario).map_err(|error| cannot_write(&error))?;
        let mut new = Self {
            to,
            keep,
            named: [simulation.robots().len(), simulation.sensors().len()],
            step: simulation.clock().step(),
            now,
            written: 0,
            blocks: Vec::new(),
            block: Vec::new(),
            began: now,
            is_full: false,
            truth: Vec::new(),
            truth_due: now + keep.truth_every,
            failed: None,
        };
        new.write(MAGIC)?;
        new.write(&FORMAT.to_le_bytes())?;
        let length = u32::try_from(header.len()).map_err(|_| new.fail_as_too_long())?;
        new.write(&length.to_le_bytes())?;
        new.write(&checksum(0, header.as_bytes()).to_le_bytes())?;
        new.write(header.as_bytes())?;
        let start = Start::new(simulation.world(), simulation.frames());
        new.push(&Record::Start(start));
        // At once, so that no log is without it.
        new.end_block()?;
        new.look(simulation);
        new.begin_block();
        Ok(new)
    }

    /// Takes in the step that the simulation has just made. Call it after each
    /// one.
    ///
    /// Refused are a step that is not the next one, and a robot or a sensor
    /// that was added since the log began. If the log cannot be written, this
    /// and every later call say why.
    pub fn step(&mut self, simulation: &Simulation<T>) -> Result<()> {
        self.check()?;
        let (next, time) = (self.now + self.step, simulation.clock().now());
        if time != next {
            return Err(Error::NotTheNextStep { next, time });
        }
        let (robots, sensors) = (simulation.robots(), simulation.sensors());
        let [some, others] = self.named;
        let (mut late, mut later) = (robots.skip(some), sensors.skip(others));
        let late = late.next().map(|(_, name)| name);
        if let Some(name) = late.or_else(|| later.next().map(|(_, name)| name)) {
            let name = name.to_owned();
            return Err(Error::JoinedLate { name });
        }

        if self.is_full {
            self.end_block()?;
            self.begin_block();
        }
        self.look(simulation);
        self.now = time;
        self.is_full = time - self.began >= BLOCK;
        let is_due = time >= self.truth_due;
        if is_due {
            self.truth_due += self.keep.truth_every;
        }
        let report = simulation.report();
        let (readings, heard) = match self.keep.readings || report.readings.is_empty() {
            true => (&report.readings[..], None),
            false => (&[][..], Some(heard(report.readings.iter()))),
        };
        let truth = std::mem::take(&mut self.truth);
        self.push(&Record::Step(Step {
            time,
            orders: Cow::Borrowed(&report.orders),
            faults_on: report.faults_on,
            collisions: Cow::Borrowed(&report.collisions),
            readings: Cow::Borrowed(readings),
            fingerprint: simulation.fingerprint(),
            heard,
            // The last one of a block too. Whoever reads on into the next
            // block and whoever begins there then know the same.
            truth: (is_due || self.is_full).then(|| Cow::Borrowed(&truth[..])),
        }));
        self.truth = truth;
        Ok(())
    }

    /// Takes in a number of the program's own, which is then a part of the
    /// last step.
    pub fn note(&mut self, name: &str, value: T) {
        if self.failed.is_none() {
            self.push(&Record::Note(Cow::Borrowed(name), value));
        }
    }

    /// Writes what is left and closes the log, with the verdict of the run if
    /// there is one. Gives back what it wrote to.
    pub fn finish(mut self, verdict: Option<&Verdict<T>>) -> Result<W> {
        self.check()?;
        self.end_block()?;
        self.begin_block();
        self.push(&Record::End(verdict.map(Cow::Borrowed)));
        self.end_block()?;

        let place = self.written;
        let index = postcard::to_allocvec(&self.blocks).expect("it is only numbers");
        let head = Head {
            length: 0,
            began: self.now,
            checksum: Head::checksum(&index, self.now),
        };
        self.write(&head.to_bytes())?;
        self.write(&index)?;
        // Last, where a reader looks first.
        self.write(&place.to_le_bytes())?;
        self.write(MAGIC)?;
        match self.to.flush() {
            Ok(()) => Ok(self.to),
            Err(error) => Err(self.fail(&error)),
        }
    }

    /// The block that is being filled, as it would be written now, and one that
    /// has how the robots are after its last step.
    pub(crate) fn rest(&self) -> Vec<u8> {
        let stands = Record::Stands(Cow::Borrowed(&self.truth));
        let stands = postcard::to_allocvec(&stands).expect("a list takes any bytes");
        let blocks = [(&self.block, self.began), (&stands, self.now)];
        let blocks = blocks.map(|(block, began)| {
            let head = Head::of(block, began)?;
            Some([&head.to_bytes()[..], block].concat())
        });
        // One that is too long is refused when it is written.
        let blocks: Option<Vec<_>> = blocks.into_iter().collect();
        blocks.unwrap_or_default().concat()
    }

    /// Takes down how the robots are.
    fn look(&mut self, simulation: &Simulation<T>) {
        let robots = simulation.robots();
        let states = robots.filter_map(|(id, _)| simulation.robot(id));
        self.truth.clear();
        self.truth.extend(states.map(|robot| *robot.state()));
    }

    fn push(&mut self, record: &Record<'_, T>) {
        let block = std::mem::take(&mut self.block);
        self.block = postcard::to_extend(record, block).expect("a list takes any bytes");
    }

    fn begin_block(&mut self) {
        let truth = std::mem::take(&mut self.truth);
        self.push(&Record::Stands(Cow::Borrowed(&truth)));
        self.truth = truth;
    }

    /// Writes the block. The next one begins now.
    fn end_block(&mut self) -> Result<()> {
        let block = std::mem::take(&mut self.block);
        let head = Head::of(&block, self.began).ok_or_else(|| self.fail_as_too_long())?;
        self.blocks.push((self.began, self.written));
        self.write(&head.to_bytes())?;
        self.write(&block)?;
        // To use its memory again.
        self.block = block;
        self.block.clear();
        self.began = self.now;
        self.is_full = false;
        Ok(())
    }

    fn write(&mut self, bytes: &[u8]) -> Result<()> {
        match self.to.write_all(bytes) {
            Ok(()) => {
                self.written += bytes.len() as u64;
                Ok(())
            }
            Err(error) => Err(self.fail(&error)),
        }
    }

    fn check(&self) -> Result<()> {
        self.failed.clone().map_or(Ok(()), Err)
    }

    fn fail(&mut self, error: &std::io::Error) -> Error {
        let error = Error::LogNotWritten {
            kind: error.kind(),
            reason: error.to_string(),
        };
        self.failed = Some(error.clone());
        error
    }

    fn fail_as_too_long(&mut self) -> Error {
        let reason = "a part of it is longer than 4 GB";
        self.fail(&std::io::Error::new(
            std::io::ErrorKind::FileTooLarge,
            reason,
        ))
    }
}
