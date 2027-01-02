//! Reading a log back.

mod again;
mod read;

#[cfg(doc)]
use crate::Keep;
use crate::record::format::{FORMAT, Record, Step};
use crate::{BodyState, Error, Header, Report, Result, Verdict, World};
pub use again::{Comparison, Difference, What};
use read::{
    Block, Source, damaged, find_blocks, is_closed, place, read_block, read_header, read_opening,
    version,
};
use std::borrow::Cow;
use std::collections::VecDeque;
use std::io::{Read, Seek};
use thunderjaw_core::{Float, FrameId, FrameTree, Time};

/// A log that is read back. It gives the reports that the run gave, so what
/// was fed from the run can be fed from its log.
///
/// ```no_run
/// use thunderjaw_core::{LaserScan, Time};
/// use thunderjaw_sim::Replay;
///
/// let mut log = Replay::<_>::open(std::fs::File::open("route.tjlog")?)?;
/// println!("{:?}, written by {}", log.verdict(), log.header().thunderjaw);
///
/// // From 5 s on.
/// log.seek(Time::from_nanos(5_000_000_000))?;
/// while let Some(step) = log.step()? {
///     println!("{:?}", step.report.collisions);
/// }
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// It reads one block of about a second at a time, so a file needs no buffer
/// round it, and a long log takes no more memory than a short one.
pub struct Replay<R, T: Float = f64> {
    from: Source<R>,
    header: Header<T>,
    /// The first one is the world's.
    blocks: Vec<Block>,
    /// The block after the one that is loaded.
    next: usize,
    loaded: VecDeque<Record<'static, T>>,
    world: World,
    frames: FrameTree<T>,
    first_notes: Vec<(String, T)>,
    ends: Time,
    /// How the robots were after the last step.
    last: Option<Vec<BodyState<T>>>,
    was_cut_off: bool,
    verdict: Option<Verdict<T>>,
}

/// One step, as a log has it.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct Entry<T: Float = f64> {
    /// What the run reported. If the log was to [keep](Keep) no readings,
    /// there are none in it.
    pub report: Report<T>,
    /// [`Simulation::fingerprint`](crate::Simulation::fingerprint) after the
    /// step.
    pub fingerprint: u64,
    /// The same for what the sensors read, if they did and the log was to keep
    /// none of it.
    pub heard: Option<u64>,
    /// How each robot truly was after the step, in the order of the names. A
    /// log has it for some of the steps only, as [`Keep::truth_every`] says,
    /// and for the last one. Only if it was cut off just as it was being closed
    /// can the last one lack it.
    pub truth: Option<Vec<BodyState<T>>>,
    /// The numbers that the program gave after this step and before the next
    /// one, with their names.
    pub notes: Vec<(String, T)>,
}

impl<R: Read + Seek, T: Float> Replay<R, T> {
    /// Opens a log and stands before its first step.
    ///
    /// If it was cut off, because the program that wrote it ended before its
    /// time, it has the run up to the last whole second that is there.
    /// [`was_cut_off`](Self::was_cut_off) then says so.
    ///
    /// Refused are what is no log, a log in another format or with numbers of
    /// another type, one that was changed since, and one that was cut off
    /// before the world was written.
    pub fn open(from: R) -> Result<Self> {
        let mut from = Source::new(from)?;
        let Some(opening) = read_opening(&mut from)? else {
            // Or the header says that it is longer than it is.
            return Err(match is_closed(&mut from)? {
                true => damaged("its header"),
                false => Error::EndsTooSoon,
            });
        };
        if opening.format != FORMAT {
            return Err(Error::OtherLogFormat {
                format: opening.format,
                reads: FORMAT,
                written_by: version(&opening.header),
            });
        }
        if !opening.is_whole {
            return Err(damaged("its header"));
        }
        let header = read_header(&opening.header)?;
        let (blocks, was_cut_off) = find_blocks(&mut from)?;
        let Some(world) = blocks.first() else {
            return Err(Error::EndsTooSoon);
        };
        let mut world = read_block(&mut from, world).map_err(|error| match error {
            Error::Damaged { .. } => damaged("its world"),
            other => other,
        })?;
        let Some(Record::Start(start)) = world.pop_front() else {
            return Err(damaged("its world"));
        };
        let (world, frames) = place(start)?;

        let mut new = Self {
            from,
            header,
            blocks,
            next: 0,
            loaded: VecDeque::new(),
            world,
            frames,
            first_notes: Vec::new(),
            ends: Time::ZERO,
            last: None,
            was_cut_off,
            verdict: None,
        };
        // The last block says how it ended.
        new.load(new.blocks.len() - 1)?;
        new.ends = new.blocks[new.blocks.len() - 1].began;
        for record in new.loaded.drain(..) {
            match record {
                Record::Stands(truth) => new.last = Some(truth.into_owned()),
                Record::Step(step) => {
                    new.ends = step.time;
                    new.last = step.truth.map(Cow::into_owned);
                }
                Record::End(verdict) => new.verdict = verdict.map(Cow::into_owned),
                _ => {}
            }
        }
        new.load(1)?;
        // How the robots stand is in the frames already.
        new.loaded.pop_front();
        new.first_notes = new.take_notes();
        Ok(new)
    }

    /// The next step, or none at the end.
    ///
    /// If the block that it is in was changed since it was written, this says
    /// so however often it is called. To go on behind it, [`seek`](Self::seek)
    /// a later time.
    pub fn step(&mut self) -> Result<Option<Entry<T>>> {
        loop {
            match self.loaded.pop_front() {
                Some(Record::Step(step)) => return self.entry(step).map(Some),
                Some(other) => self.pass(&other)?,
                None if self.next == self.blocks.len() => return Ok(None),
                None => self.load(self.next)?,
            }
        }
    }

    /// Makes the first step that ends at this time or later the next one. The
    /// [`frames`](Self::frames) then stand as if all steps before it had been
    /// read. It reads one block, however long the log is.
    pub fn seek(&mut self, time: Time) -> Result<()> {
        // The last block that begins before it has that step, if there is one.
        // The first block is the world's.
        let before = self.blocks[1..].partition_point(|block| block.began < time);
        self.load(before.max(1))?;
        while let Some(record) = self.loaded.pop_front() {
            if matches!(&record, Record::Step(step) if step.time >= time) {
                self.loaded.push_front(record);
                break;
            }
            self.pass(&record)?;
        }
        Ok(())
    }

    fn load(&mut self, block: usize) -> Result<()> {
        self.loaded.clear();
        self.next = block;
        if let Some(block) = self.blocks.get(block) {
            self.loaded = read_block(&mut self.from, block)?;
            // Not before, or the next step would be one behind a damaged block.
            self.next += 1;
        }
        Ok(())
    }

    /// Goes by a record that nobody asked for.
    fn pass(&mut self, record: &Record<'_, T>) -> Result<()> {
        match record {
            Record::Stands(truth)
            | Record::Step(Step {
                truth: Some(truth), ..
            }) => self.stand(truth),
            _ => Ok(()),
        }
    }

    /// Puts the robots where they were.
    fn stand(&mut self, truth: &[BodyState<T>]) -> Result<()> {
        for (name, robot) in self.header.robots.iter().zip(truth) {
            self.frames.set(FrameId::named(name), robot.pose)?;
        }
        Ok(())
    }

    fn entry(&mut self, step: Step<'static, T>) -> Result<Entry<T>> {
        // What comes behind the last step has it, if that step has not.
        let truth = step.truth.map(Cow::into_owned);
        let truth = truth.or_else(|| {
            let last = self.last.as_ref().filter(|_| step.time == self.ends);
            last.cloned()
        });
        if let Some(truth) = &truth {
            self.stand(truth)?;
        }
        Ok(Entry {
            report: Report {
                time: step.time,
                orders: step.orders.into_owned(),
                faults_on: step.faults_on,
                collisions: step.collisions.into_owned(),
                readings: step.readings.into_owned(),
            },
            fingerprint: step.fingerprint,
            heard: step.heard,
            truth,
            notes: self.take_notes(),
        })
    }

    /// The notes that come next.
    fn take_notes(&mut self) -> Vec<(String, T)> {
        let is_note = |record: &Record<'_, T>| matches!(record, Record::Note(..));
        let others = self.loaded.iter().position(|record| !is_note(record));
        let notes = self.loaded.drain(..others.unwrap_or(self.loaded.len()));
        let notes = notes.filter_map(|record| match record {
            Record::Note(name, value) => Some((name.into_owned(), value)),
            _ => None,
        });
        notes.collect()
    }
}

impl<R, T: Float> Replay<R, T> {
    /// Who wrote the log, what it keeps, the names, and what was played.
    pub fn header(&self) -> &Header<T> {
        &self.header
    }

    /// The world that the robots drove in.
    pub fn world(&self) -> &World {
        &self.world
    }

    /// Where the frame of each robot and of each sensor was, by its name, when
    /// the log last had it before the next step.
    pub fn frames(&self) -> &FrameTree<T> {
        &self.frames
    }

    /// The numbers that the program gave before the first step.
    pub fn first_notes(&self) -> &[(String, T)] {
        &self.first_notes
    }

    /// The time at the end of the last step that the log has.
    pub fn ends(&self) -> Time {
        self.ends
    }

    /// Whether the end of the log is missing. What it has up to there is as it
    /// was written, but nobody knows how the run went on.
    pub fn was_cut_off(&self) -> bool {
        self.was_cut_off
    }

    /// How the run went. None if it was stopped before its end, if the log was
    /// cut off before this was written, and for a simulation that had nothing
    /// to pass.
    pub fn verdict(&self) -> Option<&Verdict<T>> {
        self.verdict.as_ref()
    }
}
