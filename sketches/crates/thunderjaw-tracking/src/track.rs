use thunderjaw_core::{Float, Time, TrackedObject};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum TrackStatus {
    /// It may still be a false alarm.
    Tentative,
    Confirmed,
    /// Not seen for too long. It is gone with the next step.
    Lost,
}

/// One thing that is being followed.
#[derive(Clone, Debug)]
pub struct Track<B, T: Float = f64> {
    pub status: TrackStatus,
    /// Its number, place and velocity, which is what other crates ask for.
    pub object: TrackedObject<T>,
    /// All that is believed about it, as its filter keeps it.
    pub belief: B,
    pub started: Time,
    pub seen: Time, // last
    /// How much likelier a target is than a row of false alarms, as a natural logarithm. It
    /// starts at zero, a detection that fits adds to it, and a look that finds nothing takes away.
    pub evidence: T,
}

/// What a tracker remembers from one step to the next.
#[derive(Clone, Debug)]
pub struct Tracks<B, T: Float = f64> {
    pub(crate) list: Vec<Track<B, T>>,
    pub(crate) next: u32,
    pub(crate) time: Option<Time>,
}

impl<B, T: Float> Default for Tracks<B, T> {
    fn default() -> Self { Self { list: vec![], next: 1, time: None } }
}

impl<B, T: Float> Tracks<B, T> {
    pub fn new() -> Self { Self::default() }

    /// Every track, the oldest first.
    pub fn iter(&self) -> impl Iterator<Item = &Track<B, T>> { self.list.iter() }

    /// What is out there: the confirmed tracks.
    pub fn objects(&self) -> impl Iterator<Item = &TrackedObject<T>> {
        self.list.iter().filter(|track| track.status == TrackStatus::Confirmed).map(|track| &track.object)
    }

    /// When the last detections came.
    pub fn time(&self) -> Option<Time> { self.time }
}
