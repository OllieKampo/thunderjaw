use crate::{Assignment, Costs, Error, Hungarian, Result, TargetModel, Track, TrackStatus, Tracks, gate};
use thunderjaw_core::{
    Detection, Duration, Float, Gaussian, Matrix, Point3, Time, TrackId, TrackedObject, Vector, Vector3,
    square_root,
};
use thunderjaw_filters::{Angles, Ekf, Filter, Innovation, Position};

/// Follows many targets at once. It holds settings and nothing else, and what it remembers is a
/// `Tracks` beside it.
///
/// ```
/// use thunderjaw_core::{Detection, Matrix, Point3, Time};
/// use thunderjaw_filters::ConstantVelocity;
/// use thunderjaw_tracking::{Tracker, Tracks};
/// # fn main() -> thunderjaw_tracking::Result<()> {
/// # let scans = (0..20).map(|i| {
/// #     let at = |x, y| Detection { position: Point3::new(x, y, 0.0), covariance: Matrix::identity() * 0.01 };
/// #     let x = 0.1 * i as f64;
/// #     (Time::from_nanos(i * 100_000_000), vec![at(x, 0.0), at(5.0 - x, 3.0)])
/// # });
/// let tracker = Tracker::new(ConstantVelocity::<2> { wander: 0.5 });
/// let mut tracks = Tracks::new();
/// for (time, detections) in scans {
///     tracker.step(&mut tracks, time, &detections)?;
/// }
/// for object in tracks.objects() {
///     println!("{:?} at {} going {}", object.id, object.position, object.velocity);
/// }
/// # assert_eq!(tracks.objects().count(), 2);
/// # Ok(())
/// # }
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tracker<P, F = Ekf, A = Hungarian, T: Float = f64> {
    pub model: P,
    pub filter: F,
    pub solver: A,
    /// The share of a target's own detections that are let through to its track.
    pub gate: T,
    /// The chance that the detector sees a target that is there. Between 0 and 1.
    pub detects: T,
    /// How many false alarms there are per square metre, or per cubic metre in space. Above 0.
    pub clutter: T,
    /// About how fast a target may be going when it is first seen, m/s.
    pub speed: T,
    /// A track is confirmed once what was seen of it is this many times likelier to come from a
    /// target than from false alarms. Above 1.
    pub confirm: T,
    /// And a track that is not yet confirmed is given up once it is only this many times as
    /// likely. Below 1.
    pub drop: T,
    /// A track that has not been seen for this long is lost.
    pub forget: Duration,
}

impl<P, T: Float> Tracker<P, Ekf, Hungarian, T> {
    pub fn new(model: P) -> Self {
        Self {
            model,
            filter: Ekf,
            solver: Hungarian,
            gate: T::lit(0.999),
            detects: T::lit(0.9),
            clutter: T::lit(1e-3),
            speed: T::lit(3.0),
            confirm: T::lit(1e5),
            drop: T::lit(5e-3),
            forget: Duration::from_millis(1000),
        }
    }
}

/// The detection a track gets, and how much likelier it is to come from the target than from a
/// false alarm, as a logarithm.
type Pair<T> = Option<(usize, T)>;

impl<P, F, A: Assignment<T>, T: Float> Tracker<P, F, A, T> {
    pub fn with_filter<G>(self, filter: G) -> Tracker<P, G, A, T> {
        let Self { model, solver, gate, detects, clutter, speed, confirm, drop, forget, .. } = self;
        Tracker { model, filter, solver, gate, detects, clutter, speed, confirm, drop, forget }
    }

    pub fn with_solver<S>(self, solver: S) -> Tracker<P, F, S, T> {
        let Self { model, filter, gate, detects, clutter, speed, confirm, drop, forget, .. } = self;
        Tracker { model, filter, solver, gate, detects, clutter, speed, confirm, drop, forget }
    }

    /// Takes in what a detector saw at one time, in the frame the tracks live in. That frame must
    /// not move, and `Detection::to_parent` brings the detections there. Each of them ends up in
    /// a track, old or new, and the answer says in which.
    pub fn step<const N: usize, const D: usize>(
        &self,
        tracks: &mut Tracks<F::Belief, T>,
        time: Time,
        detections: &[Detection<T>],
    ) -> Result<Vec<TrackId>>
    where
        P: TargetModel<N, D, T>,
        F: Filter<N, T>,
    {
        self.check()?;
        let dt = tracks.time.map_or(Duration::ZERO, |last| time - last);
        if dt < Duration::ZERO {
            return Err(Error::Backwards);
        }
        let places: Vec<Gaussian<D, T>> = detections.iter().map(flat).collect();
        if let Some(bad) = places.iter().position(|place| !sound(place)) {
            return Err(Error::Detection(bad));
        }

        // 1. Move every track on to now, and work out where it should be seen. All on a copy, so
        // that an error leaves the tracks as they were.
        let mut list: Vec<_> = tracks.iter().filter(|track| track.status != TrackStatus::Lost).cloned().collect();
        let sharp = Position::<D, T> { covariance: Matrix::zeros() };
        let mut expected = Vec::with_capacity(list.len());
        for track in &mut list {
            self.filter.predict(&mut track.belief, &self.model, &(), dt)?;
            expected.push(self.filter.expect(&track.belief, &sharp)?);
        }

        // 2. Pair them up. The confirmed tracks choose first and the others from what is left, so
        // that a false alarm never takes a detection from something known to be there.
        let mut pairs = vec![None; list.len()];
        for status in [TrackStatus::Confirmed, TrackStatus::Tentative] {
            let rows: Vec<usize> = (0..list.len()).filter(|i| list[*i].status == status).collect();
            self.pair(&rows, &expected, &places, &mut pairs)?;
        }

        // 3. Take the detections in, and see which tracks to keep.
        let mut ids = vec![None; places.len()];
        for (track, pair) in list.iter_mut().zip(pairs) {
            match pair {
                Some((detection, worth)) => {
                    let Gaussian { mean, covariance } = places[detection];
                    self.filter.update(&mut track.belief, &Position { covariance }, &mean)?;
                    track.seen = time;
                    track.evidence += worth;
                    ids[detection] = Some(track.object.id);
                }
                None => track.evidence += (T::one() - self.detects).ln(),
            }
            track.object = object(track.object.id, &self.filter.summary(&track.belief), D);
            if track.status == TrackStatus::Tentative && track.evidence > self.confirm.ln() {
                track.status = TrackStatus::Confirmed;
            }
            if time - track.seen > self.forget {
                track.status = TrackStatus::Lost;
            }
        }
        list.retain(|track| track.status != TrackStatus::Tentative || track.evidence > self.drop.ln());

        // 4. Whatever is left over may be something new.
        let mut next = tracks.next;
        let mut all = Vec::with_capacity(places.len());
        for (place, id) in places.iter().zip(ids) {
            all.push(id.unwrap_or(TrackId(next)));
            if id.is_none() {
                let first = self.model.first(place, self.speed);
                list.push(Track {
                    status: TrackStatus::Tentative,
                    object: object(TrackId(next), &first, D),
                    belief: self.filter.start(&first, self.model.angles())?,
                    started: time,
                    seen: time,
                    evidence: T::zero(),
                });
                next += 1;
            }
        }
        *tracks = Tracks { list, next, time: Some(time) };
        Ok(all)
    }

    /// Gives detections that nobody has yet to these tracks. A pair is worth what it adds to the
    /// evidence. By distance alone, a track that hardly knows where it is would find everything
    /// near.
    fn pair<const D: usize>(
        &self,
        rows: &[usize],
        expected: &[Gaussian<D, T>],
        places: &[Gaussian<D, T>],
        pairs: &mut [Pair<T>],
    ) -> Result<()> {
        let mut free = vec![true; places.len()];
        pairs.iter().flatten().for_each(|(taken, _)| free[*taken] = false);
        let limit = gate(self.gate, D);
        let alarm = (self.detects / self.clutter).ln();
        let mut failed = None;
        let mut costs = Costs::new(rows.len(), places.len(), |row, column| {
            let (seen, mut hoped) = (&places[column], expected[rows[row]]);
            hoped.covariance += seen.covariance;
            // Nothing is nearer than it is along one axis alone, which is quick to see.
            let off = seen.mean - hoped.mean;
            if !free[column] || (0..D).any(|i| off[i] * off[i] > limit * hoped.covariance[(i, i)]) {
                return T::INFINITY;
            }
            match Innovation::new(&hoped, &seen.mean, Angles::NONE) {
                Ok(told) if told.distance_squared <= limit => -(told.log_likelihood + alarm),
                Ok(_) => T::INFINITY,
                Err(error) => {
                    failed = Some(error);
                    T::INFINITY
                }
            }
        });
        if let Some(error) = failed {
            return Err(error.into());
        }
        // Going without costs what a miss costs, so a pair must be better than that.
        costs.skip = Some(-(T::one() - self.detects).ln());
        for (row, column) in self.solver.solve(&costs).into_iter().enumerate() {
            pairs[rows[row]] = column.and_then(|column| Some((column, -costs.get(row, column)?)));
        }
        Ok(())
    }

    fn check(&self) -> Result<()> {
        let share = |x: T| x > T::zero() && x < T::one();
        let positive = |x: T| x > T::zero() && x.is_finite();
        let wrong = [
            (share(self.gate), "gate must be between 0 and 1"),
            (share(self.detects), "detects must be between 0 and 1"),
            (positive(self.clutter), "clutter must be above 0"),
            (positive(self.speed), "speed must be above 0"),
            (positive(self.confirm - T::one()), "confirm must be above 1"),
            (share(self.drop), "drop must be between 0 and 1"),
        ];
        wrong.iter().find(|(fine, _)| !fine).map_or(Ok(()), |(_, what)| Err(Error::Setting(what)))
    }
}

fn flat<const D: usize, T: Float>(seen: &Detection<T>) -> Gaussian<D, T> {
    const { assert!(D <= 3) }
    Gaussian {
        mean: Vector::from_fn(|i, _| seen.position[i]),
        covariance: Matrix::from_fn(|r, c| seen.covariance[(r, c)]),
    }
}

fn sound<const D: usize, T: Float>(place: &Gaussian<D, T>) -> bool {
    let mut root = Matrix::<T, D, D>::zeros();
    place.mean.iter().all(|x| x.is_finite())
        && square_root(place.covariance.as_slice(), root.as_mut_slice(), D).is_ok()
}

/// The first 2 × `size` numbers of a state are the position and the velocity, whatever follows.
fn object<const N: usize, T: Float>(id: TrackId, belief: &Gaussian<N, T>, size: usize) -> TrackedObject<T> {
    let from = |i: usize| (i % 3 < size).then_some(i / 3 * size + i % 3);
    let mean = |i: usize| from(i).map_or(T::zero(), |i| belief.mean[i]);
    TrackedObject {
        id,
        position: Point3::new(mean(0), mean(1), mean(2)),
        velocity: Vector3::new(mean(3), mean(4), mean(5)),
        covariance: Matrix::from_fn(|r, c| match (from(r), from(c)) {
            (Some(r), Some(c)) => belief.covariance[(r, c)],
            _ => T::zero(),
        }),
    }
}
