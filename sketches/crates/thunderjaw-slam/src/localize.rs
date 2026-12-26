use crate::error::check;
use crate::loop_closure::seen;
use crate::travel::Travel;
use crate::{FlatScan, Place, Result, Rig, Search};
use thunderjaw_core::{Float, Gaussian, Matrix, Measurement, Point2, Rng, Stamped, Time, Transform2, Twist2, Twist3, Vector};
use thunderjaw_filters::{Angles, ParticleFilter, Particles};

/// Finds a robot on a map that it already has. Monte Carlo localisation: a crowd of guesses that
/// moves as the wheels say, in which those that fit the scans are copied and the others die out.
/// Dellaert and others (1999).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Localizer<T: Float = f64> {
    pub rig: Rig<T>,
    /// How many guesses, once the robot is found, and when to copy the good ones.
    pub filter: ParticleFilter<T>,
    /// How many beams of a scan are looked at, evenly spread.
    pub beams: usize,
    pub blur: T,  // m, how far a beam's end may be off a wall of the map
    pub stray: T, // the share of beams that end on something the map does not have
    /// How much one beam counts. Less than 1, since beams that end side by side are wrong together.
    pub trust: T,
    /// A scan is looked at once the robot has moved or turned this far since the last one.
    pub every: T,      // m
    pub every_turn: T, // rad
    /// What the wheels do not know of: m for each m, and rad for each rad.
    pub slip: T,
    /// Looks at the whole map for a robot that has lost its way, which it has when fewer than this
    /// share of its beams fit.
    pub search: Search<T>,
    pub least: T,
    /// How many places it begins with then, at most.
    pub places: usize,
}

impl<T: Float> Default for Localizer<T> {
    fn default() -> Self {
        let l = T::lit;
        Self {
            rig: Rig::default(), filter: ParticleFilter { count: 500, ..ParticleFilter::default() },
            beams: 60, blur: l(0.1), stray: l(0.1), trust: l(0.3), every: l(0.1), every_turn: l(0.1), slip: l(0.05),
            search: Search { least: l(0.3), spacing: l(0.1), ..Search::default() }, least: l(0.7), places: 20,
        }
    }
}

/// What is known when a robot is switched on.
#[derive(Clone, Debug, PartialEq)]
pub enum Start<T: Float = f64> {
    /// A pose, and how sure that is, in the pose's own frame.
    Near(Transform2<T>, Matrix<T, 3, 3>),
    /// Nothing: this many guesses are spread over all open places.
    Spread(usize),
    /// Nothing: the first scan is searched for on the whole map.
    Search,
}

/// A crowd of guesses at where the robot is.
#[derive(Clone, Debug)]
pub struct Tracked<T: Float = f64> {
    travel: Travel<T>,
    crowd: Option<Particles<Transform2<T>, T>>, // none until the first search
    looked: Option<Time>,
    rng: Rng,
    bad: u32, // how many looks in a row did not fit
}

impl<T: Float> Tracked<T> {
    /// All guesses and their weights, for drawing them. None until the robot was first looked for.
    pub fn crowd(&self) -> Option<&Particles<Transform2<T>, T>> { self.crowd.as_ref() }
}

/// Where the robot seems to be.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Located<T: Float = f64> {
    pub pose: Transform2<T>,
    pub covariance: Matrix<T, 3, 3>, // in the pose's own frame
    /// The share of all guesses that are within 1 m and 0.5 rad of here.
    pub sure: T,
}

impl<T: Float> Localizer<T> {
    pub fn start(&self, place: &Place<T>, start: &Start<T>) -> Result<Tracked<T>> {
        check(self.beams > 0 && self.filter.count > 0, "it takes beams and guesses")?;
        check(self.blur > T::zero(), "the blur is wider than zero")?;
        check(self.stray > T::zero() && self.stray < T::one(), "the share of stray beams lies between 0 and 1")?;
        let mut rng = Rng::new(self.filter.seed);
        let crowd = match start {
            Start::Near(pose, covariance) => {
                let near = Gaussian { mean: Vector::zeros(), covariance: *covariance };
                let some = (0..self.filter.count).map(|_| near.sample(&mut rng).map(|by| pose.plus(&Twist2::from_vector(&by))));
                Some(some.collect::<std::result::Result<Vec<_>, _>>()?)
            }
            Start::Spread(count) => {
                check(!place.open().is_empty(), "there is a place on the map where the robot can be")?;
                let any = |rng: &mut Rng| {
                    let cell = place.open()[(rng.uniform::<f64>() * place.open().len() as f64) as usize];
                    Transform2::new((rng.uniform::<T>() - T::lit(0.5)) * T::two_pi(), cell.x, cell.y)
                };
                Some((0..*count).map(|_| any(&mut rng)).collect())
            }
            Start::Search => None,
        };
        let crowd = crowd.map(|states| Particles::new(states, Angles::NONE, self.filter.seed)).transpose()?;
        Ok(Tracked { travel: Travel::default(), crowd, looked: None, rng, bad: 0 })
    }

    /// Takes in odometry, IMU readings, scans and clouds, and passes over all others. Gives back
    /// the share of beams that fit, when it has looked at a scan.
    pub fn hear<M: Measurement<T> + Clone>(&self, place: &Place<T>, tracked: &mut Tracked<T>, reading: &Stamped<M>) -> Result<Option<T>> {
        let Some(scan) = self.rig.hear(&mut tracked.travel, reading, &Twist3::zero())? else { return Ok(None) };
        let time = reading.time;
        let moved = tracked.looked.and_then(|before| tracked.travel.moved(before, time).map(|moved| (before, moved)));
        if let (Some(_), Some((before, moved))) = (&tracked.crowd, moved) {
            if time <= before || moved.by.translation.norm() < self.every && moved.by.angle.abs() < self.every_turn { return Ok(None) }
            self.walk(tracked, &moved.by, &moved.covariance)?;
        }
        tracked.looked = Some(time);
        let points = self.some(&scan);
        if points.is_empty() { return Ok(None) }
        if tracked.crowd.is_none() { self.find(place, tracked, &scan, &points)? }
        let Some(crowd) = &mut tracked.crowd else { return Ok(Some(T::zero())) };
        crowd.weigh(|pose| self.fit(place, pose, &points))?;
        let fits = located(crowd).map_or(T::zero(), |at| self.fits(place, &at.pose, scan.walls.seen_from.xy(), &points));
        if crowd.states.len() > self.filter.count && located(crowd).is_some_and(|at| at.sure > T::lit(0.9)) {
            // Found, so fewer will do.
            crowd.resample(self.filter.resampling);
            let every = crowd.states.len() as f64 / self.filter.count as f64;
            let fewer = (0..self.filter.count).map(|k| crowd.states[(k as f64 * every) as usize]).collect();
            *crowd = Particles::new(fewer, Angles::NONE, fresh(&mut tracked.rng))?;
        } else {
            self.filter.refresh(crowd);
        }
        tracked.bad = if fits < self.least { tracked.bad + 1 } else { 0 };
        if tracked.bad >= PATIENCE {
            tracked.bad = 0;
            self.find(place, tracked, &scan, &points)?;
        }
        Ok(Some(fits))
    }

    /// Where the robot is, as far as the last reading tells. Nothing before it has been found.
    pub fn located(&self, tracked: &Tracked<T>) -> Option<Located<T>> {
        let at = located(tracked.crowd.as_ref()?)?;
        let since = tracked.looked.and_then(|looked| tracked.travel.moved(looked, tracked.travel.time()?.max(looked)));
        Some(since.map_or(at, |since| {
            let back = since.by.inverse().adjoint();
            Located { pose: at.pose * since.by, covariance: back * at.covariance * back.transpose() + since.covariance, ..at }
        }))
    }

    /// Every guess goes the way of the wheels, each with a little error of its own.
    fn walk(&self, tracked: &mut Tracked<T>, by: &Transform2<T>, covariance: &Matrix<T, 3, 3>) -> Result<()> {
        let far = by.translation.norm();
        let more = [far * self.slip, far * self.slip, by.angle.abs() * self.slip + far * self.slip * T::lit(0.5)].map(|off| off * off + T::lit(1e-6));
        let noise = Gaussian { mean: Vector::zeros(), covariance: covariance + Matrix::from_diagonal(&more.into()) };
        let Some(crowd) = &mut tracked.crowd else { return Ok(()) };
        for pose in &mut crowd.states { *pose = (*pose * *by).plus(&Twist2::from_vector(&noise.sample(&mut tracked.rng)?)) }
        Ok(())
    }

    /// Evenly spread over all beams that hit something.
    fn some(&self, scan: &FlatScan<T>) -> Vec<Point2<T>> {
        let all = seen(&scan.walls);
        let count = self.beams.min(all.len());
        (0..count).map(|k| all[k * all.len() / count]).collect()
    }

    /// The logarithm of how likely a scan is from a pose.
    fn fit(&self, place: &Place<T>, pose: &Transform2<T>, points: &[Point2<T>]) -> T {
        let less = T::lit(-0.5) / (self.blur * self.blur);
        let one = |point: &Point2<T>| place.off(pose, *point).map_or(T::zero(), |off| (off * off * less).exp());
        self.trust * points.iter().fold(T::zero(), |sum, point| sum + (self.stray + (T::one() - self.stray) * one(point)).ln())
    }

    /// The share of beams that end at a wall of the map, and did not have to pass through another.
    fn fits(&self, place: &Place<T>, pose: &Transform2<T>, from: Point2<T>, points: &[Point2<T>]) -> T {
        let near = |point: &Point2<T>| place.off(pose, *point).is_some_and(|off| off < self.blur * T::lit(2.0));
        let fitting = points.iter().filter(|point| near(point) && !place.through(pose, from, **point)).count();
        T::lit(fitting as f64 / points.len() as f64)
    }

    /// Begins anew, with a handful of guesses at each place on the map that the scan fits.
    fn find(&self, place: &Place<T>, tracked: &mut Tracked<T>, scan: &FlatScan<T>, points: &[Point2<T>]) -> Result<()> {
        let grid = place.picture().grid().bounds();
        let (low, high) = (grid.low, grid.high);
        let search = Search { reach: (high - low).max() * T::lit(0.5), turn: T::pi(), ..self.search };
        let middle = Transform2::new(T::zero(), (low.x + high.x) * T::lit(0.5), (low.y + high.y) * T::lit(0.5));
        let found = search.places(&seen(&scan.walls), place.picture(), &middle, T::lit(0.7), self.places)?;
        let from = scan.walls.seen_from.xy();
        let real: Vec<_> = found.iter().filter(|found| self.fits(place, &found.pose, from, points) >= self.least).collect();
        if real.is_empty() { return Ok(()) }
        let near = Matrix::from_diagonal(&[self.blur * self.blur * T::lit(0.25), self.blur * self.blur * T::lit(0.25), T::lit(4e-4)].into());
        let near = Gaussian { mean: Vector::zeros(), covariance: near };
        let states = (0..self.filter.count).map(|k| Ok(real[k % real.len()].pose.plus(&Twist2::from_vector(&near.sample(&mut tracked.rng)?))));
        tracked.crowd = Some(Particles::new(states.collect::<Result<_>>()?, Angles::NONE, fresh(&mut tracked.rng))?);
        Ok(())
    }
}

const PATIENCE: u32 = 5;

fn fresh(rng: &mut Rng) -> u64 { (rng.uniform::<f64>() * (1u64 << 52) as f64) as u64 }

/// The middle of the heaviest cluster.
fn located<T: Float>(crowd: &Particles<Transform2<T>, T>) -> Option<Located<T>> {
    // Which square metre, and which eighth of a turn. In order, so that every machine sums alike.
    let bin = |pose: &Transform2<T>| [pose.translation.x, pose.translation.y, pose.angle * T::lit(1.2732395447351628)].map(|v| v.floor().to_f64() as i64);
    let mut bins = std::collections::BTreeMap::new();
    for (pose, weight) in crowd.states.iter().zip(&crowd.weights) { *bins.entry(bin(pose)).or_insert(T::zero()) += *weight }
    let heaviest = bins.into_iter().fold(None, |best: Option<([i64; 3], T)>, next| if best.is_none_or(|best| next.1 > best.1) { Some(next) } else { best })?.0;
    let inside = crowd.states.iter().zip(&crowd.weights).filter(|(pose, _)| bin(pose) == heaviest);
    let mut middle = *inside.fold(None, |best: Option<(&Transform2<T>, &T)>, next| if best.is_none_or(|best| next.1 > best.1) { Some(next) } else { best })?.0;
    let mut told = None;
    for _ in 0..3 {
        let near = || crowd.states.iter().zip(&crowd.weights).map(|(pose, weight)| (pose.minus(&middle), *weight)).filter(|(off, _)| off.linear.norm() < T::one() && off.angular.abs() < T::lit(0.5));
        let sure = near().fold(T::zero(), |sum, (_, weight)| sum + weight);
        if sure <= T::zero() { break }
        let mean = near().fold(Vector::<T, 3>::zeros(), |sum, (off, weight)| sum + off.to_vector() * (weight / sure));
        let covariance = near().fold(Matrix::zeros(), |sum, (off, weight)| { let off = off.to_vector() - mean; sum + off * off.transpose() * (weight / sure) });
        middle = middle.plus(&Twist2::from_vector(&mean));
        told = Some(Located { pose: middle, covariance, sure });
    }
    told
}
