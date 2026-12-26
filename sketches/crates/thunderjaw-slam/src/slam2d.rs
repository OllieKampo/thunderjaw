use crate::loop_closure::{flat, gather, seen};
use crate::travel::Travel;
use crate::pace::Pace;
use crate::{Edge, FlatScan, LoopClosure, Picture, PoseGraph, Result, Rig, Search, Solve, error::check};
use std::sync::Arc;
use thunderjaw_cloud::{CloudIndex, Icp, Registration};
use thunderjaw_core::{Bounds, Float, Matrix, Measurement, Point2, Stamped, Time, Transform2, Twist2, Twist3};
use thunderjaw_mapping::{MapSettings, OccupancyGrid};

/// Makes a map of a place that nobody knows, and says where on it the robot is. It holds settings
/// only: what a robot has seen so far is a `Survey`.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Slam2d<T: Float = f64> {
    pub rig: Rig<T>,
    /// Lays each scan onto the walls of the scans that were kept last.
    pub icp: Icp<T>,
    pub window: usize, // how many those are
    /// The share of a scan's points that have to lie on walls, or else ICP was led astray.
    pub least: T,
    /// Looks where a scan may lie before ICP does: for each scan of a robot without wheels to go
    /// by, and for others when ICP was led astray. The window has 0.2 m to each side, and 1 m more
    /// for each second since the last scan that fitted.
    pub search: Search<T>,
    /// A scan is kept once the robot has moved or turned this far since the last one.
    pub every: T,      // m
    pub every_turn: T, // rad
    /// How far points are off the walls, in m, to weigh the edges by.
    pub noise: T,
    pub closing: Option<LoopClosure<T>>,
    pub solve: Solve<T>,
    pub map: MapSettings<T>,
    /// Once closed loops have moved the graph, the map is drawn anew behind the shown one, this
    /// many old scans with each new one.
    pub redraw: usize,
}

impl<T: Float> Default for Slam2d<T> {
    fn default() -> Self {
        let l = T::lit;
        Self {
            rig: Rig::default(), icp: Icp { reach: l(0.5), ..Icp::default() }, window: 20, least: l(0.5),
            search: Search { reach: l(5.0), turn: l(0.8), least: l(0.3), ..Search::default() }, every: l(0.3), every_turn: l(0.3), noise: l(0.05),
            closing: Some(LoopClosure::default()), solve: Solve::default(), map: MapSettings::default(), redraw: 50,
        }
    }
}

/// What a robot has seen, and where it was.
#[derive(Clone, Debug)]
pub struct Survey<T: Float = f64> {
    begin: Transform2<T>, // where the first scan was taken
    travel: Travel<T>,
    graph: PoseGraph<T>,
    scans: Vec<FlatScan<T>>,
    driven: Vec<T>, // m, up to each kept scan
    shown: Drawn<T>,
    next: Option<Drawn<T>>, // until it has every scan that is shown
    walls: Option<CloudIndex<T>>, // of the last kept scans, in the graph's frame
    picture: Option<Picture<T>>,  // of the same, once a search has needed it
    matched: Option<(Time, Transform2<T>)>, // where the last scan was taken
    pace: Pace<T>,
    since: Matrix<T, 3, 3>, // how unsure the wheels are of the way since the last kept scan
}

/// A map, and where each scan was when it was drawn.
#[derive(Clone, Debug)]
struct Drawn<T: Float> { grid: Arc<OccupancyGrid<T>>, poses: Vec<Transform2<T>> }

impl<T: Float> Drawn<T> {
    fn new(settings: &MapSettings<T>) -> Result<Self> { Ok(Self { grid: Arc::new(OccupancyGrid::new(*settings)?), poses: vec![] }) }

    fn add(&mut self, pose: Transform2<T>, scan: &FlatScan<T>) -> Result<Vec<Bounds<2, T>>> {
        let place = |point: Point2<T>| pose.to_parent(point);
        let hits: Vec<_> = scan.walls.points.iter().map(|point| place(point.xy())).collect();
        let open: Vec<_> = scan.open.iter().map(|point| place(*point)).collect();
        let changed = Arc::make_mut(&mut self.grid).add(place(scan.walls.seen_from.xy()), &hits, &open)?;
        self.poses.push(pose);
        Ok(changed)
    }

    /// How far the graph has moved from under the map, at the edge of what a scan sees.
    fn off(&self, graph: &PoseGraph<T>) -> T {
        let off = self.poses.iter().zip(&graph.poses).map(|(drawn, pose)| { let off = pose.minus(drawn); off.linear.norm() + off.angular.abs() * T::lit(5.0) });
        off.fold(T::zero(), |a, b| a.max(b))
    }
}

/// What came of a reading.
#[derive(Clone, Debug, PartialEq)]
pub struct News<T: Float = f64> {
    /// The share of the scan's points that lie on walls that were seen before.
    pub overlap: Option<T>,
    /// The scan fits nowhere, and there are no wheels to go by.
    pub lost: bool,
    /// The scan was kept, as this pose of the graph.
    pub kept: Option<usize>,
    /// And there the robot had been before, at this older pose.
    pub closed: Option<usize>,
    /// Where the map has changed.
    pub changed: Vec<Bounds<2, T>>,
}

impl<T: Float> Default for News<T> {
    fn default() -> Self { Self { overlap: None, lost: false, kept: None, closed: None, changed: vec![] } }
}

impl<T: Float> Slam2d<T> {
    /// The map's origin is where the robot is at the first scan.
    pub fn start(&self) -> Result<Survey<T>> { self.start_at(Transform2::identity()) }

    /// The same for a robot that was put down at a known place, such as one of several whose maps
    /// are to lie on one another.
    pub fn start_at(&self, begin: Transform2<T>) -> Result<Survey<T>> {
        check(self.window > 0, "scans are laid onto at least one other")?;
        check(self.every > T::zero() && self.every_turn > T::zero(), "scans are kept some way apart")?;
        check(self.noise > T::zero(), "points are never quite on the walls")?;
        Ok(Survey {
            travel: Travel::default(), graph: PoseGraph::default(), scans: vec![], driven: vec![], shown: Drawn::new(&self.map)?, next: None,
            walls: None, picture: None, matched: None, pace: Pace::new(), since: Matrix::zeros(), begin,
        })
    }

    /// Takes in odometry, IMU readings, scans and clouds, and passes over all others.
    pub fn hear<M: Measurement<T> + Clone>(&self, survey: &mut Survey<T>, reading: &Stamped<M>) -> Result<News<T>> {
        let pace = survey.pace.velocity;
        let velocity = Twist3::planar(pace.linear.x, pace.linear.y, pace.angular);
        let Some(scan) = self.rig.hear(&mut survey.travel, reading, &velocity)? else { return Ok(News::default()) };
        let time = reading.time;
        let Some((before, last)) = survey.matched else {
            survey.matched = Some((time, survey.begin));
            return self.keep(survey, survey.begin, scan, None);
        };
        if time <= before { return Ok(News::default()) }
        let moved = survey.travel.moved(before, time);
        let secs = (time - before).as_secs::<T>();
        let (by, mut pace) = survey.pace.go_on(moved.as_ref(), survey.travel.turned(before, time), secs);
        let guess = last * by;
        let fit = self.lay(survey, &scan, &guess, secs, moved.is_some())?;
        let told = fit.as_ref().map(|fit| (fit.fixed_to_moving.to_planar().minus(&guess), flat(&fit.grip) / (self.noise * self.noise)));
        let told = told.filter(|(off, held)| moved.is_some() || pace.allows(off, held));
        if told.is_none() && moved.is_none() {
            if survey.scans.len() == 1 {
                // The first scan of all may be a poor one, from a lidar that was just starting.
                *survey = Survey { travel: std::mem::take(&mut survey.travel), matched: Some((time, survey.begin)), ..self.start_at(survey.begin)? };
                return self.keep(survey, survey.begin, scan, None);
            }
            // Nothing says where the robot went, so it waits here until a scan fits again.
            survey.pace = Pace::new();
            return Ok(News { lost: true, changed: self.redraw(survey)?, ..News::default() });
        }
        let (off, held) = told.unwrap_or((Twist2::zero(), Matrix::zeros()));
        let pose = guess.plus(&pace.settle(&off, &held));
        // Nothing can fail from here on but the solver, which leaves the graph as it was.
        survey.pace = pace;
        survey.matched = Some((time, pose));
        let back = by.inverse().adjoint();
        let covariance = moved.map_or_else(|| Matrix::identity() * (secs * secs * T::lit(0.25)), |moved| moved.covariance);
        survey.since = back * survey.since * back.transpose() + covariance;
        let overlap = fit.as_ref().map(|fit| fit.overlap);
        let node = survey.graph.poses[survey.graph.poses.len() - 1];
        let away = node.inverse() * pose;
        if away.translation.norm() < self.every && away.angle.abs() < self.every_turn {
            return Ok(News { overlap, changed: self.redraw(survey)?, ..News::default() })
        }
        let wheels = (survey.since + Matrix::identity() * T::lit(1e-8)).cholesky().map_or(Matrix::zeros(), |root| root.inverse());
        Ok(News { overlap, ..self.keep(survey, pose, scan, Some((away, held + wheels)))? })
    }

    /// Lays a scan onto the walls of the last kept ones. `secs` have gone by since the last one.
    fn lay(&self, survey: &mut Survey<T>, scan: &FlatScan<T>, guess: &Transform2<T>, secs: T, wheels: bool) -> Result<Option<Registration<T>>> {
        let Some(walls) = &survey.walls else { return Ok(None) };
        let icp = |guess: &Transform2<T>| self.icp.align(&scan.walls, walls, guess.to_spatial(T::zero())).ok().filter(|fit| fit.overlap >= self.least);
        if wheels && let Some(fit) = icp(guess) { return Ok(Some(fit)) }
        let picture = match survey.picture.take() { Some(picture) => picture, None => Picture::new(&seen(walls.cloud()), T::lit(0.05), T::lit(0.05))? };
        let search = Search { reach: self.search.reach.min(T::lit(0.2) + secs), ..self.search };
        let found = search.find(&seen(&scan.walls), &picture, guess)?;
        let fit = found.and_then(|found| icp(&found.pose));
        survey.picture = Some(picture);
        Ok(fit)
    }

    fn keep(&self, survey: &mut Survey<T>, pose: Transform2<T>, scan: FlatScan<T>, step: Option<(Transform2<T>, Matrix<T, 3, 3>)>) -> Result<News<T>> {
        let new = survey.graph.poses.len();
        let shown = survey.shown.poses.last().map_or(pose, |shown| *shown * survey.graph.poses[new - 1].inverse() * pose);
        let changed = survey.shown.add(shown, &scan)?;
        survey.graph.poses.push(pose);
        let far = step.as_ref().map_or(T::zero(), |step| step.0.translation.norm());
        survey.driven.push(survey.driven.last().map_or(T::zero(), |driven| *driven + far));
        if let Some((measured, information)) = step { survey.graph.edges.push(Edge { from: new - 1, to: new, measured, information, doubted: false }) }
        survey.scans.push(scan);
        survey.since = Matrix::zeros();
        let mut news = News { kept: Some(new), changed, ..News::default() };
        if let Some(closing) = &self.closing
            && let Some(edge) = closing.find(&survey.graph, &survey.scans, &survey.driven, self.noise)?
        {
            news.closed = Some(edge.from);
            survey.graph.edges.push(edge);
            self.solve.run(&mut survey.graph)?;
            if let Some((_, matched)) = &mut survey.matched { *matched = survey.graph.poses[new] * (pose.inverse() * *matched) }
        }
        news.changed.extend(self.redraw(survey)?);
        let first = (new + 1).saturating_sub(self.window);
        survey.picture = None;
        survey.walls = Some(CloudIndex::new(gather((first..=new).map(|at| (survey.graph.poses[at], &survey.scans[at]))))?);
        Ok(news)
    }

    /// Goes on with the map behind the shown one, if there is one or if there should be.
    fn redraw(&self, survey: &mut Survey<T>) -> Result<Vec<Bounds<2, T>>> {
        if survey.next.is_none() && survey.shown.off(&survey.graph) > self.map.cell * T::lit(0.5) { survey.next = Some(Drawn::new(&self.map)?) }
        let Some(next) = &mut survey.next else { return Ok(vec![]) };
        let begin = next.poses.len();
        for at in (begin..survey.scans.len()).take(self.redraw.max(1)) { next.add(survey.graph.poses[at], &survey.scans[at])?; }
        if next.poses.len() < survey.scans.len() { return Ok(vec![]) }
        let before = std::mem::replace(&mut survey.shown, survey.next.take().unwrap());
        Ok(vec![before.grid.grid().bounds(), survey.shown.grid.grid().bounds()])
    }
}

impl<T: Float> Survey<T> {
    /// Where the robot is now on the map, as far as its last reading tells.
    pub fn pose(&self) -> Transform2<T> {
        let (Some((time, pose)), Some(shown)) = (self.matched, self.shown.poses.last()) else { return self.begin };
        let pose = *shown * self.graph.poses[self.shown.poses.len() - 1].inverse() * pose;
        self.travel.time().and_then(|now| self.travel.moved(time, now.max(time))).map_or(pose, |moved| pose * moved.by)
    }

    /// Whoever keeps a copy of the `Arc` keeps the map as it was then.
    pub fn map(&self) -> &Arc<OccupancyGrid<T>> { &self.shown.grid }
    /// Where the scans that were kept are thought to be. The map follows it a little later.
    pub fn graph(&self) -> &PoseGraph<T> { &self.graph }
    /// One for each pose of the graph, seen from there.
    pub fn scans(&self) -> &[FlatScan<T>] { &self.scans }
}
