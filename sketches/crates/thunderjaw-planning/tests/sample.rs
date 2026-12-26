//! The sampling planners, against the shortest way there is and against their own worlds.
use std::cell::Cell;
use thunderjaw_core::{Bounds, Float, Grid, Occupancy, Point, Point2, Rng, Vector};
use thunderjaw_planning::{Budget, CellMap, Inflated, Plan, Planner, Prm, Request, Rrt, RrtStar, Smooth, SpeedLimits, Why};

fn between(rng: &mut Rng, low: f64, high: f64) -> f64 { low + rng.uniform::<f64>() * (high - low) }

/// Boxes with exact sides, 10 m across, so that the shortest way can be worked out by hand.
struct Boxes<const D: usize, T: Float>(Vec<Bounds<D, T>>);

impl<const D: usize, T: Float> Occupancy<D, T> for Boxes<D, T> {
    fn is_free(&self, p: &Point<T, D>) -> bool { !self.0.iter().any(|b| (0..D).all(|i| p[i] > b.low[i] && p[i] < b.high[i])) }
    /// Free along a side, blocked inside: where the segment is within every pair of sides at once.
    fn is_segment_free(&self, a: &Point<T, D>, b: &Point<T, D>) -> bool {
        !self.0.iter().any(|area| {
            let (mut enter, mut leave) = (T::zero(), T::one());
            for i in 0..D {
                let along = b[i] - a[i];
                if along == T::zero() {
                    if a[i] <= area.low[i] || a[i] >= area.high[i] { return false }
                    continue;
                }
                let (s, t) = ((area.low[i] - a[i]) / along, (area.high[i] - a[i]) / along);
                enter = enter.max(s.min(t));
                leave = leave.min(s.max(t));
            }
            leave - enter > T::lit(1e-6)
        })
    }
}

fn boxes<const D: usize, T: Float>(rng: &mut Rng, count: usize) -> (Boxes<D, T>, Request<D, T>) {
    let areas = (0..count).map(|_| {
        let low = Point::<T, D>::from(Vector::from_fn(|_, _| T::lit(between(rng, 0.5, 8.0))));
        Bounds { low, high: low + Vector::from_fn(|_, _| T::lit(between(rng, 0.5, 2.0))) }
    });
    let world = Boxes(areas.collect());
    let mut free = || loop {
        let p = Point::<T, D>::from(Vector::from_fn(|_, _| T::lit(between(rng, 0.0, 10.0))));
        if world.is_free(&p) { return p }
    };
    let request = Request { start: free(), goal: free(), bounds: Bounds::new([T::zero(); D], [T::lit(10.0); D]), tolerance: T::zero() };
    (world, request)
}

/// The shortest way in 2D goes from corner to corner.
fn shortest(world: &Boxes<2, f64>, request: &Request<2>) -> Option<f64> {
    let corners = world.0.iter().flat_map(|b| [[b.low.x, b.low.y], [b.low.x, b.high.y], [b.high.x, b.low.y], [b.high.x, b.high.y]]);
    let mut nodes = vec![request.start, request.goal];
    nodes.extend(corners.map(Point2::from).filter(|p| world.is_free(p) && request.bounds.contains(p)));
    let mut best = vec![f64::INFINITY; nodes.len()];
    let mut done = vec![false; nodes.len()];
    best[0] = 0.0;
    loop {
        let at = (0..nodes.len()).filter(|i| !done[*i] && best[*i].is_finite()).min_by(|a, b| best[*a].total_cmp(&best[*b]))?;
        if at == 1 { return Some(best[1]) }
        done[at] = true;
        for to in 0..nodes.len() {
            if world.is_segment_free(&nodes[at], &nodes[to]) { best[to] = best[to].min(best[at] + (nodes[to] - nodes[at]).norm()) }
        }
    }
}

fn sound<const D: usize, T: Float>(plan: &Plan<D, T>, world: &dyn Occupancy<D, T>, request: &Request<D, T>) {
    assert_eq!(plan.points[0], request.start);
    assert!((plan.points.last().unwrap() - request.goal).norm() <= request.tolerance);
    assert!(plan.points.iter().all(|p| request.bounds.contains(p)));
    assert!(plan.points.windows(2).all(|two| world.is_segment_free(&two[0], &two[1])), "{:?}", plan.points);
    let long = plan.points.windows(2).fold(T::zero(), |sum, two| sum + (two[1] - two[0]).norm());
    assert!((long - plan.length).abs() < T::lit(1e-3) && (plan.cost - plan.length).abs() < T::lit(1e-3), "{} {} {long}", plan.cost, plan.length);
}

/// How much longer than the shortest way the paths are, on average, and how many were found.
fn over(name: &str, planner: &dyn Fn(u64) -> Box<dyn Planner<2>>, smooth: Option<Smooth>) -> f64 {
    let (mut longer, mut found, mut all) = (0.0, 0, 0);
    for round in 0..60 {
        let mut rng = Rng::new(5).child(round);
        let (world, request) = boxes(&mut rng, 12);
        let Some(least) = shortest(&world, &request) else { continue };
        all += 1;
        let Ok(plan) = planner(round).plan(&request, &world, &Budget::default()) else { continue };
        sound(&plan, &world, &request);
        // Smoothed for a robot that turns as it likes, which makes the quickest path the shortest.
        let limits = SpeedLimits { sideways: 1e9, turn: 1e9, ..Default::default() };
        let length = smooth.map_or(plan.length, |smooth| smooth.path(&plan, &limits, &world).length());
        assert!(length > least - 1e-3, "{length} {least}");
        longer += length / least - 1.0;
        found += 1;
    }
    println!("{name:28} {found} of {all}, {:.2}% longer", longer / f64::from(found) * 100.0);
    longer / f64::from(found)
}

#[test]
fn more_samples_come_nearer_to_the_shortest_way() {
    let star = |samples| over(&format!("RRT* {samples}"), &|seed| Box::new(RrtStar { samples, seed, ..Default::default() }), None);
    let (few, more, most) = (star(500), star(2000), star(8000));
    assert!(few > more && more > most && most < 0.01, "{few} {more} {most}");
    let map = |samples| over(&format!("PRM {samples}"), &|seed| Box::new(Prm { samples, seed }), None);
    let (few, more, most) = (map(500), map(2000), map(8000));
    assert!(few > more && more > most && most < 0.03, "{few} {more} {most}");
    let rough = over("RRT", &|seed| Box::new(Rrt { seed, ..Default::default() }), None);
    let cut = over("RRT, smoothed", &|seed| Box::new(Rrt { seed, ..Default::default() }), Some(Smooth::default()));
    assert!(rough > 0.2 && cut < 0.1, "{rough} {cut}");
}

fn all_find<const D: usize, T: Float>() {
    for round in 0..20 {
        let (world, request) = boxes::<D, T>(&mut Rng::new(9).child(round), 10);
        let planners: [&dyn Planner<D, T>; 3] = [&Rrt::default(), &RrtStar { samples: 1000, ..Default::default() }, &Prm { samples: 1000, seed: 0 }];
        for planner in planners {
            let plan = planner.plan(&request, &world, &Budget::default()).unwrap();
            sound(&plan, &world, &request);
            assert_eq!(plan, planner.plan(&request, &world, &Budget::default()).unwrap());
        }
    }
}

#[test]
fn they_work_in_the_air_and_in_f32() {
    all_find::<2, f32>();
    all_find::<3, f32>();
    all_find::<3, f64>();
}

#[test]
fn a_route_goes_on_where_it_stopped() {
    let (world, request) = boxes::<2, f64>(&mut Rng::new(5).child(1), 12);
    let planner = RrtStar { samples: 4000, ..Default::default() };
    let mut route = planner.route();
    let mut lengths: Vec<f64> = vec![];
    loop {
        match route.replan(&request, &[], &world, &Budget::nodes(100)) {
            Ok(plan) => {
                sound(&plan, &world, &request);
                assert!(plan.stats.opened <= 100);
                lengths.push(plan.length);
                if plan.early.is_none() { break }
                assert_eq!(plan.early, Some(Why::Budget));
            }
            Err(no) => assert_eq!(no.why, Why::Budget),
        }
    }
    assert!(lengths.windows(2).all(|two| two[1] <= two[0]) && lengths.last() < lengths.first());
    // The same tree, whether it grew in one go or in many.
    assert_eq!(planner.plan(&request, &world, &Budget::default()).unwrap().length, *lengths.last().unwrap());
}

/// A robot drives while boxes come and go. Every path has to hold in the world as it is then.
#[test]
fn routes_keep_up_with_a_changing_world() {
    let bounds = Bounds::new([0.0, 0.0], [10.0, 10.0]);
    let planners: [Box<dyn Planner<2>>; 3] = [Box::new(RrtStar { samples: 1500, ..Default::default() }), Box::new(Prm { samples: 1500, seed: 1 }), Box::new(Rrt::default())];
    for planner in planners {
        let (mut found, mut none) = (0, 0);
        for round in 0..15 {
            let mut rng = Rng::new(21).child(round);
            let mut map = CellMap::new(Grid::over(&bounds, 0.25).unwrap(), |_| false);
            let mut request = Request::new([0.6, 0.6], [9.4, 9.4], bounds);
            let mut route = planner.route();
            let mut changed = vec![];
            for _ in 0..12 {
                let plan = route.replan(&request, &changed, &Inflated::new(&map, 0.2), &Budget::default());
                changed.clear();
                match plan {
                    Ok(plan) => {
                        sound(&plan, &Inflated::new(&map, 0.2), &request);
                        found += 1;
                        // On along the path, unless that is on the goal.
                        let next = plan.points[0].lerp(&plan.points[1], 0.5);
                        if (next - request.goal).norm() > 0.5 { request.start = next }
                    }
                    Err(_) => none += 1,
                }
                for fill in [true, true, false] {
                    let low = Point2::new(between(&mut rng, 0.0, 8.0), between(&mut rng, 0.0, 8.0));
                    let area = Bounds { low, high: low + Vector::from([between(&mut rng, 0.2, 2.0), between(&mut rng, 0.2, 2.0)]) };
                    if fill && [request.start, request.goal].iter().any(|p| area.distance(p) < 0.6) { continue }
                    changed.push(map.fill(&area, fill).grown(0.2));
                }
            }
        }
        println!("{found} found, {none} not");
        assert!(found > 120);
    }
}

#[test]
fn one_roadmap_serves_many() {
    let (world, first) = boxes::<2, f64>(&mut Rng::new(5).child(3), 12);
    let asked = Cell::new(0);
    struct Counted<'a>(&'a Boxes<2, f64>, &'a Cell<u32>);
    impl Occupancy<2> for Counted<'_> {
        fn is_free(&self, p: &Point2<f64>) -> bool { self.1.set(self.1.get() + 1); self.0.is_free(p) }
        fn is_segment_free(&self, a: &Point2<f64>, b: &Point2<f64>) -> bool { self.1.set(self.1.get() + 1); self.0.is_segment_free(a, b) }
    }
    let counted = Counted(&world, &asked);
    let (map, ended) = Prm::default().build(&first.bounds, &counted, &Budget::default(), &mut |_| ());
    assert!(ended.is_none() && map.len() > 1000 && u64::from(asked.get()) == map.built.asked);
    println!("{} questions to build it, {} roads", asked.get(), map.roads().count());
    let mut rng = Rng::new(1);
    for _ in 0..50 {
        let place = |rng: &mut Rng| Point2::new(between(rng, 0.0, 10.0), between(rng, 0.0, 10.0));
        let request = Request { start: place(&mut rng), goal: place(&mut rng), ..first };
        if !world.is_free(&request.start) || !world.is_free(&request.goal) { continue }
        asked.set(0);
        let plan = map.plan(&request, &counted, &Budget::default()).unwrap();
        assert_eq!(u64::from(asked.get()), plan.stats.asked);
        sound(&plan, &world, &request);
        assert!(plan.length < shortest(&world, &request).unwrap() * 1.2 && asked.get() < 80);
    }
}

#[test]
fn mistakes_and_limits() {
    let world = Boxes(vec![Bounds::new([4.0, 4.0], [6.0, 6.0])]);
    let bounds = Bounds::new([0.0, 0.0], [10.0, 10.0]);
    let closed = Boxes(vec![Bounds::new([4.0, -1.0], [5.0, 11.0])]);
    let planners: [Box<dyn Planner<2>>; 3] = [Box::new(Rrt { samples: 2000, ..Default::default() }), Box::new(RrtStar { samples: 2000, ..Default::default() }), Box::new(Prm { samples: 500, seed: 0 })];
    for planner in planners {
        let why = |request: &Request<2>, world: &Boxes<2, f64>, budget: &Budget<'_>| planner.plan(request, world, budget).unwrap_err().why;
        let open = Request::new([1.0, 1.0], [9.0, 9.0], bounds);
        assert_eq!(why(&Request::new([5.0, 5.0], [9.0, 9.0], bounds), &world, &Budget::default()), Why::StartBlocked);
        assert_eq!(why(&Request::new([1.0, 1.0], [5.0, 5.0], bounds), &world, &Budget::default()), Why::GoalBlocked);
        assert_eq!(why(&Request::new([1.0, 1.0], [11.0, 5.0], bounds), &world, &Budget::default()), Why::GoalBlocked);
        assert_eq!(why(&open, &closed, &Budget::default()), Why::Budget);
        assert_eq!(why(&open, &world, &Budget::nodes(3)), Why::Budget);
        assert_eq!(why(&open, &world, &Budget { stop: &|| true, ..Default::default() }), Why::Stopped);
        // Beside a goal that is blocked, if that is near enough.
        let near = Request { tolerance: 1.2, ..Request::new([1.0, 1.0], [5.0, 5.0], bounds) };
        sound(&planner.plan(&near, &world, &Budget::default()).unwrap(), &world, &near);
        let far = Request { tolerance: 0.5, ..near };
        assert_eq!(why(&far, &world, &Budget::default()), Why::GoalBlocked);
        // Already there.
        let here = Request { tolerance: 0.5, ..Request::new([1.0, 1.0], [1.2, 1.2], bounds) };
        assert_eq!(planner.plan(&here, &world, &Budget::default()).unwrap().points.len(), 1);
    }
}
