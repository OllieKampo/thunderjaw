//! The grid planners against slower ways to the same answer.
use std::collections::BTreeSet;
use thunderjaw_core::{Bounds, Float, Grid, Occupancy, Point, Point2, Rng, Vector};
use thunderjaw_planning::{AStar, Budget, CellMap, DStarLite, Plan, Planner, Request, ThetaStar, Why};

/// A map with random blocks, and a price on some of its cells.
#[derive(Clone)]
struct Priced<const D: usize, T: Float> { map: CellMap<D, T>, price: Vec<T> }

impl<const D: usize, T: Float> Occupancy<D, T> for Priced<D, T> {
    fn is_free(&self, p: &Point<T, D>) -> bool { self.map.is_free(p) }
    fn is_segment_free(&self, a: &Point<T, D>, b: &Point<T, D>) -> bool { self.map.is_segment_free(a, b) }
    fn cost(&self, p: &Point<T, D>) -> T { self.map.grid().cell_at(p).map_or(T::zero(), |c| self.price[self.map.grid().index(c)]) }
}

fn random<const D: usize, T: Float>(rng: &mut Rng, across: usize, share: f64, priced: bool) -> Priced<D, T> {
    let bounds = Bounds::new([T::zero(); D], [T::lit(across as f64 * 0.5); D]);
    let grid = Grid::over(&bounds, T::lit(0.5)).unwrap();
    assert_eq!(grid.size, [across; D]);
    let map = CellMap::new(grid, |_| rng.happens(share));
    let price = (0..grid.len()).map(|_| if priced && rng.happens(0.3) { T::lit(between(rng, 0.0, 4.0)) } else { T::zero() }).collect();
    Priced { map, price }
}

fn free_place<const D: usize, T: Float>(rng: &mut Rng, world: &Priced<D, T>) -> Point<T, D> {
    let high = world.map.grid().bounds().high;
    loop {
        let p = Point::from(Vector::<T, D>::from_fn(|i, _| T::lit(between(rng, 0.0, high[i].to_f64()))));
        if world.is_free(&p) { return p }
    }
}

/// Dijkstra (1959) the plain way, on the same moves, with nothing shared with the crate.
fn dijkstra<const D: usize, T: Float>(world: &Priced<D, T>, request: &Request<D, T>) -> Option<f64> {
    let grid = world.map.grid();
    let n = grid.len();
    let center = |i: usize| grid.center(grid.cell(i));
    let price = |i: usize| world.price[i].to_f64();
    // What the cells on a straight line ask for.
    let paid = |a: &Point<T, D>, b: &Point<T, D>| {
        let cells: Vec<_> = grid.cells_along(a, b).collect();
        let costs = (0..cells.len()).map(|i| {
            let until = cells.get(i + 1).map_or(1.0, |c| c.1.to_f64());
            price(grid.index(cells[i].0.unwrap())) * (until - cells[i].1.to_f64())
        });
        (b - a).norm().to_f64() * (1.0 + costs.sum::<f64>())
    };
    let join = |p: &Point<T, D>, i: usize| {
        let c = center(i);
        let near = (0..D).all(|k| (c[k] - p[k]).abs() <= grid.cell);
        (near && world.is_free(&c) && world.is_segment_free(p, &c)).then(|| paid(p, &c))
    };
    let mut best = vec![f64::INFINITY; n];
    for (i, b) in best.iter_mut().enumerate() { if let Some(way) = join(&request.start, i) { *b = way } }
    let mut done = vec![false; n];
    loop {
        let at = (0..n).filter(|i| !done[*i] && best[*i].is_finite()).min_by(|a, b| best[*a].total_cmp(&best[*b]));
        let Some(at) = at else { break };
        done[at] = true;
        let cell = grid.cell(at);
        for to in 0..n {
            let other = grid.cell(to);
            if to == at || (0..D).any(|k| cell[k].abs_diff(other[k]) > 1) || !world.is_segment_free(&center(at), &center(to)) { continue }
            let way = (center(to) - center(at)).norm().to_f64() * (1.0 + (price(at) + price(to)) / 2.0);
            best[to] = best[to].min(best[at] + way);
        }
    }
    let end = (0..n).filter_map(|i| join(&request.goal, i).map(|way| best[i] + way)).fold(f64::INFINITY, f64::min);
    let direct = (request.goal - request.start).norm();
    let near = direct <= grid.cell * T::lit(D as f64).sqrt() && world.is_segment_free(&request.start, &request.goal);
    let end = if near { end.min(paid(&request.start, &request.goal)) } else { end };
    end.is_finite().then_some(end)
}

fn sound<const D: usize, T: Float>(plan: &Plan<D, T>, world: &dyn Occupancy<D, T>, request: &Request<D, T>) {
    assert_eq!(plan.points[0], request.start);
    assert!((plan.points.last().unwrap() - request.goal).norm() <= request.tolerance);
    // Merged moves are asked about in one go here.
    assert!(plan.points.windows(2).all(|two| world.is_segment_free(&two[0], &two[1])), "{:?}", plan.points);
}

fn astar_is_dijkstra<const D: usize, T: Float>(across: usize, rounds: usize, off: f64) {
    let rng = Rng::new(7);
    let (mut found, mut none) = (0, 0);
    for round in 0..rounds {
        let rng = &mut rng.child(round as u64);
        let share = between(rng, 0.0, 0.5);
        let world = random::<D, T>(rng, across, share, round % 2 == 0);
        let request = Request { start: free_place(rng, &world), goal: free_place(rng, &world), bounds: world.map.grid().bounds(), tolerance: T::zero() };
        let wanted = dijkstra(&world, &request);
        let cell = T::lit(0.5);
        for planner in [&AStar { cell, weight: T::one() } as &dyn Planner<D, T>, &DStarLite { cell }] {
            match (planner.plan(&request, &world, &Budget::default()), wanted) {
                (Ok(plan), Some(wanted)) => {
                    sound(&plan, &world, &request);
                    assert!((plan.cost.to_f64() - wanted).abs() < off * wanted.max(1.0), "{} {wanted}", plan.cost);
                    found += 1;
                }
                (Err(no), None) => { assert_eq!(no.why, Why::NoPath); none += 1 }
                (got, wanted) => panic!("{round}: {got:?} {wanted:?}"),
            }
        }
        if let Some(wanted) = wanted {
            let hasty = AStar { cell, weight: T::lit(2.0) }.plan(&request, &world, &Budget::default()).unwrap();
            assert!(hasty.cost.to_f64() <= 2.0 * wanted + off);
        }
    }
    println!("{found} found, {none} without a way");
    assert!(found > 20 && none > 0);
}

#[test]
fn astar_and_dstar_lite_find_the_best_path() {
    astar_is_dijkstra::<2, f64>(14, 300, 1e-12);
    astar_is_dijkstra::<2, f32>(14, 100, 1e-5);
    astar_is_dijkstra::<3, f64>(6, 100, 1e-12);
}

/// A robot drives, cells appear and vanish and change their price, and after every one of these
/// D* Lite has to agree with a search from the beginning.
fn repairs<const D: usize, T: Float>(across: usize, runs: usize, off: f64) {
    let rng = Rng::new(3);
    let (mut agreed, mut kept, mut fresh) = (0, 0, 0);
    for run in 0..runs {
        let rng = &mut rng.child(run as u64);
        let mut world = random::<D, T>(rng, across, 0.25, run % 2 == 0);
        let cell = T::lit(0.5);
        let grid = *world.map.grid();
        let mut request = Request { start: free_place(rng, &world), goal: free_place(rng, &world), bounds: grid.bounds(), tolerance: T::zero() };
        let planner = DStarLite { cell };
        let mut route = Planner::<D, T>::route(&planner);
        let mut changed = vec![];
        for step in 0..40 {
            let budget = if rng.happens(0.2) { Budget::nodes(rng.below(30)) } else { Budget::default() };
            let again = AStar { cell, weight: T::one() }.plan(&request, &world, &Budget::default());
            let repaired = route.replan(&request, &changed, &world, &budget);
            changed.clear();
            match (&repaired, &again) {
                (Ok(a), Ok(b)) => {
                    sound(a, &world, &request);
                    assert!((a.cost - b.cost).to_f64().abs() < off * b.cost.to_f64().max(1.0), "run {run} step {step}: {} {}", a.cost, b.cost);
                    agreed += 1;
                    if step > 0 { kept += a.stats.opened; fresh += b.stats.opened }
                    if let Some(next) = a.points.get(1) { request.start = request.start.lerp(next, T::lit(between(rng, 0.0, 1.0))) }
                }
                (Err(a), _) if a.why == Why::Budget => (),
                (Err(a), Err(b)) => assert_eq!(a.why, b.why, "run {run} step {step}"),
                _ => panic!("run {run} step {step}: {repaired:?} {again:?}"),
            }
            for _ in 0..rng.below(4) {
                let low = free_or_not::<D, T>(rng, &grid);
                let area = Bounds { low, high: low + Vector::from_fn(|_, _| T::lit(between(rng, 0.0, 1.5))) };
                let blocked = rng.happens(0.5);
                changed.push(world.map.fill(&area, blocked));
                if run % 2 == 0 {
                    let i = rng.below(grid.len() as u64) as usize;
                    world.price[i] = T::lit(between(rng, 0.0, 4.0));
                    let c = grid.center(grid.cell(i));
                    changed.push(Bounds { low: c, high: c });
                }
            }
        }
    }
    println!("{agreed} agreed, {kept} nodes against {fresh}");
}

fn free_or_not<const D: usize, T: Float>(rng: &mut Rng, grid: &Grid<D, T>) -> Point<T, D> {
    let high = grid.bounds().high;
    Point::from(Vector::from_fn(|i, _| T::lit(between(rng, 0.0, high[i].to_f64()))))
}

#[test]
fn dstar_lite_repairs_its_path() {
    repairs::<2, f64>(20, 200, 1e-12);
    repairs::<2, f32>(20, 100, 1e-5);
    repairs::<3, f64>(8, 40, 1e-12);
}

/// The true shortest way between square blocks turns only at their corners.
fn around_corners(world: &Priced<2, f64>, request: &Request<2>) -> Option<f64> {
    let grid = world.map.grid();
    let mut corners = BTreeSet::new();
    for i in 0..grid.len() {
        let [x, y] = grid.cell(i);
        if world.map.is_blocked([x, y]) { corners.extend([(x, y), (x + 1, y), (x, y + 1), (x + 1, y + 1)]) }
    }
    let mut points = vec![request.start, request.goal];
    let hair = 1e-7;
    for (x, y) in corners {
        for (a, b) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
            let p = Point2::new(x as f64 * grid.cell + a * hair, y as f64 * grid.cell + b * hair);
            if world.is_free(&p) { points.push(p) }
        }
    }
    let mut best = vec![f64::INFINITY; points.len()];
    let mut done = vec![false; points.len()];
    best[0] = 0.0;
    loop {
        let at = (0..points.len()).filter(|i| !done[*i] && best[*i].is_finite()).min_by(|a, b| best[*a].total_cmp(&best[*b]))?;
        if at == 1 { return Some(best[1]) }
        done[at] = true;
        for to in 0..points.len() {
            let way = best[at] + (points[to] - points[at]).norm();
            if way < best[to] && world.is_segment_free(&points[at], &points[to]) { best[to] = way }
        }
    }
}

#[test]
fn theta_star_is_near_the_true_shortest_path() {
    let rng = Rng::new(11);
    for cell in [0.25, 0.125, 0.0625] {
        let (mut sum, mut worst, mut n, mut asked, mut opened, mut grid_sum) = (0.0, 0.0f64, 0, 0, 0, 0.0);
        for round in 0..60 {
            let rng = &mut rng.child(round);
            let share = between(rng, 0.05, 0.3);
            let world = random::<2, f64>(rng, 24, share, false);
            let request = Request { start: free_place(rng, &world), goal: free_place(rng, &world), bounds: world.map.grid().bounds(), tolerance: 0.0 };
            let Some(best) = around_corners(&world, &request) else { continue };
            // A finer grid than the map's own, so that the narrow gaps are found too.
            let Ok(plan) = (ThetaStar { cell, weight: 1.0 }).plan(&request, &world, &Budget::default()) else { continue };
            let grid = AStar { cell, weight: 1.0 }.plan(&request, &world, &Budget::default()).unwrap();
            sound(&plan, &world, &request);
            assert!((plan.cost - plan.length).abs() < 1e-9);
            assert!(plan.length >= best - 1e-5 && plan.length <= grid.length + 1e-9, "{} {best} {}", plan.length, grid.length);
            let over = plan.length / best - 1.0;
            sum += over;
            grid_sum += grid.length / best - 1.0;
            worst = worst.max(over);
            n += 1;
            asked += plan.stats.asked;
            opened += plan.stats.opened;
        }
        println!("{cell}: {n} paths, {:.2}% too long, worst {:.2}%, A* {:.2}%, {opened} opened, {asked} asked", 100.0 * sum / n as f64, 100.0 * worst, 100.0 * grid_sum / n as f64);
        assert!(n > 40 && sum / (n as f64) < 0.04);
    }
}

#[test]
fn theta_star_weighs_the_price() {
    let rng = Rng::new(21);
    let (mut sum, mut n) = (0.0, 0);
    for round in 0..80 {
        let rng = &mut rng.child(round);
        let world = random::<2, f64>(rng, 24, 0.1, true);
        let request = Request { start: free_place(rng, &world), goal: free_place(rng, &world), bounds: world.map.grid().bounds(), tolerance: 0.0 };
        let free = Budget::default();
        let Ok(plan) = ThetaStar { cell: 0.25, weight: 1.0 }.plan(&request, &world, &free) else { continue };
        let grid = AStar { cell: 0.25, weight: 1.0 }.plan(&request, &world, &free).unwrap();
        // What the path costs, added up in many small steps.
        let paid: f64 = plan.points.windows(2).map(|two| {
            let long = (two[1] - two[0]).norm();
            (0..4000).map(|i| (1.0 + world.cost(&two[0].lerp(&two[1], (i as f64 + 0.5) / 4000.0))) * long / 4000.0).sum::<f64>()
        }).sum();
        assert!((plan.cost - paid).abs() < 2e-2 * paid, "{} {paid}", plan.cost);
        assert!(plan.cost < grid.cost * 1.05, "{} {}", plan.cost, grid.cost);
        sum += plan.cost / grid.cost;
        n += 1;
    }
    println!("{n} paths, {:.3} of what A* pays", sum / n as f64);
    assert!(n > 60);
}

fn between(rng: &mut Rng, low: f64, high: f64) -> f64 { low + rng.uniform::<f64>() * (high - low) }

/// A world that says of some lines that they are free one way and not the other, as a real one
/// may for a line that only just fits.
struct OneWay { closed: f64 }
impl Occupancy<2, f64> for OneWay {
    fn is_free(&self, p: &Point<f64, 2>) -> bool { (p.x - self.closed).abs() > 0.3 || p.y > 8.0 }
    fn is_segment_free(&self, from: &Point<f64, 2>, to: &Point<f64, 2>) -> bool {
        let odd = ((from.x * 7.0 + from.y * 13.0 + to.x * 29.0 + to.y * 3.0) * 10.0).round() as i64 % 3 == 0;
        self.is_free(from) && self.is_free(to) && !odd
    }
}

#[test]
fn a_line_that_is_free_one_way_only_does_not_trap_dstar_lite() {
    let mut request = Request::new([0.55, 5.05], [9.45, 5.05], Bounds::new([0.0, 0.0], [10.0, 10.0]));
    let planner = DStarLite { cell: 0.1 };
    let mut route = Planner::<2, f64>::route(&planner);
    let (mut rng, mut before) = (Rng::new(4), 5.0);
    let mut changed = vec![];
    for _ in 0..60 {
        let world = OneWay { closed: before };
        if let Ok(plan) = route.replan(&request, &changed, &world, &Budget::nodes(1_000_000)) {
            assert!(plan.points.len() < 10_000 && plan.stats.opened < 25_000, "{:?}", plan.stats);
            let step = (plan.points[1] - request.start).cap_magnitude(0.1);
            request.start += step;
        }
        let next = between(&mut rng, 2.0, 8.0);
        changed = vec![Bounds::new([before - 0.3, 0.0], [before + 0.3, 8.0]), Bounds::new([next - 0.3, 0.0], [next + 0.3, 8.0])];
        before = next;
    }
}
