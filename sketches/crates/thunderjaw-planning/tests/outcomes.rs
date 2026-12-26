//! What a planner answers when things do not go well, and what its answers look like.
use std::cell::Cell;
use thunderjaw_core::{Bounds, Duration, Grid, Occupancy, Point2, Rng};
use thunderjaw_planning::{AStar, Budget, CellMap, DStarLite, Planner, Request, ThetaStar, Why, after};
use thunderjaw_sim::{Place, Solid, World, WorldGen};

/// `#` is blocked, and the first line is the far side.
fn drawn(rows: &[&str]) -> CellMap<2> {
    let grid = Grid { low: Point2::origin(), cell: 1.0, size: [rows[0].len(), rows.len()] };
    CellMap::new(grid, |p| rows[rows.len() - 1 - p.y as usize].as_bytes()[p.x as usize] == b'#')
}

fn planners() -> [(&'static str, Box<dyn Planner<2>>); 3] {
    let cell = 1.0;
    [("A*", Box::new(AStar { cell, weight: 1.0 })), ("Theta*", Box::new(ThetaStar { cell, weight: 1.0 })), ("D* Lite", Box::new(DStarLite { cell }))]
}

#[test]
fn every_reason_has_its_name() {
    let room = drawn(&[
        ".....#..", //
        "..##.#..",
        "..#..###",
        "..#.....",
        "........",
    ]);
    let go = |start, goal| Request::new(start, goal, room.grid().bounds());
    let free = Budget::default();
    for (name, planner) in planners() {
        let why = |request: &Request<2>, budget: &Budget| planner.plan(request, &room, budget).unwrap_err().why;
        assert_eq!(why(&go([2.5, 2.5], [7.0, 0.5]), &free), Why::StartBlocked, "{name}");
        assert_eq!(why(&go([-1.0, 0.5], [7.0, 0.5]), &free), Why::StartBlocked);
        assert_eq!(why(&go([0.5, 0.5], [2.5, 1.5]), &free), Why::GoalBlocked);
        assert_eq!(why(&go([0.5, 0.5], [9.0, 1.5]), &free), Why::GoalBlocked);
        assert_eq!(why(&go([2.5, 2.5], [2.5, 1.5]), &free), Why::StartBlocked);
        assert_eq!(why(&go([0.5, 0.5], [7.5, 4.5]), &free), Why::NoPath);
        assert_eq!(why(&go([0.5, 0.5], [4.5, 4.5]), &Budget::nodes(5)), Why::Budget);
        assert_eq!(why(&go([0.5, 0.5], [4.5, 4.5]), &Budget { stop: &|| true, ..free }), Why::Stopped);
        let plan = planner.plan(&go([0.5, 0.5], [4.5, 4.5]), &room, &free).unwrap();
        assert!(plan.stats.opened <= 40 && plan.length < 9.0, "{plan:?}");
    }
    let tiny = AStar { cell: 0.0, weight: 1.0 }.plan(&go([0.5, 0.5], [4.5, 4.5]), &room, &free);
    assert_eq!(tiny.unwrap_err().why, Why::CellSize);
    let many = AStar { cell: 1e-7, weight: 1.0 }.plan(&go([0.5, 0.5], [4.5, 4.5]), &room, &free);
    assert_eq!(many.unwrap_err().why, Why::CellSize);
}

#[test]
fn a_search_from_the_start_tells_how_far_it_came() {
    let room = drawn(&["....#..", "....#..", "....#..", "....#.."]);
    let request = Request::new([0.5, 0.5], [6.5, 2.5], room.grid().bounds());
    let no = ThetaStar { cell: 1.0, weight: 1.0 }.plan(&request, &room, &Budget::default()).unwrap_err();
    let toward = no.toward.unwrap();
    assert_eq!((no.why, *toward.points.last().unwrap()), (Why::NoPath, Point2::new(3.5, 2.5)));
    assert_eq!(no.stats.opened, 16);
}

#[test]
fn a_blocked_goal_can_be_near_enough() {
    let room = drawn(&[".......", "...#...", ".......", "......."]);
    let request = Request { tolerance: 1.2, ..Request::new([6.5, 0.5], [3.5, 2.5], room.grid().bounds()) };
    for (name, planner) in planners() {
        let plan = planner.plan(&request, &room, &Budget::default()).unwrap();
        assert!((plan.points.last().unwrap() - request.goal).norm() <= 1.2, "{name}");
        assert!((plan.length - 8f64.sqrt()).abs() < 1e-12, "{name} {}", plan.length);
        let there = Request { start: Point2::new(3.5, 1.5), ..request };
        let plan = planner.plan(&there, &room, &Budget::default()).unwrap();
        assert_eq!((plan.points.len(), plan.length), (1, 0.0));
        assert_eq!(plan.path().poses.len(), 1);
    }
}

#[test]
fn no_path_goes_through_a_crack() {
    // Two blocks that touch at their corners, and a wall much thinner than a cell.
    let crack = drawn(&["..#", "##.", "..."]);
    let request = Request::new([0.5, 2.5], [2.5, 0.5], crack.grid().bounds());
    let mut thin = World::new();
    thin.add(Solid::block([0.01, 9.0, 1.0], 1.03, 0.0, 0.0));
    for (_, planner) in planners() {
        assert_eq!(planner.plan(&request, &crack, &Budget::default()).unwrap_err().why, Why::NoPath);
        let over = Request { bounds: Bounds::new([0.0, 0.0], [3.0, 3.0]), ..request };
        assert_eq!(planner.plan(&over, &thin, &Budget::default()).unwrap_err().why, Why::NoPath);
    }
}

#[test]
fn a_path_faces_along_itself() {
    let room = drawn(&["...", "#..", "..."]);
    let plan = AStar { cell: 1.0, weight: 1.0 }.plan(&Request::new([0.5, 0.5], [0.5, 2.5], room.grid().bounds()), &room, &Budget::default()).unwrap();
    assert_eq!(plan.points, [[0.5, 0.5], [1.5, 0.5], [1.5, 2.5], [0.5, 2.5]].map(Point2::from));
    let turn = std::f64::consts::FRAC_PI_2;
    let yaw: Vec<_> = plan.path().poses.iter().map(|p| p.rotation.euler_angles().2).collect();
    for (yaw, wanted) in yaw.iter().zip([0.0, turn, 2.0 * turn, 2.0 * turn]) { assert!((yaw - wanted).abs() < 1e-12) }
}

/// Hides what a world knows about room and cost, so that every move has to be asked about.
struct Quiet<'a>(&'a World);
impl Occupancy<2> for Quiet<'_> {
    fn is_free(&self, p: &Point2<f64>) -> bool { self.0.is_free(p) }
    fn is_segment_free(&self, a: &Point2<f64>, b: &Point2<f64>) -> bool { self.0.is_segment_free(a, b) }
}

#[test]
fn clearance_saves_questions_and_changes_no_answer() {
    let mut saved = 0.0;
    for seed in 0..6 {
        let place = Place::Hall { crates: 30 };
        let Ok(made) = (WorldGen { place, size: [15.0, 10.0], seed, robot_radius: 0.3 }).build() else { continue };
        let request = Request { start: made.start, goal: made.goal, bounds: Bounds::new([0.0; 2], [15.0, 10.0]), tolerance: 0.0 };
        let cell = 0.2;
        for planner in [&AStar { cell, weight: 1.0 } as &dyn Planner<2>, &ThetaStar { cell, weight: 1.0 }, &DStarLite { cell }] {
            let knows = planner.plan(&request, &made.world, &Budget::default()).unwrap();
            let asks = planner.plan(&request, &Quiet(&made.world), &Budget::default()).unwrap();
            assert_eq!((&knows.points, knows.stats.opened), (&asks.points, asks.stats.opened));
            saved += asks.stats.asked as f64 / knows.stats.asked as f64 / 18.0;
        }
    }
    println!("{saved:.1} times fewer questions");
    assert!(saved > 4.0);
}

#[test]
fn dstar_lite_carries_on_where_its_budget_ended() {
    let mut rng = Rng::new(5);
    let grid = Grid { low: Point2::origin(), cell: 1.0, size: [40, 40] };
    let mut map = CellMap::new(grid, |_| rng.happens(0.25));
    let mut request = Request::new([0.5, 0.5], [39.5, 39.5], grid.bounds());
    for corner in [request.start, request.goal] { map.fill(&Bounds { low: corner, high: corner }.grown(1.0), false); }
    let planner = DStarLite { cell: 1.0 };
    let whole = planner.plan(&request, &map, &Budget::default()).unwrap();
    let mut route = Planner::<2>::route(&planner);
    let (mut calls, mut opened) = (0, 0);
    let plan = loop {
        calls += 1;
        match route.replan(&request, &[], &map, &Budget::nodes(100)) {
            Ok(plan) => break plan,
            Err(no) => { assert_eq!(no.why, Why::Budget); opened += no.stats.opened }
        }
    };
    assert!(calls > 3);
    assert_eq!((&plan.points, opened + plan.stats.opened), (&whole.points, whole.stats.opened));
    // The same place again costs nothing. Another goal is another search.
    assert_eq!(route.replan(&request, &[], &map, &Budget::default()).unwrap().stats.opened, 0);
    request.goal = request.start.lerp(&request.goal, 0.4);
    map.fill(&Bounds { low: request.goal, high: request.goal }, false);
    let there = route.replan(&request, &[], &map, &Budget::default()).unwrap();
    assert_eq!(there, planner.plan(&request, &map, &Budget::default()).unwrap());
}

#[test]
fn a_search_can_be_watched_and_stopped() {
    let room = drawn(&["......", "......", "......"]);
    let request = Request::new([0.5, 0.5], [5.4, 2.5], room.grid().bounds());
    for (_, planner) in planners().into_iter().filter(|(name, _)| *name != "Theta*") {
        let mut steps = vec![];
        let plan = planner.plan_watched(&request, &room, &Budget::default(), &mut |step| steps.push(step)).unwrap();
        assert_eq!(steps.len() as u64, plan.stats.opened);
        assert!(steps.iter().all(|s| (s.at - s.from).norm() < 1.5));
    }
    let asked = Cell::new(0);
    let stop = || { asked.set(asked.get() + 1); asked.get() > 3 };
    let grid = AStar { cell: 0.05, weight: 1.0 }.plan(&request, &room, &Budget { stop: &stop, ..Budget::default() });
    let no = grid.unwrap_err();
    assert_eq!((no.why, no.stats.opened), (Why::Stopped, 192));
    let now = after(Duration::from_secs(0.0));
    assert_eq!(AStar::default().plan(&request, &room, &Budget { stop: &now, ..Budget::default() }).unwrap_err().why, Why::Stopped);
}

#[test]
fn cells_along_a_segment() {
    let grid = Grid { low: Point2::new(-1.0, 2.0), cell: 0.1, size: [30, 20] };
    assert_eq!(Grid::over(&grid.bounds(), 0.1), Some(grid));
    assert!((0..grid.len()).all(|i| grid.index(grid.cell(i)) == i && grid.cell_at(&grid.center(grid.cell(i))) == Some(grid.cell(i))));
    let walk = |a: [usize; 2], b: [usize; 2]| grid.cells_along(&grid.center(a), &grid.center(b)).map(|(c, _)| c.unwrap()).collect::<Vec<_>>();
    assert_eq!(walk([3, 4], [3, 6]), [[3, 4], [3, 5], [3, 6]]);
    let mut corner = walk([7, 9], [8, 10]);
    corner.sort();
    assert_eq!(corner, [[7, 9], [7, 10], [8, 9], [8, 10]]);
    // Against many points along random segments, some of which leave the grid.
    let mut rng = Rng::new(2);
    for _ in 0..2000 {
        let mut any = || Point2::new(-1.5 + 4.0 * rng.uniform::<f64>(), 1.5 + 3.0 * rng.uniform::<f64>());
        let (a, b) = (any(), any());
        let walked: Vec<_> = grid.cells_along(&a, &b).collect();
        assert!(walked.windows(2).all(|two| two[0].1 <= two[1].1));
        for i in 0..=500 {
            let along = i as f64 / 500.0;
            let near = walked.iter().rposition(|(_, entered)| *entered <= along).unwrap();
            let here = grid.cell_at(&a.lerp(&b, along));
            let close = &walked[near.saturating_sub(1)..(near + 2).min(walked.len())];
            assert!(close.iter().any(|(cell, _)| *cell == here), "{a} {b} {along} {here:?} {close:?}");
        }
    }
    let map = CellMap::new(grid, |p| p.x > 0.5);
    let hit = map.first_hit(&Point2::new(-0.95, 2.5), &Point2::new(1.05, 3.5)).unwrap();
    assert!((hit.x - 0.5).abs() < 1e-12 && (hit.y - 3.225).abs() < 1e-12, "{hit}");
}
