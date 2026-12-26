//! How long the planners take in generated places, and how good their paths are.
use std::time::Instant;
use thunderjaw_core::{Bounds, Vector2};
use thunderjaw_planning::{AStar, Budget, DStarLite, Inflated, Planner, Prm, Request, Rrt, RrtStar, Smooth, SpeedLimits, ThetaStar};
use thunderjaw_sim::{Place, Solid, WorldGen};

fn median(mut list: Vec<f64>) -> f64 { list.sort_by(f64::total_cmp); list[list.len() / 2] }

#[test]
#[ignore = "takes time"]
fn warehouse() { race(Place::Warehouse { aisle_width: 2.0, shelf_depth: 1.0 }) }

#[test]
#[ignore = "takes time"]
fn office() { race(Place::Office { rooms: [4, 3], door_width: 1.0 }) }

#[test]
#[ignore = "takes time"]
fn hall() { race(Place::Hall { crates: 40 }) }

fn race(place: Place) {
    let made: Vec<_> = (0..9).filter_map(|seed| WorldGen { place: place.clone(), size: [30.0, 20.0], seed, robot_radius: 0.3 }.build().ok()).collect();
    let requests: Vec<_> = made.iter().map(|m| {
        Request::new([m.start.x, m.start.y], [m.goal.x, m.goal.y], Bounds::new([0.0, 0.0], [30.0, 20.0]))
    }).collect();
    println!("{place:?}, {} of them", made.len());
    let cell = 0.1;
    type Make = fn(u64) -> Box<dyn Planner<2>>;
    let planners: [(&str, Make); 11] = [
        ("A*", |_| Box::new(AStar { cell: 0.1, weight: 1.0 })),
        ("A* 1.5", |_| Box::new(AStar { cell: 0.1, weight: 1.5 })),
        ("Theta*", |_| Box::new(ThetaStar { cell: 0.1, weight: 1.0 })),
        ("Theta* 1.5", |_| Box::new(ThetaStar { cell: 0.1, weight: 1.5 })),
        ("D* Lite", |_| Box::new(DStarLite { cell: 0.1 })),
        ("RRT", |seed| Box::new(Rrt { seed, ..Default::default() })),
        ("RRT* 1000", |seed| Box::new(RrtStar { seed, samples: 1000, ..Default::default() })),
        ("RRT* 5000", |seed| Box::new(RrtStar { seed, ..Default::default() })),
        ("PRM 500", |seed| Box::new(Prm { seed, samples: 500 })),
        ("PRM 2000", |seed| Box::new(Prm { seed, samples: 2000 })),
        ("PRM 5000", |seed| Box::new(Prm { seed, samples: 5000 })),
    ];
    println!("  planner       plan ms  opened   asked turns length | smooth ms length  drive s (as planned)");
    for (name, planner) in planners {
        let mut all: [Vec<f64>; 9] = Default::default();
        let (mut none, mut tried) = (0, 0);
        for (m, request) in made.iter().zip(&requests) {
            let world = Inflated::new(&m.world, 0.3);
            let limits = SpeedLimits::default();
            for seed in 0..if name.contains('R') { 5 } else { 1 } {
                let begin = Instant::now();
                let plan = planner(seed).plan(request, &world, &Budget::default());
                let ms = begin.elapsed().as_secs_f64() * 1e3;
                tried += 1;
                let Ok(plan) = plan else { none += 1; continue };
                let begin = Instant::now();
                let path = Smooth::default().path(&plan, &limits, &world);
                let smooth_ms = begin.elapsed().as_secs_f64() * 1e3;
                let seconds = |path| limits.along(path, 0.0, 0.0).duration().unwrap().as_secs::<f64>();
                let row = [ms, plan.stats.opened as f64, plan.stats.asked as f64, plan.points.len() as f64 - 2.0, plan.length, smooth_ms, path.length(), seconds(&path), seconds(&plan.path())];
                for (list, value) in all.iter_mut().zip(row) { list.push(value) }
            }
        }
        let mean = |list: &[f64]| list.iter().sum::<f64>() / list.len() as f64;
        println!("  {name:12} {:8.2} {:7.0} {:7.0} {:5.0} {:6.2} | {:9.2} {:6.2} {:8.1} ({:.1}) {none} of {tried} without a way", median(all[0].clone()), median(all[1].clone()), median(all[2].clone()), median(all[3].clone()), mean(&all[4]), median(all[5].clone()), mean(&all[6]), mean(&all[7]), mean(&all[8]));
    }
    // A box is dropped on the path, a third of the way along.
    let (mut again, mut repaired, mut n1, mut n2, mut drive, mut no) = (vec![], vec![], vec![], vec![], vec![], 0);
    for (m, request) in made.into_iter().zip(&requests) {
        let mut real = m.world;
        let planner = DStarLite { cell };
        let mut route = Planner::<2>::route(&planner);
        let plan = route.replan(request, &[], &Inflated::new(&real, 0.3), &Budget::default()).unwrap();
        let along = |mut left: f64| {
            for two in plan.points.windows(2) {
                let long = (two[1] - two[0]).norm();
                if left <= long { return two[0].lerp(&two[1], left / long) }
                left -= long;
            }
            request.goal
        };
        // Driving on without any change.
        let moved = Request { start: along(plan.length * 0.15), ..*request };
        let begin = Instant::now();
        route.replan(&moved, &[], &Inflated::new(&real, 0.3), &Budget::default()).unwrap();
        drive.push(begin.elapsed().as_secs_f64() * 1e3);
        let at = along(plan.length * 0.33);
        real.add(Solid::block([0.6, 0.6, 1.0], at.x, at.y, 0.0));
        let half = Vector2::repeat(0.3 + 0.3);
        let changed = [Bounds { low: at - half, high: at + half }];
        let world = Inflated::new(&real, 0.3);
        let begin = Instant::now();
        let a = route.replan(&moved, &changed, &world, &Budget::default());
        repaired.push(begin.elapsed().as_secs_f64() * 1e3);
        let begin = Instant::now();
        let b = AStar { cell, weight: 1.0 }.plan(&moved, &world, &Budget::default());
        again.push(begin.elapsed().as_secs_f64() * 1e3);
        match (a, b) {
            (Ok(a), Ok(b)) => { assert!((a.cost - b.cost).abs() < 1e-9); n1.push(a.stats.opened as f64); n2.push(b.stats.opened as f64) }
            (Err(a), Err(b)) => { assert_eq!(a.why, b.why); no += 1; n1.push(a.stats.opened as f64); n2.push(b.stats.opened as f64) }
            (a, b) => panic!("{a:?} {b:?}"),
        }
    }
    println!("  driving on {:.3} ms; repair {:.2} ms, {:.0} opened (worst {:.2} ms); A* again {:.2} ms, {:.0} opened; {no} without a way",
        median(drive), median(repaired.clone()), median(n1), repaired.iter().fold(0.0f64, |a, b| a.max(*b)), median(again), median(n2));
}

#[test]
#[ignore = "takes time"]
fn race_in_the_air() {
    let place = Place::Hall { crates: 60 };
    let made: Vec<_> = (0..5).filter_map(|seed| WorldGen { place: place.clone(), size: [20.0, 15.0], seed, robot_radius: 0.3 }.build().ok()).collect();
    let cell = 0.2;
    let planners: [(&str, Box<dyn Planner<3>>); 3] = [
        ("A*", Box::new(AStar { cell, weight: 1.0 })),
        ("Theta*", Box::new(ThetaStar { cell, weight: 1.0 })),
        ("D* Lite", Box::new(DStarLite { cell })),
    ];
    for (name, planner) in planners {
        let (mut times, mut lengths, mut opened, mut asked) = (vec![], vec![], vec![], vec![]);
        for m in &made {
            let request = Request::new([m.start.x, m.start.y, 0.5], [m.goal.x, m.goal.y, 0.5], Bounds::new([0.0, 0.0, 0.2], [20.0, 15.0, 1.2]));
            let begin = Instant::now();
            let plan = planner.plan(&request, &m.world, &Budget::default()).unwrap();
            times.push(begin.elapsed().as_secs_f64() * 1e3);
            lengths.push(plan.length);
            opened.push(plan.stats.opened as f64);
            asked.push(plan.stats.asked as f64);
        }
        println!("  {name:17} {:7.2} ms, {:6.0} opened, {:6.0} asked, {:.2} m", median(times), median(opened), median(asked), lengths.iter().sum::<f64>() / made.len() as f64);
    }
}
