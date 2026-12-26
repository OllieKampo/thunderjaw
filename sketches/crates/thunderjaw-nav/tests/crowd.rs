//! A robot that crosses a hall full of people.
use thunderjaw_control::PurePursuit;
use thunderjaw_core::*;
use thunderjaw_nav::{Around, Goal, Navigator, State};
use thunderjaw_planning::{AStar, DynamicWindow};
use thunderjaw_filters::ConstantVelocity;
use thunderjaw_sim::*;
use thunderjaw_tracking::{Tracker, Tracks};

const DT: Duration = Duration::from_millis(20);
const RADIUS: f64 = 0.3;

/// People who walk to and fro between two places each, at their own pace.
fn people(s: &mut Simulation, count: usize, reactivity: f64, seed: u64, start: Vector3<f64>) {
    let mut rng = Rng::new(seed ^ 0x77);
    let mut placed = 0;
    while placed < count {
        let mut place = || Point3::new(2.0 + 16.0 * rng.uniform::<f64>(), 1.0 + 8.0 * rng.uniform::<f64>(), 0.0);
        let (from, to) = (place(), place());
        let long = (to - from).norm();
        if long < 4.0 || (from.coords - start).norm() < 2.5 { continue }
        let secs = long / (0.6 + 0.8 * rng.uniform::<f64>());
        let at = |t: f64| Duration::from_secs(t);
        let corners = vec![(at(0.0), from), (at(secs), to), (at(2.0 * secs), from)];
        s.add_mover(Figure::Person { height: 1.75 }, Route::Corners { corners, looped: true }, reactivity);
        placed += 1;
    }
}

fn hall() -> World {
    let mut world = World::new();
    for (size, x, y) in [([20.0, 0.2, 2.0], 10.0, -0.1), ([20.0, 0.2, 2.0], 10.0, 10.1), ([0.2, 10.0, 2.0], -0.1, 5.0), ([0.2, 10.0, 2.0], 20.1, 5.0)] {
        world.add(Solid::block(size, x, y, 0.0));
    }
    world
}

#[derive(Debug)]
struct Crossed { state: State, seconds: f64, touches: usize, fault: usize, least: f64, slow: f64, last: f64 }

fn cross(navigator: &Navigator, count: usize, reactivity: f64, seed: u64, tracked: Seen) -> Crossed {
    let start = Transform3::from_translation(1.0, 5.0, 0.0);
    let mut s = Simulation::new(hall(), Duration::from_millis(5), seed);
    let still = hall(); // the map, which knows nobody
    let body = Solid::new(Shape::Cylinder { radius: RADIUS, height: 0.3 }, Transform3::from_translation(0.0, 0.0, 0.2));
    let rover = s.add_robot("rover", Kinematic::new(DiffDrive::default(), start).with_body(body)).unwrap();
    people(&mut s, count, reactivity, seed, start.translation);
    let mut trip = navigator.start(Goal::at([19.0, 5.0])).unwrap();
    let (tracker, mut list, mut eyes) = (Tracker::new(ConstantVelocity::<2> { wander: 1.0 }), Tracks::new(), Rng::new(seed));
    let mut done = Crossed { state: trip.state(), seconds: 0.0, touches: 0, fault: 0, least: 9.0, slow: 0.0, last: -9.0 };
    while !trip.state().is_over() && done.seconds < 120.0 {
        let truth = *s.robot(rover).unwrap().state();
        let tracks: Vec<_> = s.movers().iter().enumerate().map(|(i, m)| TrackedObject { id: TrackId(i as u32), position: m.position, velocity: m.velocity, covariance: Matrix::<f64, 6, 6>::zeros() }).collect();
        // Ten times a second a detector finds nine in ten of them, 10 cm off on each axis.
        if matches!(tracked, Seen::Tracked) && ((done.seconds * 50.0).round() as u64).is_multiple_of(5) {
            let mut some = || eyes.gaussian(0.0, 0.1);
            let seen: Vec<_> = tracks.iter().map(|t| Detection { position: t.position + Vector3::new(some(), some(), 0.0), covariance: Matrix::<f64, 3, 3>::from_diagonal_element(0.01) }).collect();
            let seen: Vec<_> = seen.into_iter().filter(|_| eyes.happens(0.9)).collect();
            tracker.step(&mut list, s.report().time, &seen).unwrap();
        }
        let ago = list.time().map_or(0.0, |time| (s.report().time - time).as_secs::<f64>());
        let found: Vec<_> = list.objects().map(|o| TrackedObject { position: o.position + o.velocity * ago, ..*o }).collect();
        // What a lidar would see of them, with nothing to tell that it moves.
        let points: Vec<Point2<f64>> = tracks.iter().flat_map(|t| (0..16).map(|k| (f64::from(k) * std::f64::consts::FRAC_PI_8).sin_cos()).map(|(y, x)| Point2::new(t.position.x + 0.3 * x, t.position.y + 0.3 * y))).collect();
        let around = match tracked {
            Seen::Tracks => Around::new(&still).tracks(&tracks),
            Seen::Points => Around::new(&still).points(&points),
            Seen::World => Around::new(s.world()),
            Seen::Tracked => Around::new(&still).tracks(&found),
        };
        let order = navigator.step(&mut trip, &truth.pose, &around, DT).unwrap();
        s.send(rover, Action::Velocity(order)).unwrap();
        let hits = s.run(DT).unwrap().collisions.len();
        let speed = truth.twist.linear.norm();
        let near = s.movers().iter().map(|m| (m.position.coords - truth.pose.translation).xy()).min_by(|a, b| a.norm().total_cmp(&b.norm())).unwrap_or(Vector2::new(9.0, 0.0));
        done.least = done.least.min(near.norm());
        if hits > 0 {
            // One person who walks through it is one touch. It is the robot's fault if it was
            // driving toward them.
            if done.seconds - done.last > 1.0 {
                done.touches += 1;
                done.fault += usize::from(speed > 0.05 && truth.velocity().xy().dot(&near) > 0.0);
            }
            done.last = done.seconds;
        }
        done.seconds += 0.02;
        if speed < 0.05 { done.slow += 0.02 }
    }
    done.state = trip.state();
    done
}

fn navigator(window: Option<DynamicWindow>) -> Navigator {
    let mut n = Navigator::new(AStar { cell: 0.1, weight: 1.0 }, PurePursuit::default(), RADIUS, Bounds::new([0.0; 2], [20.0, 10.0]));
    n.window = window;
    n
}

/// How the robot sees people.
#[derive(Clone, Copy)]
enum Seen { Tracks, Points, World, Tracked }

fn show(name: &str, navigator: &Navigator, tracked: Seen, count: usize, reactivity: f64, runs: u64) {
    let clock = std::time::Instant::now();
    let runs: Vec<_> = std::thread::scope(|scope| {
        let all: Vec<_> = (0..4).map(|part| scope.spawn(move || (0..runs / 4).map(|k| cross(navigator, count, reactivity, 4 * k + part, tracked)).collect::<Vec<_>>())).collect();
        all.into_iter().flat_map(|part| part.join().unwrap()).collect()
    });
    let n = runs.len();
    let arrived: Vec<_> = runs.iter().filter(|r| r.state == State::Arrived).collect();
    println!("{name:24} {count:2} people, reactivity {reactivity}: {} of {n} arrive, {:5.1} s ({:4.1} s standing), touches {:3}, {:3} at its fault in {} runs, middles {:.2} m apart [{:.0} s]",
        arrived.len(), arrived.iter().map(|r| r.seconds).sum::<f64>() / arrived.len().max(1) as f64, arrived.iter().map(|r| r.slow).sum::<f64>() / arrived.len().max(1) as f64,
        runs.iter().map(|r| r.touches).sum::<usize>(), runs.iter().map(|r| r.fault).sum::<usize>(), runs.iter().filter(|r| r.fault > 0).count(), runs.iter().map(|r| r.least).fold(9.0, f64::min), clock.elapsed().as_secs_f64());
}

#[test]
#[ignore = "measures"]
fn measure() {
    let (with, without) = (navigator(Some(DynamicWindow::default())), navigator(None));
    let only: Option<usize> = std::env::var("PEOPLE").ok().and_then(|count| count.parse().ok());
    for count in [5, 10, 20].into_iter().filter(|count| only.is_none_or(|only| only == *count)) {
        for reactivity in [0.0, 1.0] {
            show("stops and searches", &without, Seen::World, count, reactivity, 32);
            show("window, points alone", &with, Seen::Points, count, reactivity, 32);
            show("window, true tracks", &with, Seen::Tracks, count, reactivity, 32);
            show("window, a tracker's", &with, Seen::Tracked, count, reactivity, 32);
        }
    }
}

/// Ten people who give way, as the simulator shows them and as a tracker makes them out.
#[test]
fn nobody_who_gives_way_is_touched() {
    let navigator = navigator(Some(DynamicWindow::default()));
    for seen in [Seen::Tracks, Seen::Tracked] {
        for seed in 0..6 {
            let done = cross(&navigator, 10, 1.0, seed, seen);
            assert!(done.state == State::Arrived && done.touches == 0, "{seed} {done:?}");
        }
    }
}
