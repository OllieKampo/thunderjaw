//! The dynamic window, one decision at a time and then a drive.
use thunderjaw_core::*;
use thunderjaw_planning::{CellMap, DynamicWindow, Moving, Sight, SpeedLimits};

const DT: Duration = Duration::from_millis(20);

struct Open;
impl<const D: usize, T: Float> Occupancy<D, T> for Open {
    fn is_free(&self, _: &Point<T, D>) -> bool { true }
    fn is_segment_free(&self, _: &Point<T, D>, _: &Point<T, D>) -> bool { true }
    fn clearance(&self, _: &Point<T, D>) -> Option<T> { Some(T::lit(1e9)) }
}

fn somebody<T: Float>(x: f64, y: f64, vx: f64, vy: f64) -> TrackedObject<T> {
    let l = T::lit;
    TrackedObject { id: TrackId(0), position: Point3::new(l(x), l(y), T::zero()), velocity: Vector3::new(l(vx), l(vy), T::zero()), covariance: Matrix::<T, 6, 6>::zeros() }
}

/// Drives a robot that does just what it is told. Gives its way, how near it came to anybody, and
/// when it was within 10 cm of the aim.
fn drive<const D: usize, T: Float>(window: &DynamicWindow<T>, world: &dyn Occupancy<D, T>, mut people: Vec<TrackedObject<T>>, aim: [f64; D], secs: f64) -> (Vec<Vector3<T>>, T, Option<f64>) {
    let limits = SpeedLimits::default();
    let mut robot = Moving { pose: Transform3::identity(), velocity: VelocityCommand::default(), radius: T::lit(0.3) };
    let aim = Point::<T, D>::from(aim.map(T::lit));
    let (mut way, mut least, mut arrived) = (vec![], T::lit(1e9), None);
    for k in 0..(secs / 0.02) as usize {
        let choice = window.choose(&robot, &aim, &limits, &Sight { world, points: &[], tracks: &people }, DT);
        let v = choice.order;
        let dt = DT.as_secs::<T>();
        robot.pose = robot.pose.plus(&(Twist3 { linear: Vector3::new(v.forward, v.sideways, v.up), angular: Vector3::z() * v.turn } * dt));
        robot.velocity = v;
        for one in &mut people {
            one.position += one.velocity * dt;
            least = least.min((one.position.coords - robot.pose.translation).norm());
        }
        way.push(robot.pose.translation);
        let left = (0..D).fold(T::zero(), |sum, i| sum + (aim[i] - robot.pose.translation[i]) * (aim[i] - robot.pose.translation[i])).sqrt();
        if left < T::lit(0.1) { arrived = Some(k as f64 * 0.02); break }
    }
    (way, least, arrived)
}

#[test]
fn it_drives_straight_when_nothing_is_in_the_way() {
    let (way, _, arrived) = drive::<2, f64>(&DynamicWindow::default(), &Open, vec![], [5.0, 0.0], 9.0);
    println!("arrived after {arrived:?} s, at most {:.4} m aside", way.iter().map(|p| p.y.abs()).fold(0.0, f64::max));
    assert!(arrived.is_some_and(|t| t < 7.0) && way.iter().all(|p| p.y.abs() < 1e-9));
}

fn meets<T: Float>() {
    let window = DynamicWindow::<T>::default();
    let reach = T::lit(0.3) + T::lit(0.3); // somebody is about that wide, `size` leaves room for a stride
    for (name, x, y, vx, vy) in [("stands", 2.5, 0.0, 0.0, 0.0), ("comes straight at it", 5.0, 0.05, -1.0, 0.0), ("crosses", 2.5, -2.5, 0.0, 1.0), ("walks ahead, slowly", 1.5, 0.0, 0.3, 0.0), ("comes from behind", -4.0, 0.1, 1.4, 0.0)] {
        let (_, least, arrived) = drive::<2, T>(&window, &Open, vec![somebody(x, y, vx, vy)], [6.0, 0.0], 14.0);
        println!("somebody {name}: {least:.2} m apart, arrived after {arrived:?} s");
        assert!(least >= reach && arrived.is_some_and(|t| t < 12.0), "{name}");
    }
}

#[test]
fn it_gets_past_somebody() {
    meets::<f64>();
    meets::<f32>();
}

/// Side by side with no room between them, and it has to go round them all.
#[test]
fn it_goes_round_a_row_of_people() {
    let row = |k: i32| somebody(3.0, 0.1 + 0.9 * f64::from(k), 0.0, 0.0);
    let (way, least, arrived) = drive::<2, f64>(&DynamicWindow::default(), &Open, (-1..=1).map(row).collect(), [7.0, 0.0], 20.0);
    println!("{least:.2} m apart, {:.2} m aside, arrived after {arrived:?} s", way.iter().map(|p| p.y.abs()).fold(0.0, f64::max));
    assert!(least >= 0.69 && arrived.is_some_and(|t| t < 16.0));
}

#[test]
fn it_stands_when_there_is_no_way_out() {
    let walls = CellMap::<2>::new(Grid { low: Point2::new(-1.0, -1.0), cell: 0.1, size: [20, 20] }, |p| p.coords.amax() > 0.45);
    let (way, ..) = drive::<2, f64>(&DynamicWindow::default(), &walls, vec![], [5.0, 0.0], 5.0);
    let far = way.iter().map(|p| p.norm()).fold(0.0, f64::max);
    println!("shut in, it moves {far:.3} m");
    assert!(far < 0.15);
}

#[test]
fn a_robot_that_can_slide_need_not_turn() {
    let window = DynamicWindow { sideways: 0.5, ..DynamicWindow::default() };
    let (_, least, arrived) = drive::<2, f64>(&window, &Open, vec![somebody(2.5, 0.0, 0.0, 0.0)], [5.0, 0.0], 14.0);
    println!("sliding: {least:.2} m apart, arrived after {arrived:?} s");
    assert!(least > 0.69 && arrived.is_some() );
}

#[test]
fn in_the_air_it_may_climb() {
    let window = DynamicWindow { up: 0.5, ..DynamicWindow::default() };
    let (way, least, arrived) = drive::<3, f64>(&window, &Open, vec![somebody(4.0, 0.0, -0.5, 0.0)], [6.0, 0.0, 0.0], 14.0);
    println!("flying: {least:.2} m apart, up to {:.2} m, arrived after {arrived:?} s", way.iter().map(|p| p.z).fold(0.0, f64::max));
    assert!(least > 0.69 && arrived.is_some());
}

/// How long one decision takes, with a scan of 360 points and ten people.
#[test]
#[ignore = "measures"]
fn how_long_it_takes() {
    let people: Vec<_> = (0..10).map(|k| somebody(1.0 + f64::from(k), f64::from(k % 5) - 2.0, 0.3, 0.2)).collect();
    let points: Vec<_> = (0..360).map(|k| f64::from(k).to_radians().sin_cos()).map(|(y, x)| Point2::new(3.0 * x, 3.0 * y)).collect();
    let robot = Moving { pose: Transform3::identity(), velocity: VelocityCommand { forward: 0.5, ..Default::default() }, radius: 0.3 };
    let (window, limits) = (DynamicWindow::default(), SpeedLimits::default());
    for (name, points, tracks) in [("nothing", &[][..], &[][..]), ("ten people", &[], &people), ("360 points", &points, &[]), ("both", &points, &people)] {
        let clock = std::time::Instant::now();
        for _ in 0..200 { std::hint::black_box(window.choose(&robot, &Point2::new(2.5, 0.0), &limits, &Sight { world: &Open, points, tracks }, DT)); }
        println!("{name}: {:.2} ms", clock.elapsed().as_secs_f64() * 5.0);
    }
}
