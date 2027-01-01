//! How robots on wheels move, held against paths in closed form.

mod common;

use common::between;
use std::f64::consts::PI;
use thunderjaw_core::nalgebra::ComplexField;
use thunderjaw_core::{
    Action, Duration, Float, Rng, Solid, Transform2, Twist3, Vector2, VelocityCommand,
};
use thunderjaw_sim::{Ackermann, DiffDrive, Drive, Error, Kinematic, Limits, Omni, Robot, World};

fn order<T: Float>(forward: f64, sideways: f64, turn: f64) -> Action<T> {
    Action::Velocity(velocity(forward, sideways, turn))
}

fn velocity<T: Float>(forward: f64, sideways: f64, turn: f64) -> VelocityCommand<T> {
    VelocityCommand {
        forward: T::lit(forward),
        sideways: T::lit(sideways),
        up: T::zero(),
        turn: T::lit(turn),
    }
}

/// A robot with this drive that stands at the origin.
fn at_origin<D: Drive<T>, T: Float>(drive: D) -> Kinematic<D, T> {
    let side = T::lit(0.4);
    let body = Solid::block([side, side, side], T::zero(), T::zero(), T::zero());
    Kinematic::new(drive, body, Transform2::identity()).expect("it makes sense")
}

/// Moves a robot by so many steps through an empty world.
fn run<D: Drive<T>, T: Float>(robot: &mut Kinematic<D, T>, steps: usize, step: Duration) {
    let (world, mut touches) = (World::new(), Vec::new());
    for _ in 0..steps {
        let moved = robot.advance(&world, step, &mut touches);
        moved.expect("nothing is wrong");
    }
    assert!(touches.is_empty());
}

/// Where a robot is after some seconds at a steady velocity: on a circle,
/// whose centre is as far to its left as it goes for each radian.
fn on_the_arc(from: &Transform2<f64>, [ahead, left, turn]: [f64; 3], seconds: f64) -> Vector2<f64> {
    let (sin, cos) = ComplexField::sin_cos(turn * seconds);
    let (along, across) = (sin / turn, (1.0 - cos) / turn);
    let gone = Vector2::new(ahead * along - left * across, ahead * across + left * along);
    let (sin, cos) = ComplexField::sin_cos(from.angle);
    from.translation + Vector2::new(gone.x * cos - gone.y * sin, gone.x * sin + gone.y * cos)
}

fn stays_on_its_path<D: Drive<T>, T: Float>(drive: impl Fn() -> D, sideways: f64, seconds: i64) {
    let steady = [0.5, sideways, 0.25];
    let off = match T::BITS {
        24 => 1e-3,
        _ => 1e-9,
    };
    for millis in [1, 2, 10] {
        let (mut robot, step) = (at_origin::<D, T>(drive()), Duration::from_millis(millis));
        let asked = order(steady[0], steady[1], steady[2]);
        robot.command(&asked).expect("it can do so");
        // Until it is as fast as it was told to be.
        run(&mut robot, 2000 / millis as usize, step);
        let twist = robot.state().twist.cast::<f64>();
        let found = [twist.linear.x, twist.linear.y, twist.angular.z];
        for (found, steady) in found.into_iter().zip(steady) {
            assert!((found - steady).abs() < 1e-7, "{found} and {steady}");
        }

        let from = robot.state().pose.cast().to_planar();
        for second in 1..=seconds {
            run(&mut robot, 1000 / millis as usize, step);
            let place = robot.state().pose.cast::<f64>().translation;
            let far = (place.xy() - on_the_arc(&from, found, second as f64)).norm();
            assert!(far < off, "{far} m off after {second} s at {millis} ms");
            assert_eq!(place.z, 0.0);
        }
    }
}

fn all_stay_on_their_path<T: Float>(seconds: i64) {
    stays_on_its_path::<_, T>(DiffDrive::default, 0.0, seconds);
    stays_on_its_path::<_, T>(Ackermann::default, 0.0, seconds);
    stays_on_its_path::<_, T>(Omni::default, 0.3, seconds);
}

#[test]
fn a_steady_order_leads_along_an_arc() {
    all_stay_on_their_path::<f64>(10);
    all_stay_on_their_path::<f32>(10);
}

#[test]
#[ignore = "takes a minute without optimisation: run it with --release"]
fn a_steady_order_leads_along_an_arc_for_ten_minutes() {
    all_stay_on_their_path::<f64>(600);
    all_stay_on_their_path::<f32>(600);
}

#[test]
fn it_speeds_up_and_brakes_as_its_limits_say() {
    let limits = Limits {
        speed: 2.0,
        acceleration: 0.5,
        turn: 2.0,
        turn_acceleration: 1.0,
    };
    let drive = Omni { limits };
    let (mut robot, step) = (at_origin::<_, f64>(drive), Duration::from_millis(10));
    robot.command(&order(0.6, 0.8, 0.0)).expect("it can do so");
    for i in 1..=300 {
        run(&mut robot, 1, step);
        let state = robot.state();
        // 1 m/s is reached after 2 s.
        let speed = (0.005 * f64::from(i)).smaller(1.0);
        assert!((state.velocity().norm() - speed).abs() < 1e-12, "{i}");
        let gains = if i <= 200 { 0.5 } else { 0.0 };
        assert!((state.acceleration.norm() - gains).abs() < 1e-9, "{i}");
    }
    // The steps of the first 2 s add up to n (n + 1) / 2.
    let place = robot.state().pose.translation.norm();
    assert!((place - (0.005 * 0.01 * 20_100.0 + 1.0)).abs() < 1e-12);

    robot.command(&Action::Stop).expect("it can do so");
    run(&mut robot, 199, step);
    assert!(robot.state().velocity().norm() > 4e-3);
    run(&mut robot, 1, step);
    assert_eq!(robot.state().twist, Twist3::zero());
    // Then it stands still, to the last bit.
    let stands = *robot.state();
    run(&mut robot, 1, step);
    assert_eq!(robot.state().pose, stands.pose);
    assert_eq!(robot.state().acceleration.norm(), 0.0);
}

#[test]
fn the_acceleration_points_into_the_curve() {
    let mut robot = at_origin::<_, f64>(DiffDrive::default());
    robot.command(&order(0.6, 0.0, 0.5)).expect("it can do so");
    run(&mut robot, 2000, Duration::from_millis(1));
    let state = robot.state();
    // To its left, by the speed times the turn. One step later it has turned
    // by half a thousandth more.
    let inside = state.pose.direction_to_child(state.acceleration);
    assert!((inside.y - 0.3).abs() < 1e-3 && inside.x.abs() < 1e-3);
}

/// Three numbers of an order, often far beyond what a robot can do, and now
/// and then zero.
fn some_order(rng: &mut Rng) -> [f64; 3] {
    [0; 3].map(|_| match rng.below(6) {
        0 => 0.0,
        1 => between(rng, -1000.0, 1000.0),
        _ => between(rng, -4.0, 4.0),
    })
}

fn some_limits<T: Float>(rng: &mut Rng) -> Limits<T> {
    let mut some = |low, high| T::lit(between(rng, low, high));
    Limits {
        speed: some(0.1, 3.0),
        acceleration: some(0.2, 9.0),
        turn: some(0.1, 4.0),
        turn_acceleration: some(0.2, 20.0),
    }
}

/// By what share a number may be off, for the rounding of its type.
fn slack<T: Float>() -> f64 {
    match T::BITS {
        24 => 1e-5,
        _ => 1e-13,
    }
}

/// How long each step of the next tests is, in seconds.
const STEP: f64 = 0.25;

/// Gives a drive ten random orders, one after the other, each until the
/// velocity stays as it is. Looks at the velocity before and after each step,
/// and at what each order led to.
fn obey<D: Drive<T>, T: Float>(
    drive: &D,
    rng: &mut Rng,
    can_go_sideways: bool,
    look: impl Fn(&Twist3<f64>, &Twist3<f64>),
    settled: impl Fn(&Twist3<f64>, [f64; 3]),
) {
    drive.validate().expect("the settings make sense");
    let (mut remembered, mut now) = (D::State::default(), Twist3::zero());
    for _ in 0..10 {
        let mut asked = some_order(rng);
        if !can_go_sideways {
            asked[1] = 0.0;
        }
        let order = velocity(asked[0], asked[1], asked[2]);
        drive.check(&order).expect("it can do so");
        let mut steps = 0;
        loop {
            let next = drive.twist(&mut remembered, &order, &now, T::lit(STEP));
            let next = next.expect("it makes sense");
            look(&now.cast(), &next.cast());
            if next == now {
                break;
            }
            (now, steps) = (next, steps + 1);
            assert!(
                steps < 1000,
                "{drive_name} at {asked:?}",
                drive_name = D::NAME
            );
        }
        settled(&now.cast(), asked);
    }
}

/// Whether a velocity is a share of what was asked, in all three numbers, and
/// so leads along the same curve.
fn is_a_share(found: &Twist3<f64>, asked: [f64; 3], slack: f64) -> bool {
    let found = [found.linear.x, found.linear.y, found.angular.z];
    let length = |numbers: &[f64; 3]| numbers.iter().map(|n| n * n).sum::<f64>().sqrt();
    let (long, asked_long) = (length(&found), length(&asked));
    if asked_long == 0.0 {
        return long == 0.0;
    }
    let same_way = found
        .iter()
        .zip(asked)
        .all(|(found, asked)| (found / long - asked / asked_long).abs() < slack);
    same_way && long <= asked_long * (1.0 + slack)
}

fn keep_to_their_limits<T: Float>(orders: usize) {
    let mut rng = Rng::new(9).named("limits");
    let slack = slack::<T>();
    let within = |found: f64, limit: f64| found <= limit * (1.0 + slack) + slack;
    for _ in 0..orders / 10 {
        let limits = some_limits::<T>(&mut rng);
        let wheel_base = T::lit(between(&mut rng, 0.1, 1.0));
        let [speed, acceleration, turn, turn_acceleration] = [
            limits.speed,
            limits.acceleration,
            limits.turn,
            limits.turn_acceleration,
        ]
        .map(T::to_f64);
        let changes_slowly = |now: &Twist3<f64>, next: &Twist3<f64>| {
            let faster = (next.linear - now.linear).norm();
            assert!(within(faster, acceleration * STEP), "{now:?} {next:?}");
            let turned = (next.angular - now.angular).norm();
            assert!(within(turned, turn_acceleration * STEP), "{now:?} {next:?}");
        };
        // Each limit that holds a robot back is reached.
        let reaches = |found: f64, limit: f64| (found / limit - 1.0).abs() < slack;

        let half = wheel_base.to_f64() * 0.5;
        let wheel = |twist: &Twist3<f64>| twist.linear.x.abs() + twist.angular.z.abs() * half;
        obey(
            &DiffDrive { wheel_base, limits },
            &mut rng,
            false,
            |now, next| {
                assert!(within(wheel(next), speed), "{next:?} by {limits:?}");
                assert!(within(next.angular.z.abs(), turn), "{next:?} by {limits:?}");
                changes_slowly(now, next);
            },
            |end, asked| {
                assert!(is_a_share(end, asked, slack), "{end:?} of {asked:?}");
                let is_slow = wheel(end) < (asked[0].abs() + asked[2].abs() * half) * (1.0 - slack);
                let at_limit = reaches(wheel(end), speed) || reaches(end.angular.z.abs(), turn);
                assert!(!is_slow || at_limit, "{end:?} of {asked:?}");
            },
        );
        obey(
            &Omni { limits },
            &mut rng,
            true,
            |now, next| {
                assert!(within(next.linear.norm(), speed), "{next:?} by {limits:?}");
                assert!(within(next.angular.z.abs(), turn), "{next:?} by {limits:?}");
                changes_slowly(now, next);
            },
            |end, asked| {
                assert!(is_a_share(end, asked, slack), "{end:?} of {asked:?}");
                let is_slow = end.angular.z.abs() < asked[2].abs() * (1.0 - slack);
                let at_limit =
                    reaches(end.linear.norm(), speed) || reaches(end.angular.z.abs(), turn);
                assert!(!is_slow || at_limit, "{end:?} of {asked:?}");
            },
        );
    }
}

#[test]
fn what_is_too_fast_is_slowed_as_a_whole() {
    keep_to_their_limits::<f64>(10_000);
    keep_to_their_limits::<f32>(10_000);
}

/// Gives a robot one order, and looks at the velocity that it ends up with.
fn ends_at<D: Drive<T>, T: Float>(drive: &D, [forward, sideways, turn]: [T; 3], wanted: [f64; 3]) {
    let order = VelocityCommand {
        forward,
        sideways,
        up: T::zero(),
        turn,
    };
    let (mut remembered, mut now) = (D::State::default(), Twist3::zero());
    for _ in 0..100 {
        let next = drive.twist(&mut remembered, &order, &now, T::one());
        now = next.expect("it makes sense");
    }
    let [forward, sideways, turn] = wanted;
    let wanted = Twist3::planar(forward, sideways, turn).to_vector();
    let off = (now.cast::<f64>().to_vector() - wanted).norm();
    assert!(off < 1e-5, "{} with {order:?}: {now:?}", D::NAME);
}

fn obey_the_wildest_orders<T: Float>() {
    let limits = Limits {
        speed: T::lit(2.0),
        turn: T::lit(4.0),
        ..Limits::default()
    };
    let wheel_base = T::lit(0.5);
    let (wheels, omni) = (DiffDrive { wheel_base, limits }, Omni { limits });
    let car = Ackermann::<T>::default();
    let speed = car.speed.to_f64();
    let (zero, largest) = (T::zero(), T::max_value().expect("it has one"));
    for huge in [T::lit(1e19), T::lit(1e30), largest] {
        // The faster wheel reaches 2 m/s.
        ends_at(&wheels, [huge, zero, zero], [2.0, 0.0, 0.0]);
        ends_at(&wheels, [-huge, zero, huge], [-1.6, 0.0, 1.6]);
        ends_at(&wheels, [zero, zero, huge], [0.0, 0.0, 4.0]);
        let wheel_base = T::lit(4.0);
        let wide = DiffDrive { wheel_base, limits };
        ends_at(&wide, [zero, zero, huge], [0.0, 0.0, 1.0]);
        // The speed in both directions together does, or the turn.
        let (half, most) = (huge * T::lit(0.5), huge * T::lit(0.75));
        ends_at(&omni, [huge, zero, zero], [2.0, 0.0, 0.0]);
        ends_at(&omni, [zero, -huge, zero], [0.0, -2.0, 0.0]);
        ends_at(&omni, [most, huge, half], [1.2, 1.6, 0.8]);
        ends_at(&omni, [half, zero, -huge], [2.0, 0.0, -4.0]);
        ends_at(&car, [huge, zero, zero], [speed, 0.0, 0.0]);
    }
}

#[test]
fn an_order_of_any_size_is_obeyed() {
    obey_the_wildest_orders::<f64>();
    obey_the_wildest_orders::<f32>();
}

/// The nearest number that is no further from zero than this.
fn within_either(number: f64, most: f64) -> f64 {
    number.smaller(most).larger(-most)
}

fn cars_keep_to_their_limits<T: Float>(orders: usize) {
    let mut rng = Rng::new(10).named("cars");
    let slack = slack::<T>();
    let within = |found: f64, limit: f64| found <= limit * (1.0 + slack) + slack;
    let mut tightest = std::cell::Cell::new(0);
    for _ in 0..orders / 10 {
        let [wheel_base, max_steer, steer_rate] =
            [(0.2, 3.0), (0.1, 1.2), (0.1, 3.0)].map(|(low, high)| between(&mut rng, low, high));
        let [speed, acceleration] =
            [(0.1, 3.0), (0.2, 9.0)].map(|(low, high)| between(&mut rng, low, high));
        let car = Ackermann {
            wheel_base: T::lit(wheel_base),
            max_steer: T::lit(max_steer),
            steer_rate: T::lit(steer_rate),
            speed: T::lit(speed),
            acceleration: T::lit(acceleration),
        };
        // How far a radian takes it, where it turns as tightly as it can.
        let radius = wheel_base / ComplexField::tan(max_steer);
        obey(
            &car,
            &mut rng,
            false,
            |now, next| {
                let ahead = next.linear.x;
                assert!(within(ahead.abs(), speed), "{next:?} by {car:?}");
                let faster = (ahead - now.linear.x).abs();
                assert!(within(faster, acceleration * STEP), "{now:?} {next:?}");
                let turn = next.angular.z.abs() * radius;
                assert!(within(turn, ahead.abs() * (1.0 + slack)), "{next:?}");
            },
            |end, asked| {
                let ahead = within_either(asked[0], speed);
                assert!((end.linear.x - ahead).abs() < slack * 10.0, "{end:?}");
                if ahead == 0.0 {
                    assert_eq!(*end, Twist3::zero(), "{asked:?}");
                    return;
                }
                // The turn for each metre, as asked or as tight as it can be.
                let curve = within_either(asked[2] / asked[0], 1.0 / radius);
                let found = end.angular.z / end.linear.x;
                let close = (found - curve).abs() < 10.0 * slack / radius;
                assert!(close, "{found} and {curve} for {asked:?} by {car:?}");
                if (curve * radius).abs() == 1.0 {
                    tightest.set(tightest.get() + 1);
                }
            },
        );
    }
    let tightest = *tightest.get_mut();
    assert!(
        tightest * 5 > orders && tightest * 5 < 4 * orders,
        "{tightest}"
    );
}

#[test]
fn a_car_keeps_to_the_curve_or_takes_its_tightest_turn() {
    cars_keep_to_their_limits::<f64>(10_000);
    cars_keep_to_their_limits::<f32>(10_000);
}

#[test]
fn a_car_steers_at_its_own_pace_and_only_while_it_is_to_drive() {
    let drive = Ackermann {
        wheel_base: 1.0,
        max_steer: 0.5,
        steer_rate: 0.1,
        speed: 2.0,
        acceleration: 10.0,
    };
    let (mut car, second) = (at_origin::<_, f64>(drive), Duration::from_secs(1.0));
    // Told to turn on the spot, it can do nothing.
    car.command(&order(0.0, 0.0, 1.0)).expect("it is an order");
    run(&mut car, 3, second);
    assert_eq!(
        (car.remembered()[0], car.state().twist),
        (0.0, Twist3::zero())
    );

    // A tenth of a radian for each second, up to the half.
    car.command(&order(1.0, 0.0, 9.0)).expect("it can do so");
    for seconds in 1..=7 {
        run(&mut car, 1, second);
        let angle = (0.1 * f64::from(seconds)).smaller(0.5);
        assert!((car.remembered()[0] - angle).abs() < 1e-12);
        let turn = car.state().twist.angular.z;
        assert!((turn - ComplexField::tan(angle)).abs() < 1e-12);
    }
    // It stands, and its wheels still point to the left.
    car.command(&Action::Stop).expect("it can do so");
    run(&mut car, 5, second);
    assert_eq!(
        (car.remembered()[0], car.state().twist),
        (0.5, Twist3::zero())
    );

    // Backwards, the wheels point to the right for a turn to the left.
    car.command(&order(-1.0, 0.0, 0.3)).expect("it can do so");
    run(&mut car, 20, second);
    let twist = car.state().twist;
    assert!(car.remembered()[0] < 0.0);
    assert!(twist.linear.x == -1.0 && (twist.angular.z - 0.3).abs() < 1e-12);
}

#[test]
fn a_robot_starts_where_and_as_it_is_put() {
    let start = Transform2::new(PI / 2.0, 3.0, -1.0);
    let body = Solid::block([0.4, 0.3, 0.2], 0.1, 0.0, 0.0);
    let mut robot = Kinematic::new(Omni::<f64>::default(), body, start).expect("it makes sense");
    assert_eq!(robot.body(), [body]);
    assert_eq!(robot.state().pose, start.to_spatial(0.0));
    assert_eq!(robot.state().velocity().norm(), 0.0);
    // Without an order it stays.
    run(&mut robot, 10, Duration::from_millis(10));
    assert_eq!(robot.state().pose, start.to_spatial(0.0));
    // Ahead is along y here, and left is against x.
    robot.command(&order(0.1, 0.05, 0.0)).expect("it can do so");
    run(&mut robot, 100, Duration::from_millis(10));
    let velocity = robot.state().velocity();
    assert!((velocity.xy() - Vector2::new(-0.05, 0.1)).norm() < 1e-12);
    assert_eq!(robot.drive().limits, Limits::default());
}

#[test]
fn an_order_that_a_robot_cannot_obey_leaves_it_with_the_last_one() {
    fn refuses<D: Drive<f64>>(drive: D, orders: &[(Action, &str)]) {
        let mut robot = at_origin::<_, f64>(drive);
        robot.command(&order(0.5, 0.0, 0.0)).expect("it can do so");
        for (order, text) in orders {
            assert_eq!(robot.check(order).expect_err(text).to_string(), *text);
            assert_eq!(robot.command(order).expect_err(text).to_string(), *text);
        }
        run(&mut robot, 1000, Duration::from_millis(1));
        assert_eq!(robot.state().twist, Twist3::planar(0.5, 0.0, 0.0));
    }
    let up = Action::Velocity(VelocityCommand {
        up: 0.1,
        ..VelocityCommand::default()
    });
    let nan = (
        order(0.5, 0.0, f64::NAN),
        "number 1 of `turn` is NaN, and must be finite",
    );
    let sideways = order(0.5, -0.1, 0.0);
    refuses(
        DiffDrive::default(),
        &[
            (up, "a robot on two wheels cannot go up or down"),
            (sideways, "a robot on two wheels cannot go sideways"),
            nan,
        ],
    );
    refuses(
        Ackermann::default(),
        &[
            (up, "a car cannot go up or down"),
            (sideways, "a car cannot go sideways"),
            nan,
        ],
    );
    refuses(
        Omni::default(),
        &[(up, "an omnidirectional robot cannot go up or down"), nan],
    );
}

#[test]
fn settings_that_make_no_sense_are_refused() {
    /// A setting by its name, and where it is.
    type Setting<D> = (&'static str, fn(&mut D) -> &mut f64);

    fn refusal<D: Drive<f64>>(drive: D) -> String {
        let body = Solid::block([0.4, 0.3, 0.2], 0.0, 0.0, 0.0);
        let refused = Kinematic::new(drive, body, Transform2::identity());
        refused.err().expect("it makes no sense").to_string()
    }
    for (value, text) in [
        (0.0, "is 0, and must be above zero"),
        (-1.0, "is -1, and must be above zero"),
        (f64::NAN, "is NaN, and must be finite"),
        (f64::INFINITY, "is inf, and must be finite"),
    ] {
        let limits: [Setting<Limits>; 4] = [
            ("speed", |limits| &mut limits.speed),
            ("acceleration", |limits| &mut limits.acceleration),
            ("turn", |limits| &mut limits.turn),
            ("turn_acceleration", |limits| &mut limits.turn_acceleration),
        ];
        for (name, setting) in limits {
            let (mut wheels, mut omni) = (DiffDrive::default(), Omni::default());
            *setting(&mut wheels.limits) = value;
            *setting(&mut omni.limits) = value;
            let text = format!("number 1 of `{name}` {text}");
            assert_eq!(refusal(wheels), text);
            assert_eq!(refusal(omni), text);
        }
        let wheels = DiffDrive {
            wheel_base: value,
            ..DiffDrive::default()
        };
        assert_eq!(refusal(wheels), format!("number 1 of `wheel_base` {text}"));
        let car: [Setting<Ackermann>; 5] = [
            ("wheel_base", |car| &mut car.wheel_base),
            ("max_steer", |car| &mut car.max_steer),
            ("steer_rate", |car| &mut car.steer_rate),
            ("speed", |car| &mut car.speed),
            ("acceleration", |car| &mut car.acceleration),
        ];
        for (name, setting) in car {
            let mut drive = Ackermann::default();
            *setting(&mut drive) = value;
            assert_eq!(refusal(drive), format!("number 1 of `{name}` {text}"));
        }
    }
    // The nearest f32 to a quarter turn is a little more than one.
    let wide = Ackermann {
        max_steer: std::f32::consts::FRAC_PI_2,
        ..Ackermann::default()
    };
    let text = wide.validate().expect_err("it is too far").to_string();
    assert!(text.ends_with("must be less than a quarter turn"), "{text}");

    let (drive, flat) = (
        Omni::<f64>::default(),
        Solid::block([0.4, 0.0, 0.2], 0.0, 0.0, 0.0),
    );
    let refused = Kinematic::new(drive, flat, Transform2::identity()).err();
    assert!(matches!(refused, Some(Error::Core(_))));
    let (body, nowhere) = (
        at_origin(drive).body()[0],
        Transform2::new(0.0, f64::NAN, 0.0),
    );
    let refused = Kinematic::new(drive, body, nowhere).err();
    let text = refused.expect("it is nowhere").to_string();
    assert_eq!(text, "number 1 of `start` is NaN, and must be finite");
}
