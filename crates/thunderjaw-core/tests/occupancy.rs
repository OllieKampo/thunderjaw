//! The questions about free space, on worlds whose answers are known.

use std::sync::Arc;
use thunderjaw_core::{CellState, Float, Occupancy, Point, Point2, Rng, Vector, Vector2};

/// A disc or a ball, by its middle and its radius.
type Disc<const D: usize, T> = (Point<T, D>, T);

/// A world of discs in the plane, or of balls in space. Its answers are
/// worked out from the equation of a circle. Those with a clearance of
/// their own are in [`Measured`].
#[derive(Clone)]
struct Discs<const D: usize, T: Float>(Vec<Disc<D, T>>);

impl<const D: usize, T: Float> Discs<D, T> {
    /// Forty of them within 20 m. Every other one is a thin post, a mere
    /// point or line.
    fn some(rng: &mut Rng) -> Self {
        let disc = |i| {
            let radius = match i % 2 {
                0 => 0.0,
                _ => 0.7 * rng.uniform::<f64>(),
            };
            (self::place(rng), T::lit(radius))
        };
        Self((0..40).map(disc).collect())
    }

    /// How near a segment comes to the edge of the nearest disc, as an
    /// `f64` has it. Below zero for one that goes into a disc.
    fn nearest(&self, from: &Point<T, D>, to: &Point<T, D>) -> f64 {
        let nearest = self.0.iter().map(|(middle, radius)| {
            let [from, to, middle] = [from, to, middle].map(|point| point.map(T::to_f64));
            let way = to - from;
            let share = match way.norm_squared() {
                0.0 => 0.0,
                squared => {
                    let share = (middle - from).dot(&way) / squared;
                    share.larger(0.0).smaller(1.0)
                }
            };
            (from + way * share - middle).norm() - radius.to_f64()
        });
        nearest.fold(f64::INFINITY, f64::smaller)
    }

    /// How far along a segment its first disc begins, from 0 to 1, and how
    /// deep the line of the segment goes into that disc.
    fn begins(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<(f64, f64)> {
        let begins = self.0.iter().filter_map(|(middle, radius)| {
            let [from, to, middle] = [from, to, middle].map(|point| point.map(T::to_f64));
            let (way, off) = (to - from, from - middle);
            let radius = radius.to_f64();
            // |off + share way|² = radius²
            let (a, half_b) = (way.norm_squared(), off.dot(&way));
            let c = off.norm_squared() - radius * radius;
            let root = (half_b * half_b - a * c).sqrt();
            let share = (-half_b - root) / a;
            let deep = radius - (c + radius * radius - half_b * half_b / a).sqrt();
            (0.0..=1.0).contains(&share).then_some((share, deep))
        });
        begins.min_by(|(one, _), (other, _)| one.total_cmp(other))
    }
}

/// Knows its free space and nothing else.
impl<const D: usize, T: Float> Occupancy<D, T> for Discs<D, T> {
    fn is_free(&self, point: &Point<T, D>) -> bool {
        self.nearest(point, point) > 0.0
    }
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool {
        self.nearest(from, to) > 0.0
    }
}

/// The same world, which also knows how far away the discs are.
struct Measured<'a, const D: usize, T: Float>(&'a Discs<D, T>);

impl<const D: usize, T: Float> Occupancy<D, T> for Measured<'_, D, T> {
    fn is_free(&self, point: &Point<T, D>) -> bool {
        self.0.is_free(point)
    }
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool {
        self.0.is_segment_free(from, to)
    }
    fn clearance(&self, point: &Point<T, D>) -> Option<T> {
        let far = |(middle, radius): &Disc<D, T>| (point - middle).norm() - *radius;
        let nearest = self.0.0.iter().map(far).fold(T::INFINITY, T::smaller);
        Some(nearest.larger(T::zero()))
    }
}

/// Any place in the world.
fn place<const D: usize, T: Float>(rng: &mut Rng) -> Point<T, D> {
    Point::from(Vector::from_fn(|_, _| T::lit(20.0 * rng.uniform::<f64>())))
}

/// A way of up to 4 m along each axis.
fn way<const D: usize, T: Float>(rng: &mut Rng) -> [Point<T, D>; 2] {
    let from = place(rng);
    let by = Vector::<T, D>::from_fn(|_, _| T::lit(8.0 * rng.uniform::<f64>() - 4.0));
    [from, from + by]
}

#[test]
fn a_map_that_knows_only_what_is_free_answers_everything() {
    fn check<const D: usize, T: Float>() {
        let mut rng = Rng::new(1);
        let (mut hits, mut starts) = (0, 0);
        for i in 0..800 {
            let world = Discs::<D, T>::some(&mut Rng::new(i / 20));
            let [from, mut to] = way(&mut rng);
            // Half of them go at a disc that has a width, and some way past it.
            if i % 2 == 0 {
                let (middle, _) = world.0[2 * rng.below(20) as usize + 1];
                to = middle + (middle - from) * T::lit(rng.uniform::<f64>());
            }
            let free = world.is_free(&from);
            let state = [CellState::Occupied, CellState::Free][usize::from(free)];
            assert_eq!(world.state(&from), state);
            assert_eq!(world.clearance(&from), None);
            assert_eq!(world.cost(&from), T::zero());

            let hit = world.first_hit(&from, &to);
            assert_eq!(hit.is_none(), world.is_segment_free(&from, &to));
            let Some(hit) = hit else { continue };
            if !free {
                assert_eq!(hit, from);
                starts += 1;
                continue;
            }
            let (share, deep) = world.begins(&from, &to).expect("it meets a disc");
            // Where a way only grazes a disc, the last digit of a place decides
            // where they meet.
            if deep < 0.001 {
                continue;
            }
            let [start, end, hit] = [from, to, hit].map(|point| point.map(T::to_f64));
            let long = (end - start).norm();
            let off = (hit - start.lerp(&end, share)).norm();
            let rounding = 1000.0 * T::default_epsilon().to_f64();
            assert!(off <= 1e-7 * long + rounding, "{off} m off on {long} m");
            hits += 1;
        }
        assert!(hits > 200 && starts > 0, "{hits} hits, {starts} starts");
    }
    check::<2, f32>();
    check::<2, f64>();
    check::<3, f32>();
    check::<3, f64>();
}

/// Asks whether robots can go along this many ways, and compares each answer
/// with the truth. Half of the robots pass within 2 mm of touching something.
/// Gives how many could go, and by what share of its radius the worst of
/// them overlapped an obstacle.
fn sweep<const D: usize, T: Float>(ways: u64) -> (u64, f64) {
    let mut rng = Rng::new(1);
    let (mut free, mut worst) = (0, 0.0);
    let mut discs = Discs::<D, T>::some(&mut rng);
    for i in 0..ways {
        if i % 100 == 0 {
            discs = Discs::some(&mut rng);
        }
        let [from, to] = way(&mut rng);
        let near = discs.nearest(&from, &to);
        let mut radius = 0.05 + 0.4 * rng.uniform::<f64>();
        if i % 2 == 0 && near > 0.01 && near < 0.6 {
            radius = near + 0.004 * (rng.uniform::<f64>() - 0.5);
        }
        let radius = T::lit(radius);
        let room = near - radius.to_f64();
        match Measured(&discs).is_sweep_free(&from, &to, radius) {
            true => {
                free += 1;
                worst = (-room / radius.to_f64()).larger(worst);
            }
            // The last digits of the clearance may take away as much.
            false => assert!(room <= 200.0 * T::default_epsilon().to_f64(), "{room} m"),
        }
    }
    (free, worst)
}

#[test]
fn a_robot_with_a_width_goes_only_where_it_fits() {
    let found = [
        sweep::<2, f32>(4000),
        sweep::<2, f64>(4000),
        sweep::<3, f32>(4000),
        sweep::<3, f64>(4000),
    ];
    for (free, worst) in found {
        assert!(free > 2000, "{free}");
        assert!(worst < 1.0 / 20_000.0, "1/{}", 1.0 / worst);
    }
}

#[test]
fn a_map_that_cannot_say_how_far_has_no_room_for_a_width() {
    let (from, to) = (Point2::new(0.0, 0.0), Point2::new(1.0, 0.0));
    let empty = Discs::<2, f64>(vec![]);
    assert!(empty.is_sweep_free(&from, &to, 0.0));
    assert!(!empty.is_sweep_free(&from, &to, 0.1));
    // It does say so here, and there is nothing around.
    assert!(Measured(&empty).is_sweep_free(&from, &to, 0.1));

    let post = Discs(vec![(Point2::new(0.5, 0.2), 0.0)]);
    let fits = |from, to, radius| Measured(&post).is_sweep_free(from, to, radius);
    assert!(fits(&from, &to, 0.199) && !fits(&from, &to, 0.201));
    // Standing still, and touching.
    assert!(fits(&from, &from, 0.5) && !fits(&from, &from, 0.6));
    assert!(fits(&to, &from, 0.0) && !fits(&to, &from, -0.0001));
    let (left, above) = (Point2::new(0.0, 0.2), Point2::new(0.5, 1.0));
    assert!(!fits(&left, &left, 0.5) && !fits(&above, &above, 0.8));

    // A robot 2 cm wide cannot step over a wire on a way of 100 km, where the
    // walk takes steps longer than itself.
    let far = Point2::new(100_000.0, 0.0);
    for at in 1..100 {
        let wire = Discs(vec![(Point2::new(f64::from(at) * 973.1, 0.0), 0.001)]);
        assert!(!Measured(&wire).is_sweep_free(&from, &far, 0.01));
    }
}

/// A world that calls every place free and far from everything, also one that
/// is none.
struct Endless;

impl<const D: usize, T: Float> Occupancy<D, T> for Endless {
    fn is_free(&self, _: &Point<T, D>) -> bool {
        true
    }
    fn is_segment_free(&self, _: &Point<T, D>, _: &Point<T, D>) -> bool {
        true
    }
    fn clearance(&self, _: &Point<T, D>) -> Option<T> {
        Some(T::lit(5.0))
    }
}

#[test]
fn a_way_that_is_none_is_never_free() {
    fn check<T: Float>() {
        let [zero, one, nan] = [0.0, 1.0, f64::NAN].map(T::lit);
        let here = Point2::new(zero, zero);
        assert!(Endless.is_sweep_free(&here, &Point2::new(one, one), one));
        assert_eq!(Endless.first_hit(&here, &Point2::new(one, one)), None);
        for bad in [nan, T::INFINITY, -T::INFINITY] {
            let there = Point2::new(one, bad);
            for (from, to) in [(here, there), (there, here), (there, there)] {
                assert!(!Endless.is_sweep_free(&from, &to, one));
                assert!(!Endless.is_sweep_free(&from, &to, zero));
                let hit = Endless.first_hit(&from, &to).expect("it is no way");
                assert_eq!(hit.x, from.x);
            }
            assert!(!Endless.is_sweep_free(&here, &here, bad));
        }
        assert!(!Endless.is_sweep_free(&here, &here, -one));
    }
    check::<f32>();
    check::<f64>();
}

/// Gives every question an answer that no other map gives it.
struct Odd;

impl<T: Float> Occupancy<2, T> for Odd {
    fn is_free(&self, point: &Point2<T>) -> bool {
        point.x > T::zero()
    }
    fn is_segment_free(&self, from: &Point2<T>, to: &Point2<T>) -> bool {
        from.x > to.x
    }
    fn state(&self, _: &Point2<T>) -> CellState {
        CellState::Unknown
    }
    fn clearance(&self, point: &Point2<T>) -> Option<T> {
        Some(point.x + T::lit(7.0))
    }
    fn is_sweep_free(&self, from: &Point2<T>, to: &Point2<T>, radius: T) -> bool {
        radius > to.x - from.x
    }
    fn first_hit(&self, from: &Point2<T>, to: &Point2<T>) -> Option<Point2<T>> {
        Some(from + (to - from) * T::lit(3.0))
    }
    fn cost(&self, point: &Point2<T>) -> T {
        point.y
    }
}

/// Forgets to pass on all that it can forget.
struct Forgetful<W>(W);

impl<T: Float, W: Occupancy<2, T>> Occupancy<2, T> for Forgetful<W> {
    fn is_free(&self, point: &Point2<T>) -> bool {
        self.0.is_free(point)
    }
    fn is_segment_free(&self, from: &Point2<T>, to: &Point2<T>) -> bool {
        self.0.is_segment_free(from, to)
    }
}

/// What a map says to all seven questions, one line for each.
fn answers<T: Float>(map: impl Occupancy<2, T>) -> [String; 7] {
    let [one, two, four] = [1.0, 2.0, 4.0].map(T::lit);
    let (from, to) = (Point2::new(one, two), Point2::new(two, four));
    let back = Point2::from(Vector2::zeros());
    [
        format!("{}, {}", map.is_free(&from), map.is_free(&back)),
        format!(
            "{}, {}",
            map.is_segment_free(&from, &to),
            map.is_segment_free(&from, &back)
        ),
        format!("{:?}", map.state(&from)),
        format!("{:?}", map.clearance(&from)),
        format!(
            "{}, {}",
            map.is_sweep_free(&from, &to, two),
            map.is_sweep_free(&from, &to, one)
        ),
        format!("{:?}", map.first_hit(&from, &to)),
        format!("{:?}", map.cost(&from)),
    ]
}

#[test]
fn a_pointer_to_a_map_answers_as_the_map_does() {
    fn check<T: Float>() {
        let own = answers::<T>(Odd);
        assert_eq!(own[..2], ["true, false", "false, true"]);
        assert_eq!(own[2..5], ["Unknown", "Some(8.0)", "true, false"]);
        assert_eq!(own[5..], ["Some([4.0, 8.0])", "2.0"]);
        // Each answer differs from the one for every map, so a pointer that
        // forgets a question is found out.
        let forgotten = answers::<T>(Forgetful(Odd));
        assert_eq!(forgotten[..2], own[..2]);
        for (forgotten, own) in forgotten[2..].iter().zip(&own[2..]) {
            assert_ne!(forgotten, own);
        }

        assert_eq!(answers::<T>(&Odd), own);
        assert_eq!(answers::<T>(&&Odd), own);
        assert_eq!(answers::<T>(Box::new(Odd)), own);
        assert_eq!(answers::<T>(Arc::new(Odd)), own);
        // As the planners take a world.
        let world: &dyn Occupancy<2, T> = &Odd;
        assert_eq!(answers(world), own);
        let world: Box<dyn Occupancy<2, T> + Send + Sync> = Box::new(Odd);
        assert_eq!(answers(world), own);
        let world: Arc<dyn Occupancy<2, T> + Send + Sync> = Arc::new(Odd);
        assert_eq!(answers(world), own);
    }
    check::<f32>();
    check::<f64>();
}
