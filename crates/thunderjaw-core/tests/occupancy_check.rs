//! The test kit for maps, on worlds that are sound and on worlds with one
//! thing wrong.

use std::cell::RefCell;
use thunderjaw_core::{
    CellState, Float, Occupancy, OccupancyCheck, OccupancyRule, Point, Point2, Rng, Vector2,
};

/// A disc or a ball, by its middle and its radius.
type Disc<const D: usize, T> = ([T; D], T);

/// Discs in the plane or balls in space, each by its middle and its radius,
/// in a square or a cube with a corner at the origin. Every other one is a
/// post without a width.
///
/// It works in plain numbers, for in a debug build that is much faster.
struct Discs<const D: usize, T: Float> {
    size: f64,
    discs: Vec<Disc<D, T>>,
}

impl<const D: usize, T: Float> Discs<D, T> {
    fn some(seed: u64, count: usize, size: f64) -> Self {
        let mut rng = Rng::new(seed);
        let disc = |i| {
            let radius = match i % 2 {
                0 => 0.0,
                _ => 0.7 * rng.uniform::<f64>(),
            };
            let middle = [(); D].map(|()| T::lit(size * rng.uniform::<f64>()));
            (middle, T::lit(radius))
        };
        let discs = (0..count).map(disc).collect();
        Self { size, discs }
    }

    /// The discs that have a width.
    fn wide(&self) -> Self {
        let wide = self.discs.iter().filter(|(_, radius)| *radius > T::zero());
        Self {
            size: self.size,
            discs: wide.copied().collect(),
        }
    }

    /// How near a way comes to the edge of a disc. Below zero for one that
    /// goes into it.
    fn near(&self, from: &Point<T, D>, to: &Point<T, D>) -> T {
        let zero = T::zero();
        let [from, to]: [[T; D]; 2] = [(*from).into(), (*to).into()];
        let mut nearest = T::INFINITY;
        for (middle, radius) in &self.discs {
            let (mut dot, mut long) = (zero, zero);
            for i in 0..D {
                let along = to[i] - from[i];
                dot += (middle[i] - from[i]) * along;
                long += along * along;
            }
            let share = match long > zero {
                true => (dot / long).larger(zero).smaller(T::one()),
                false => zero,
            };
            let mut squared = zero;
            for i in 0..D {
                let off = from[i] + (to[i] - from[i]) * share - middle[i];
                squared += off * off;
            }
            nearest = nearest.smaller(squared.sqrt() - *radius);
        }
        nearest
    }

    fn check(&self, seed: u64, tries: usize) -> OccupancyCheck<D, T> {
        let high = Point::from([T::lit(self.size); D]);
        OccupancyCheck {
            seed,
            tries,
            ..OccupancyCheck::new(Point::origin(), high)
        }
    }
}

fn is_finite<const D: usize, T: Float>(place: &Point<T, D>) -> bool {
    place.iter().all(|number| number.is_finite())
}

/// Knows what is free and nothing else.
impl<const D: usize, T: Float> Occupancy<D, T> for Discs<D, T> {
    fn is_free(&self, point: &Point<T, D>) -> bool {
        is_finite(point) && self.near(point, point) > T::zero()
    }
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool {
        is_finite(from) && is_finite(to) && self.near(from, to) > T::zero()
    }
}

/// What is wrong with a map. Most of these somebody has got wrong before.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Fault {
    None,
    NanIsFree,
    InfinityIsFree,
    StateOfNanIsFree,
    ClearanceOfNanHasNoEnd,
    HitOnAWayFromNanIsNone,
    SweepToNanIsFree,
    StateIsAlwaysOccupied,
    CostBelowZero,
    CostWithoutEnd,
    WayOfNoLengthRefused,
    WayByItsEnds,
    WayBySamples,
    WayStopsShort,
    WayKeepsAway,
    WayByItsBox,
    WayOutOfADiscIsFree,
    WayToNanIsFree,
    ClearanceIsSigned,
    ClearanceFromInside,
    ClearanceToTheMiddle,
    ClearanceIsNan,
    ClearanceWithoutPosts,
    ClearanceTooLargeBy1Percent,
    ClearanceTooLargeBy5Percent,
    ClearanceTooLargeBy1Centimetre,
    HitForgotten,
    HitIsTheLast,
    HitTooEarly,
    HitBesideTheWay,
    HitFromTheOrigin,
    HitAtTheEndIfTheStartIsBlocked,
    RadiusBelowZeroFits,
    RadiusOfNanFits,
    RadiusWithoutEndFits,
    NoWidthRefused,
    NoWidthGoesThrough,
    WidthForgotten,
    WidthOnlyAtTheEnds,
    WidthTooSmallBy3Percent,
    DiameterForRadius,
}

impl Fault {
    fn is_in_the_first_two(self) -> bool {
        use Fault::*;
        matches!(
            self,
            NanIsFree
                | InfinityIsFree
                | WayOfNoLengthRefused
                | WayByItsEnds
                | WayBySamples
                | WayStopsShort
                | WayKeepsAway
                | WayOutOfADiscIsFree
                | WayToNanIsFree
        )
    }
}

/// Every fault, and the rule that it breaks.
const FAULTS: [(Fault, OccupancyRule); 40] = [
    (Fault::NanIsFree, OccupancyRule::NotFinite),
    (Fault::InfinityIsFree, OccupancyRule::NotFinite),
    (Fault::StateOfNanIsFree, OccupancyRule::NotFinite),
    (Fault::ClearanceOfNanHasNoEnd, OccupancyRule::NotFinite),
    (Fault::HitOnAWayFromNanIsNone, OccupancyRule::NotFinite),
    (Fault::SweepToNanIsFree, OccupancyRule::NotFinite),
    (Fault::StateIsAlwaysOccupied, OccupancyRule::State),
    (Fault::CostBelowZero, OccupancyRule::Cost),
    (Fault::CostWithoutEnd, OccupancyRule::Cost),
    (Fault::WayOfNoLengthRefused, OccupancyRule::NoLength),
    (Fault::WayByItsEnds, OccupancyRule::Way),
    (Fault::WayBySamples, OccupancyRule::Way),
    (Fault::WayStopsShort, OccupancyRule::WayBack),
    (Fault::WayKeepsAway, OccupancyRule::NoLength),
    (Fault::WayByItsBox, OccupancyRule::Room),
    (Fault::WayOutOfADiscIsFree, OccupancyRule::Way),
    (Fault::WayToNanIsFree, OccupancyRule::NotFinite),
    (Fault::ClearanceIsSigned, OccupancyRule::Clearance),
    (Fault::ClearanceFromInside, OccupancyRule::ClearanceInside),
    (
        Fault::ClearanceToTheMiddle,
        OccupancyRule::ClearanceTooLarge,
    ),
    (Fault::ClearanceIsNan, OccupancyRule::Clearance),
    (Fault::ClearanceWithoutPosts, OccupancyRule::Room),
    (
        Fault::ClearanceTooLargeBy1Percent,
        OccupancyRule::ClearanceTooLarge,
    ),
    (
        Fault::ClearanceTooLargeBy5Percent,
        OccupancyRule::ClearanceTooLarge,
    ),
    (
        Fault::ClearanceTooLargeBy1Centimetre,
        OccupancyRule::ClearanceTooLarge,
    ),
    (Fault::HitForgotten, OccupancyRule::Hit),
    (Fault::HitIsTheLast, OccupancyRule::HitPlace),
    (Fault::HitTooEarly, OccupancyRule::HitPlace),
    (Fault::HitBesideTheWay, OccupancyRule::HitPlace),
    (Fault::HitFromTheOrigin, OccupancyRule::HitPlace),
    (
        Fault::HitAtTheEndIfTheStartIsBlocked,
        OccupancyRule::HitPlace,
    ),
    (Fault::RadiusBelowZeroFits, OccupancyRule::Radius),
    (Fault::RadiusOfNanFits, OccupancyRule::Radius),
    (Fault::RadiusWithoutEndFits, OccupancyRule::Radius),
    (Fault::NoWidthRefused, OccupancyRule::NoWidth),
    (Fault::NoWidthGoesThrough, OccupancyRule::NoWidth),
    (Fault::WidthForgotten, OccupancyRule::Width),
    (Fault::WidthOnlyAtTheEnds, OccupancyRule::Width),
    (Fault::WidthTooSmallBy3Percent, OccupancyRule::Width),
    (Fault::DiameterForRadius, OccupancyRule::Room),
];

/// Passes on the first two answers of a map and forgets that it has others.
struct FirstTwo<W>(W);

impl<const D: usize, T: Float, W: Occupancy<D, T>> Occupancy<D, T> for FirstTwo<W> {
    fn is_free(&self, point: &Point<T, D>) -> bool {
        self.0.is_free(point)
    }
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool {
        self.0.is_segment_free(from, to)
    }
}

/// The same world, which has an answer of its own to every question. One of
/// them may be wrong.
struct Known<'a, const D: usize, T: Float>(&'a Discs<D, T>, Fault);

impl<const D: usize, T: Float> Occupancy<D, T> for Known<'_, D, T> {
    fn is_free(&self, point: &Point<T, D>) -> bool {
        // The nearest of no numbers has no end, so without a look at it any
        // place that is not finite is free.
        let is_place = match self.1 {
            // As one has it who refuses what is outside, and looks at the
            // last number only.
            Fault::NanIsFree => is_finite(point) || point[D - 1].to_f64().is_nan(),
            Fault::InfinityIsFree => point.iter().all(|number| !number.to_f64().is_nan()),
            _ => is_finite(point),
        };
        is_place && self.0.near(point, point) > T::zero()
    }

    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool {
        let Self(discs, fault) = self;
        let is_way = is_finite(from) && is_finite(to);
        let near = |share| discs.near(from, &from.lerp(to, T::lit(share)));
        match fault {
            Fault::WayToNanIsFree if is_finite(from) => near(1.0) > T::zero(),
            _ if !is_way => false,
            Fault::WayOfNoLengthRefused if from == to => false,
            Fault::WayByItsEnds => self.is_free(from) && self.is_free(to),
            Fault::WayBySamples => {
                let steps = ((to - from).norm().to_f64() * 2.0).ceil().larger(1.0);
                let share = |i| T::lit(f64::from(i) / steps);
                (0..=steps as i32).all(|i| self.is_free(&from.lerp(to, share(i))))
            }
            Fault::WayStopsShort => near(0.95) > T::zero(),
            Fault::WayKeepsAway => discs.near(from, to) > T::lit(0.3),
            Fault::WayOutOfADiscIsFree if !self.is_free(from) && from != to => true,
            Fault::WayByItsBox => {
                let far = |(middle, radius): &Disc<D, T>| {
                    let middle = Point::from(*middle);
                    let nearest = from.inf(to).sup(&middle.inf(&from.sup(to)));
                    (nearest - middle).norm() > *radius
                };
                discs.discs.iter().all(far)
            }
            _ => discs.near(from, to) > T::zero(),
        }
    }

    fn state(&self, point: &Point<T, D>) -> CellState {
        match self.1 {
            Fault::StateIsAlwaysOccupied => CellState::Occupied,
            Fault::StateOfNanIsFree if !is_finite(point) => CellState::Free,
            _ if self.is_free(point) => CellState::Free,
            _ => CellState::Occupied,
        }
    }

    fn clearance(&self, point: &Point<T, D>) -> Option<T> {
        let Self(discs, fault) = self;
        if !is_finite(point) && *fault != Fault::ClearanceOfNanHasNoEnd {
            return Some(T::zero());
        }
        let signed = discs.near(point, point);
        let right = signed.larger(T::zero());
        Some(match fault {
            Fault::ClearanceIsSigned => signed,
            Fault::ClearanceFromInside => signed.abs(),
            Fault::ClearanceToTheMiddle => {
                let far = discs
                    .discs
                    .iter()
                    .map(|(middle, _)| (point - Point::from(*middle)).norm());
                far.fold(T::INFINITY, T::smaller)
            }
            Fault::ClearanceIsNan => T::lit(f64::NAN),
            Fault::ClearanceWithoutPosts if right > T::zero() => {
                discs.wide().near(point, point).larger(T::zero())
            }
            Fault::ClearanceTooLargeBy1Percent => right * T::lit(1.01),
            Fault::ClearanceTooLargeBy5Percent => right * T::lit(1.05),
            Fault::ClearanceTooLargeBy1Centimetre => right + T::lit(0.01),
            _ => right,
        })
    }

    fn is_sweep_free(&self, from: &Point<T, D>, to: &Point<T, D>, radius: T) -> bool {
        let Self(discs, fault) = self;
        let zero = T::zero();
        let near = discs.near(from, to);
        let fits = |near, radius| near > radius && near > zero;
        let is_way = is_finite(from) && is_finite(to);
        match fault {
            Fault::SweepToNanIsFree => radius >= zero && fits(near, radius),
            _ if !is_way => false,
            // As one has it who refuses what is too wide.
            Fault::RadiusOfNanFits if radius.to_f64().is_nan() => near > zero,
            Fault::RadiusWithoutEndFits if radius == T::INFINITY => near > zero,
            _ if !radius.is_finite() => false,
            Fault::RadiusBelowZeroFits => near > radius,
            _ if radius < zero => false,
            Fault::NoWidthRefused if radius == zero => false,
            // The clearance in a disc is zero, and that is enough.
            Fault::NoWidthGoesThrough => near.larger(zero) >= radius,
            Fault::WidthForgotten => near > zero,
            Fault::WidthOnlyAtTheEnds => {
                let ends = discs.near(from, from).smaller(discs.near(to, to));
                near > zero && ends > radius
            }
            Fault::WidthTooSmallBy3Percent => fits(near, radius * T::lit(0.97)),
            Fault::DiameterForRadius => fits(near, radius * T::lit(2.0)),
            _ => fits(near, radius),
        }
    }

    fn first_hit(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>> {
        if self.1 == Fault::HitOnAWayFromNanIsNone && !is_finite(from) && is_finite(to) {
            return None;
        }
        let hit = self.0.first_hit(from, to)?;
        match self.1 {
            Fault::HitForgotten => None,
            Fault::HitIsTheLast if hit != *from => self.0.first_hit(to, from),
            Fault::HitTooEarly if hit != *from => Some(hit - (to - from) * T::lit(0.001)),
            Fault::HitBesideTheWay => {
                let way = (to - from).normalize();
                let mut aside = -way * way[0];
                aside[0] += T::one();
                Some(hit + aside * T::lit(0.01))
            }
            Fault::HitFromTheOrigin => Some(Point::from(hit - from)),
            Fault::HitAtTheEndIfTheStartIsBlocked if hit == *from => Some(*to),
            _ => Some(hit),
        }
    }

    fn cost(&self, point: &Point<T, D>) -> T {
        let near = self.0.near(point, point);
        match self.1 {
            Fault::CostBelowZero => T::lit(0.1) - near,
            Fault::CostWithoutEnd => T::INFINITY,
            // Dearer near a disc, and without end in one.
            _ => T::one() / near.larger(T::zero()),
        }
    }
}

/// Runs the kit on this many sound worlds.
fn sound<const D: usize, T: Float>(worlds: u64, count: usize, size: f64, tries: usize) {
    for seed in 0..worlds {
        let discs = Discs::<D, T>::some(seed, count, size);
        let check = discs.check(seed, tries);
        for report in [check.run(&discs), check.run(&Known(&discs, Fault::None))] {
            assert!(report.broken.is_empty(), "world {seed}: {report}");
            assert!(report.free > 0 && report.free + report.blocked >= tries);
        }
    }
}

/// Runs the kit on a world with this fault, which must be found.
///
/// A map with a fault in one of its first two answers has only those two, so
/// that no right answer is there to give it away.
fn find<const D: usize, T: Float>(fault: Fault, discs: &Discs<D, T>, seed: u64, tries: usize) {
    let (_, rule) = FAULTS
        .iter()
        .find(|(other, _)| *other == fault)
        .expect("it has a rule");
    let (check, map) = (discs.check(seed, tries), Known(discs, fault));
    let report = match fault.is_in_the_first_two() {
        true => check.run(&FirstTwo(map)),
        false => check.run(&map),
    };
    let found = report.broken.iter().any(|broken| broken.rule == *rule);
    assert!(found, "{fault:?} in world {seed}: {report}");
}

/// Runs it on this many worlds with each of the faults.
fn faulty<const D: usize, T: Float>(worlds: u64, count: usize, size: f64, tries: usize) {
    for (fault, _) in FAULTS {
        for seed in 0..worlds {
            find(fault, &Discs::<D, T>::some(seed, count, size), seed, tries);
        }
    }
}

/// Runs the kit on this many sound worlds of each kind.
fn all_are_sound(worlds: u64, count: usize, size: f64, tries: usize) {
    std::thread::scope(|scope| {
        scope.spawn(|| sound::<2, f32>(worlds, count, size, tries));
        scope.spawn(|| sound::<2, f64>(worlds, count, size, tries));
        scope.spawn(|| sound::<3, f32>(worlds, count, size, tries));
        scope.spawn(|| sound::<3, f64>(worlds, count, size, tries));
    });
}

/// Runs it on this many of each kind with each fault.
fn every_fault_is_found(worlds: u64, count: usize, size: f64, tries: usize) {
    std::thread::scope(|scope| {
        scope.spawn(|| faulty::<2, f32>(worlds, count, size, tries));
        scope.spawn(|| faulty::<2, f64>(worlds, count, size, tries));
        scope.spawn(|| faulty::<3, f32>(worlds, count, size, tries));
        scope.spawn(|| faulty::<3, f64>(worlds, count, size, tries));
    });
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "it has no threads")]
fn nothing_is_wrong_with_a_sound_map() {
    // Small worlds, for a debug build is slow.
    all_are_sound(3, 12, 6.0, 400);
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "a panic ends it")]
fn a_fault_is_found_by_the_rule_it_breaks() {
    every_fault_is_found(1, 12, 6.0, 400);
    // No rule is without a fault.
    let mut rules: Vec<_> = FAULTS.iter().map(|(_, rule)| format!("{rule:?}")).collect();
    rules.sort();
    rules.dedup();
    assert_eq!(rules.len(), 15);
}

#[test]
#[ignore = "takes a minute with --release and far longer without"]
fn nothing_is_wrong_with_thousands_of_sound_maps() {
    all_are_sound(1000, 40, 20.0, 1000);
}

#[test]
#[ignore = "takes a minute with --release and far longer without"]
fn every_fault_is_found_in_a_hundred_maps() {
    every_fault_is_found(100, 40, 20.0, 1000);
}

/// The numbers in the brackets of a text, one place for each pair.
fn places(text: &str) -> Vec<Point2<f64>> {
    let inside = text.split('[').skip(1).map(|rest| {
        let (inside, _) = rest.split_once(']').expect("it is closed");
        let mut numbers = inside.split(", ").map(|number| number.parse().unwrap());
        Point2::new(numbers.next().unwrap(), numbers.next().unwrap())
    });
    inside.collect()
}

#[test]
fn what_it_finds_can_be_asked_again() {
    let discs = Discs::<2, f64>::some(1, 12, 6.0);
    let find = |fault, rule| {
        let map = Known(&discs, fault);
        let report = discs.check(1, 400).run(&map);
        let broken = report.broken.iter().find(|broken| broken.rule == rule);
        let broken = broken.expect("it is found").clone();
        assert!(broken.times > 0);
        // The report has it all, with the rule in words.
        let text = report.to_string();
        assert!(text.contains(&format!("\n- {broken}")), "{text}");
        let start = format!("Broken: {rule}. Times: {}. First: ", broken.times);
        assert_eq!(broken.to_string(), format!("{start}{}.", broken.example));
        (map, broken.example)
    };

    let (map, example) = find(Fault::WayByItsEnds, OccupancyRule::Way);
    let [from, to, between] = places(&example)[..] else {
        panic!("{example}")
    };
    assert!(map.is_segment_free(&from, &to) && !map.is_free(&between));
    let share = (between - from).dot(&(to - from)) / (to - from).norm_squared();
    assert!((from.lerp(&to, share) - between).norm() < 1e-12);

    let (map, example) = find(
        Fault::ClearanceToTheMiddle,
        OccupancyRule::ClearanceTooLarge,
    );
    let places = places(&example);
    // A place that is blocked, or a first hit on a way.
    let (place, near) = (places[0], places[1]);
    let clearance = map.clearance(&place).unwrap();
    assert!(example.starts_with(&format!("`clearance` is {clearance:?} at ")));
    assert!((near - place).norm() < clearance);
    match places.get(2..4) {
        None => assert!(!map.is_free(&near)),
        Some(way) => assert_eq!(map.first_hit(&way[0], &way[1]), Some(near)),
    }
}

#[test]
fn it_counts_how_often_a_rule_is_broken() {
    let discs = Discs::<2, f64>::some(1, 12, 6.0);
    let map = Known(&discs, Fault::StateIsAlwaysOccupied);
    let report = discs.check(1, 400).run(&map);
    assert_eq!(report.free + report.blocked, 400);
    // Once at each free place, and never more.
    assert_eq!(report.broken.len(), 1);
    assert_eq!(report.broken[0].times, report.free);
}

#[test]
fn the_same_check_finds_the_same() {
    let discs = Discs::<2, f64>::some(1, 12, 6.0);
    let map = Known(&discs, Fault::WayBySamples);
    let check = discs.check(1, 400);
    let report = check.run(&map);
    assert!(!report.broken.is_empty());
    assert_eq!(check.run(&map), report);
    // As the planners take a world.
    assert_eq!(check.run(&map as &dyn Occupancy<2>), report);
    assert_ne!(discs.check(2, 400).run(&map), report);
}

/// A map whose every answer is wrong by up to so much, each by another
/// amount. It is what rounding does, but a thousand times as large.
struct Rough<'a, const D: usize, T: Float> {
    discs: &'a Discs<D, T>,
    wrong: f64,
    /// Another number, and it is wrong by other amounts.
    kind: u64,
}

impl<const D: usize, T: Float> Rough<'_, D, T> {
    /// How near this way comes to a disc, as question number `asked` has it.
    fn near(&self, asked: u64, from: &Point<T, D>, to: &Point<T, D>) -> T {
        let numbers = from.iter().chain(to.iter());
        let bits = numbers.fold(self.kind + asked, |bits, number| {
            (bits ^ number.to_f64().to_bits())
                .wrapping_mul(0x9e37_79b9_7f4a_7c15)
                .rotate_left(29)
        });
        let share = Rng::new(bits).uniform::<f64>() * 2.0 - 1.0;
        self.discs.near(from, to) + T::lit(share * self.wrong)
    }
}

impl<const D: usize, T: Float> Occupancy<D, T> for Rough<'_, D, T> {
    fn is_free(&self, point: &Point<T, D>) -> bool {
        is_finite(point) && self.near(0, point, point) > T::zero()
    }
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool {
        is_finite(from) && is_finite(to) && self.near(1, from, to) > T::zero()
    }
    fn state(&self, point: &Point<T, D>) -> CellState {
        match is_finite(point) && self.near(2, point, point) > T::zero() {
            true => CellState::Free,
            false => CellState::Occupied,
        }
    }
    fn clearance(&self, point: &Point<T, D>) -> Option<T> {
        match is_finite(point) {
            true => Some(self.near(3, point, point).larger(T::zero())),
            false => None,
        }
    }
    fn is_sweep_free(&self, from: &Point<T, D>, to: &Point<T, D>, radius: T) -> bool {
        let is_way = is_finite(from) && is_finite(to) && radius.is_finite();
        let near = || self.near(4, from, to);
        is_way && radius >= T::zero() && near() > radius.larger(T::default_epsilon())
    }
    fn first_hit(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>> {
        let kind = self.kind + 5;
        FirstTwo(Rough { kind, ..*self }).first_hit(from, to)
    }
    fn cost(&self, point: &Point<T, D>) -> T {
        T::one() / self.near(7, point, point).larger(T::zero())
    }
}

/// Whether the kit finds something wrong with a rough world, if this is how
/// far it lets an answer be off.
fn is_blamed<const D: usize, T: Float>(seed: u64, slack: f64) -> bool {
    let discs = &Discs::<D, T>::some(seed, 12, 6.0);
    let check = OccupancyCheck {
        slack: T::lit(slack),
        ..discs.check(seed, 400)
    };
    let map = Rough {
        discs,
        wrong: ROUGH,
        kind: 0,
    };
    !check.run(&map).broken.is_empty()
}

/// How wrong a rough map is, in metres.
const ROUGH: f64 = 0.004;

/// How many of so many rough worlds are blamed if the kit is told how rough
/// they are, and if it is told less.
fn rough<const D: usize, T: Float>(worlds: u64) -> [usize; 2] {
    [ROUGH, 0.05 * ROUGH].map(|slack| {
        let seeds = (0..worlds).filter(|&seed| is_blamed::<D, T>(seed, slack));
        seeds.count()
    })
}

#[test]
fn a_rough_map_needs_a_wider_slack() {
    assert_eq!(rough::<2, f32>(2), [0, 2]);
    assert_eq!(rough::<2, f64>(2), [0, 2]);
    assert_eq!(rough::<3, f32>(2), [0, 2]);
    assert_eq!(rough::<3, f64>(2), [0, 2]);
}

#[test]
#[ignore = "takes half a minute with --release and far longer without"]
fn no_rough_map_of_thousands_is_blamed() {
    std::thread::scope(|scope| {
        let all = [
            scope.spawn(|| rough::<2, f32>(1000)),
            scope.spawn(|| rough::<2, f64>(1000)),
            scope.spawn(|| rough::<3, f32>(1000)),
            scope.spawn(|| rough::<3, f64>(1000)),
        ];
        for found in all.map(|found| found.join().expect("it ends")) {
            assert!(found[0] == 0 && found[1] > 980, "{found:?}");
        }
    });
}

#[test]
fn worlds_that_are_hard_to_judge_are_judged_right() {
    // Each was found by taking a part of the kit away, and noting a world in
    // which it then went wrong.
    let discs = Discs::<2, f64>::some(54, 12, 6.0);
    find(Fault::WayBySamples, &discs, 54, 200);
    let discs = Discs::<3, f64>::some(46, 40, 20.0);
    find(Fault::WayOutOfADiscIsFree, &discs, 46, 1000);
    assert!(!is_blamed::<2, f64>(7, ROUGH));
    assert!(!is_blamed::<2, f64>(13, ROUGH));
    assert!(!is_blamed::<2, f64>(609, ROUGH));
    let discs = Discs::<2, f32>::some(14, 40, 20.0);
    let report = discs.check(14, 1000).run(&discs);
    assert!(report.broken.is_empty(), "{report}");
}

/// A world that is far from the origin.
struct Far<'a, T: Float>(&'a Discs<2, T>, Vector2<T>);

impl<T: Float> Occupancy<2, T> for Far<'_, T> {
    fn is_free(&self, point: &Point2<T>) -> bool {
        self.0.is_free(&(point - self.1))
    }
    fn is_segment_free(&self, from: &Point2<T>, to: &Point2<T>) -> bool {
        self.0.is_segment_free(&(from - self.1), &(to - self.1))
    }
}

#[test]
fn far_from_the_origin_there_is_more_slack() {
    fn check<T: Float>() {
        // An `f32` moves on by half a millimetre there.
        let away = Vector2::new(T::lit(-5000.0), T::lit(3000.0));
        for seed in 0..3 {
            let discs = Discs::<2, T>::some(seed, 12, 6.0);
            let near = discs.check(seed, 400);
            let check = OccupancyCheck::new(near.low + away, near.high + away);
            let report = check.run(&Far(&discs, away));
            assert!(report.broken.is_empty(), "{report}");
        }
    }
    check::<f32>();
    check::<f64>();
}

/// Notes every place it is asked about.
struct Asked(RefCell<Vec<Point2<f64>>>);

impl Occupancy<2> for Asked {
    fn is_free(&self, point: &Point2<f64>) -> bool {
        self.0.borrow_mut().push(*point);
        true
    }
    fn is_segment_free(&self, from: &Point2<f64>, to: &Point2<f64>) -> bool {
        self.is_free(from) && self.is_free(to)
    }
}

#[test]
fn a_world_from_the_same_seed_is_not_asked_about_at_its_own_places() {
    let asked = Asked(RefCell::default());
    let check = OccupancyCheck::new(Point2::origin(), Point2::new(1.0, 1.0));
    let _ = OccupancyCheck { seed: 7, ..check }.run(&asked);
    let mut rng = Rng::new(7);
    let own: Vec<f64> = (0..1000).map(|_| rng.uniform()).collect();
    let asked = asked.0.into_inner();
    assert!(asked.len() > 1000);
    assert!(asked.iter().all(|place| !own.contains(&place.x)));
}

/// A map that has seen only what is left of x = 3. The hopeful one takes the
/// rest to be free.
struct HalfSeen<'a> {
    known: Known<'a, 2, f64>,
    hopeful: bool,
}

impl Occupancy<2> for HalfSeen<'_> {
    fn is_free(&self, point: &Point2<f64>) -> bool {
        self.known.is_free(point) && (self.hopeful || point.x < 3.0)
    }
    fn is_segment_free(&self, from: &Point2<f64>, to: &Point2<f64>) -> bool {
        self.known.is_segment_free(from, to) && self.is_free(from) && self.is_free(to)
    }
    fn state(&self, point: &Point2<f64>) -> CellState {
        match point.x < 3.0 {
            true => self.known.state(point),
            false => CellState::Unknown,
        }
    }
    fn clearance(&self, point: &Point2<f64>) -> Option<f64> {
        let known = self.known.clearance(point)?;
        // What the careful one keeps out of is an obstacle to it.
        let to_unseen = match self.hopeful {
            true => f64::INFINITY,
            false => (3.0 - point.x).larger(0.0),
        };
        Some(known.smaller(to_unseen))
    }
}

#[test]
fn a_place_that_is_not_known_may_be_free_or_not() {
    let discs = Discs::<2, f64>::some(1, 12, 6.0);
    let known = || Known(&discs, Fault::None);
    let run = |hopeful| {
        discs.check(1, 400).run(&HalfSeen {
            known: known(),
            hopeful,
        })
    };
    let (hopeful, careful) = (run(true), run(false));
    assert!(hopeful.broken.is_empty(), "{hopeful}");
    assert!(careful.broken.is_empty(), "{careful}");
    assert!(careful.blocked > 100 && hopeful.blocked < 100);
}

#[test]
fn a_map_may_be_empty_or_full() {
    let empty = Discs::<2, f64> {
        size: 6.0,
        discs: vec![],
    };
    let full = Discs {
        size: 6.0,
        discs: vec![([3.0, 3.0], 9.0)],
    };
    for (discs, free) in [(empty, 4400), (full, 0)] {
        let report = discs.check(0, 400).run(&Known(&discs, Fault::None));
        assert!(report.broken.is_empty(), "{report}");
        let blocked = if free == 0 { 400 } else { 0 };
        assert_eq!((report.free, report.blocked), (free, blocked));
        let text = format!("Broken rules: 0. Free places: {free}. Blocked places: {blocked}.");
        assert_eq!(report.to_string(), text);
    }
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "a panic ends it")]
fn an_area_or_a_slack_without_sense_is_refused() {
    let place = Point2::new;
    let check = OccupancyCheck::new(place(0.0, 0.0), place(1.0, 2.0));
    let is_refused = |check: OccupancyCheck<2>| {
        let discs = Discs::<2, f64>::some(1, 2, 1.0);
        std::panic::catch_unwind(|| check.run(&discs)).is_err()
    };
    assert!(!is_refused(check));
    for low in [
        place(1.1, 0.0),
        place(0.0, f64::NAN),
        place(-f64::INFINITY, 0.0),
    ] {
        assert!(is_refused(OccupancyCheck { low, ..check }));
    }
    for slack in [-1e-9, f64::NAN, f64::INFINITY] {
        assert!(is_refused(OccupancyCheck { slack, ..check }));
    }
}
