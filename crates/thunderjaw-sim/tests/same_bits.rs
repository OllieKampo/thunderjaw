//! What a world answers is the same on every platform, to the last bit. CI
//! runs this on Linux, macOS and Windows, on Intel and on ARM.
//!
//! The bits of a question's answers are folded into one number, which is
//! compared with the one stored here.

mod common;

use common::{between, some_world};
use thunderjaw_core::{Float, Occupancy, Point, Rng, Vector3};

/// What each question gave when it was stored, in `f32` and in `f64`.
#[rustfmt::skip]
const STORED: &[(&str, u64, u64)] = &[
    ("ray range", 0xeaa2a27beefa280b, 0x2ae689068b90b3dd),
    ("ray normal", 0x93bafcbafcb759b4, 0xee1c40255afdd2ba),
    ("space clearance", 0x10335a695e057775, 0x11798aeb607876b0),
    ("space first hit", 0x23e00cc00cca533b, 0xff1019c744779017),
    ("space width", 0xed2e7ce01858939e, 0x6dcd8263a2e75e7f),
    ("plane clearance", 0xeb3c8ddb3d36a554, 0xd897184fcaa95a20),
    ("plane first hit", 0x65ded9dcc89f8edf, 0x4bb6852ff69e16c0),
    ("plane width", 0x4330529b480e2474, 0xfebe1a11fba6b185),
];

const HELP: &str = "\
If every system shows the same new numbers, a change here or in a dependency
changed what a world answers. Store the new ones, and say in the changelog
that runs no longer match those of the release before.
If only this system shows them, it breaks the promise that a run is the same
everywhere. Look for a function that does not come from the libm crate, and
do not store the numbers.";

/// Folds the bits of every answer into one number. No step loses anything,
/// so one bit that differs in one answer always shows.
fn fold<T: Float>(answers: &[T]) -> u64 {
    answers.iter().fold(0, |so_far, answer| {
        // The bits of a NaN may differ, so none may take part.
        assert!(!answer.to_f64().is_nan());
        // The multiplication spreads a bit upwards, and the shift back down.
        let mixed = (so_far ^ answer.to_f64().to_bits()).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        mixed ^ (mixed >> 32)
    })
}

/// A place over the floor of the world below, or on it.
fn some_place<const D: usize, T: Float>(rng: &mut Rng) -> Point<T, D> {
    let size = [20.0, 20.0, 3.0];
    Point::from(std::array::from_fn(|axis| {
        T::lit(between(rng, 0.0, size[axis]))
    }))
}

/// The radius of the widest robot that fits, which shows every bit of how
/// near a way comes to something.
fn widest<const D: usize, T: Float>(
    world: &impl Occupancy<D, T>,
    from: &Point<T, D>,
    to: &Point<T, D>,
) -> T {
    let (mut fits, mut fits_not) = (T::zero(), T::lit(8.0));
    // Until no number is left between the two.
    loop {
        let middle = (fits + fits_not) * T::lit(0.5);
        if middle <= fits || middle >= fits_not {
            return fits;
        }
        match world.is_sweep_free(from, to, middle) {
            true => fits = middle,
            false => fits_not = middle,
        }
    }
}

/// What a map says of a thousand places and ways, by the name of each
/// question.
fn questions<const D: usize, T: Float>(
    world: &impl Occupancy<D, T>,
    names: [&'static str; 3],
) -> Vec<(&'static str, u64)> {
    let mut rng = Rng::new(1).named("places");
    let (mut clearances, mut hits, mut widths) = (vec![], vec![], vec![]);
    for i in 0..1000 {
        let (from, to) = (some_place(&mut rng), some_place(&mut rng));
        clearances.extend(world.clearance(&from));
        let hit = world.first_hit(&from, &to);
        hits.extend(hit.iter().flat_map(|hit| hit.iter().copied()));
        // These take far longer, so they get fewer ways, and short ones.
        if i % 10 == 0 {
            widths.push(widest(world, &from, &from.lerp(&to, T::lit(0.2))));
        }
    }
    assert!(clearances.len() == 1000 && hits.len() > 200 * D);
    assert!(widths.iter().filter(|width| **width > T::zero()).count() > 50);
    let answers = [clearances, hits, widths];
    let all = names.into_iter().zip(answers);
    all.map(|(name, answers)| (name, fold(&answers))).collect()
}

fn answers<T: Float>() -> Vec<(&'static str, u64)> {
    let world = some_world::<T>(1, 40, 20.0);
    let mut rng = Rng::new(1).named("rays");
    let (mut ranges, mut normals) = (vec![], vec![]);
    for _ in 0..1000 {
        let from = some_place(&mut rng);
        let along = Vector3::from_fn(|_, _| T::lit(between(&mut rng, -1.0, 1.0)));
        let hit = world.cast_ray(&from, &along, T::lit(30.0));
        if let Some(hit) = hit.expect("it makes sense") {
            ranges.extend([hit.range, T::lit(f64::from(hit.solid.as_u32()))]);
            normals.extend(hit.normal.iter().copied());
        }
    }
    assert!(ranges.len() > 1000);
    let mut all = vec![("ray range", fold(&ranges)), ("ray normal", fold(&normals))];
    let space = ["space clearance", "space first hit", "space width"];
    all.extend(questions::<3, T>(&world, space));
    let plane = ["plane clearance", "plane first hit", "plane width"];
    all.extend(questions::<2, T>(&world, plane));
    all
}

#[test]
fn a_world_gives_the_stored_answers() {
    let found: Vec<_> = answers::<f32>()
        .into_iter()
        .zip(answers::<f64>())
        .map(|((name, single), (_, double))| (name, single, double))
        .collect();
    if found == STORED {
        return;
    }
    let mut table = String::new();
    for row in &found {
        let mark = if STORED.contains(row) {
            ""
        } else {
            " // differs"
        };
        let (name, single, double) = row;
        table += &format!("    ({name:?}, {single:#018x}, {double:#018x}),{mark}\n");
    }
    panic!("the answers differ from the stored ones. {HELP}\n{table}");
}
