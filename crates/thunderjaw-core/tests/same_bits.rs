//! The maths functions, the transforms and the random draws give the same
//! result on every platform, to the last bit. CI runs this on Linux, macOS
//! and Windows, on Intel and on ARM, and in WebAssembly.
//!
//! Each function runs over a thousand numbers. The bits of its results are
//! folded into one number, which is compared with the one stored here.

use thunderjaw_core::{CameraIntrinsics, Detection, Occupancy, Point3, Shape, Solid};
use thunderjaw_core::{Float, Gaussian, Matrix, Rng, Rotation, Vector, Vector3, wrap_angle};
use thunderjaw_core::{FrameId, FrameTree, Transform2, Transform3, Twist2, Twist3};

/// What each function gave when it was stored, in `f32` and in `f64`.
#[rustfmt::skip]
const STORED: &[(&str, u64, u64)] = &[
    ("exp", 0x062e7ad1777383bf, 0xf20e3a09d57dd006),
    ("exp2", 0xbf42334b7210e3ad, 0x4bc5b30e2f41f404),
    ("exp_m1", 0x0a8abcd6a1489b56, 0xf6fe9b4146c48b26),
    ("ln", 0xee6db2244abca138, 0x5b8016f323049bc3),
    ("ln_1p", 0xf5fa37a20e438799, 0x505b5b28db788052),
    ("log2", 0x0f0bf265f8f24cd1, 0x4c63f57231a2d92a),
    ("log10", 0x9d9b12669ab90d35, 0xfc17d5429d5b34f9),
    ("log", 0xd5ecd28345360f50, 0xf8a851bb9ba22486),
    ("powf", 0xf9a1bb645b6dbcb3, 0x2727eabc865fd68a),
    ("powi", 0x1de64d3c01b9238c, 0x93aabf175aa1760f),
    ("sqrt", 0x1f40c588c9bca232, 0x3e281a5481d71267),
    ("cbrt", 0xd3ba0f111743e31d, 0x92164bddeafb7946),
    ("hypot", 0x3e2e4c0d9f984737, 0xc207207ba30d2dc4),
    ("sin", 0x58f124647a15355b, 0xc7306e1104ebcc4b),
    ("cos", 0xf4ea652bc56c4f6b, 0x412fe8f1afb1eb5c),
    ("tan", 0x1f2b59ec0d383491, 0x11e1a9f8109d8e77),
    ("asin", 0x6501f56929a30ac6, 0x120b3e84a13b4c00),
    ("acos", 0x67fff684f2648c8b, 0xd795938c83b1b237),
    ("atan", 0x490f925309be424c, 0x931dbbdb17b56bca),
    ("atan2", 0x5380f699cf9a44ea, 0xd4263d0c6f12e6bd),
    ("sinh", 0x340b75e5cdd87c97, 0xdcfb847ed18942e1),
    ("cosh", 0xc07cd50208df6d4c, 0xbc0b8156bc4b57fe),
    ("tanh", 0xa1607a1655b75776, 0x4bc277f939b9bec0),
    ("asinh", 0x1dfe99d517028823, 0x1e898a94947b7baa),
    ("acosh", 0x925c659bda43bcb2, 0xc6de88fef263f6d6),
    ("atanh", 0x32de41abe22def96, 0xda702400588c03e3),
    ("round", 0x523849f549665a43, 0x523849f549665a43),
    ("mul_add", 0x322bb11ff27945a5, 0xb4fea17282f05b0e),
    ("wrap_angle", 0x49b1252584a0f442, 0x9ecb4328a7760b07),
    ("sin_cos", 0xf96535f6c2524e61, 0xe8612b162a178acc),
    ("rotate", 0x54269bfab1200a6f, 0xc7ae1ff4d177a9bc),
    ("scaled_axis", 0x365e18af4b5693f7, 0xabfc72e1116f9c24),
    ("euler_angles", 0xd7700ffb13361c8e, 0xf4fea9bcaa1f4ce7),
    ("matrix product", 0x3bdec83d84dce61d, 0x3abb1b9dc2c39ff0),
    ("space exp", 0x794591f575b04cc5, 0x6a8afa85dfd9431a),
    ("space log", 0x6a279ff2a258ace5, 0xbe7d2e7c17c6a80c),
    ("space product", 0x436a596df96c34df, 0xee055ad812513ff1),
    ("space interpolate", 0xdd031211e2ba9d98, 0x38163e05da7380ad),
    ("space to plane", 0xd8afa8815857d9a1, 0x86ea98061989ad3f),
    ("plane exp", 0xd0876f29eec7d84d, 0x78ca19d0147f6d17),
    ("plane log", 0xbe01e728bea0c9db, 0x7d2cfea9118e2b0c),
    ("plane product", 0x08064138d774a19f, 0xad7cc6b041c013f3),
    ("plane interpolate", 0xa9855197747c437a, 0xe579e877f589f5af),
    ("plane to space", 0x116bf546619989cf, 0x51e48af6830f801c),
    ("frame to frame", 0x066c30942cca1b99, 0x2175454692b70470),
    ("detection to parent", 0x9fb8733e493703d7, 0x47528bd7683f2855),
    ("pixel ray", 0x60f833fc66a90202, 0xbe5b8dffe537f15a),
    ("first hit", 0x89ab125cbf34b9cc, 0x856425de6f74cf3c),
    ("extent", 0x8816d259fd4dd705, 0xc17da9b52a37c178),
    ("draw uniform", 0x2ee5819252247510, 0x7f15dad356b2a4a8),
    ("draw below", 0x431bf5244c97b216, 0x431bf5244c97b216),
    ("draw happens", 0x4c08bacac13f6927, 0x4c08bacac13f6927),
    ("draw poisson", 0xd4d1d769c16a78a2, 0xd4d1d769c16a78a2),
    ("draw gaussian", 0x697a3e5b29f1f91e, 0x014e51521dd04ac6),
    ("draw sample", 0x7639354bbdca12fe, 0xf1afbfa51f1d4dd3),
    ("draw by name", 0xcd5c39ffe7974cc2, 0xfc70b6e545765a28),
];

const HELP: &str = "\
If every system shows the same new numbers, a change here or in a dependency
changed what the function gives. Store the new ones, and say in the changelog
that runs no longer match those of the release before.
If only this system shows them, it breaks the promise that a run is the same
everywhere. Look for a function that does not come from the libm crate, and
do not store the numbers.";

/// Folds the bits of every result into one number. No step loses anything,
/// so one bit that differs in one result always shows.
fn fold<T: Float>(name: &str, results: impl IntoIterator<Item = T>) -> u64 {
    results.into_iter().fold(0, |so_far, result| {
        // The bits of a NaN may differ, so none may take part.
        assert!(
            !result.to_f64().is_nan(),
            "{name} gave a result that is not a number"
        );
        // The multiplication spreads a bit upwards, and the shift back down.
        let mixed = (so_far ^ result.to_f64().to_bits()).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        mixed ^ (mixed >> 32)
    })
}

/// A thousand numbers from the first to just before the last.
fn between<T: Float>(first: f64, last: f64) -> impl Iterator<Item = T> {
    (0..1000).map(move |i| T::lit(first + (last - first) * f64::from(i) / 1000.0))
}

fn results<T: Float>() -> Vec<(&'static str, u64)> {
    let l = T::lit;
    let over = |name, (first, last), function: fn(T) -> T| {
        (name, fold(name, between(first, last).map(function)))
    };
    // A rotation for each number, about an axis that changes as well.
    let rotation = |x: T| Rotation::from_scaled_axis(Vector3::new(x, l(0.7) - x, l(0.3) * x));
    let numbers = || between::<T>(-1.7, 1.7);
    // A matrix of the size a filter for a pose in space would have.
    let matrix = |x: T| {
        Matrix::<T, 6, 6>::from_fn(|row, column| {
            let apart = l(row as f64 - column as f64);
            (x - apart * apart * l(0.1)).exp()
        })
    };

    let mut all = vec![
        over("exp", (-20.0, 20.0), T::exp),
        over("exp2", (-20.0, 20.0), T::exp2),
        over("exp_m1", (-2.0, 2.0), T::exp_m1),
        over("ln", (0.001, 50.0), T::ln),
        over("ln_1p", (-0.9, 9.0), T::ln_1p),
        over("log2", (0.001, 50.0), T::log2),
        over("log10", (0.001, 50.0), T::log10),
        over("log", (0.001, 50.0), |x| x.log(T::lit(3.0))),
        over("powf", (0.001, 50.0), |x| x.powf(T::lit(1.3))),
        over("powi", (-5.0, 5.0), |x| x.powi(3)),
        over("sqrt", (0.0, 50.0), T::sqrt),
        over("cbrt", (-50.0, 50.0), T::cbrt),
        over("hypot", (-50.0, 50.0), |x| x.hypot(T::lit(0.7))),
        over("sin", (-50.0, 50.0), T::sin),
        over("cos", (-50.0, 50.0), T::cos),
        over("tan", (-50.0, 50.0), T::tan),
        over("asin", (-1.0, 1.0), T::asin),
        over("acos", (-1.0, 1.0), T::acos),
        over("atan", (-50.0, 50.0), T::atan),
        over("atan2", (-50.0, 50.0), |x| x.atan2(T::lit(-0.7))),
        over("sinh", (-5.0, 5.0), T::sinh),
        over("cosh", (-5.0, 5.0), T::cosh),
        over("tanh", (-5.0, 5.0), T::tanh),
        over("asinh", (-50.0, 50.0), T::asinh),
        over("acosh", (1.0, 50.0), T::acosh),
        over("atanh", (-0.99, 0.99), T::atanh),
        over("round", (-50.0, 50.0), T::round),
        over("mul_add", (-50.0, 50.0), |x| x.mul_add(x, T::lit(0.1))),
        over("wrap_angle", (-50.0, 50.0), wrap_angle),
    ];
    let mut add = |name, results: Vec<T>| all.push((name, fold(name, results)));
    let both = |x: T| <[T; 2]>::from(x.sin_cos());
    add("sin_cos", between(-50.0, 50.0).flat_map(both).collect());
    let rotated = |x| rotation(x) * rotation(l(0.4) * x) * Vector3::new(l(1.0), x, l(-2.0));
    add(
        "rotate",
        numbers().flat_map(|x| <[T; 3]>::from(rotated(x))).collect(),
    );
    let axis = |x| rotation(x).scaled_axis();
    add(
        "scaled_axis",
        numbers().flat_map(|x| <[T; 3]>::from(axis(x))).collect(),
    );
    let angles = |x| rotation(x).euler_angles();
    add(
        "euler_angles",
        numbers().flat_map(|x| <[T; 3]>::from(angles(x))).collect(),
    );
    let product = |x| matrix(x) * matrix(-x);
    add(
        "matrix product",
        numbers()
            .flat_map(|x| product(x).as_slice().to_vec())
            .collect(),
    );
    all.extend(steps::<T>());
    all.extend(draws::<T>());
    all
}

/// The steps between poses and small motions, in space and in the plane.
fn steps<T: Float>() -> Vec<(&'static str, u64)> {
    let l = T::lit;
    // A motion for each number, with turns up to just under half a turn.
    let motion = |x: T| Twist3 {
        linear: Vector3::new(l(3.0) * x, l(1.0) - x, l(0.5)),
        angular: Vector3::new(x, l(0.7) - x, l(0.3) * x),
    };
    let flat = |x: T| Twist2::from_vector(&motion(x).to_vector().fixed_rows::<3>(1).into());
    let space = |x| Transform3::exp(&motion(x));
    let plane = |x| Transform2::exp(&flat(x));
    let of_space = |pose: Transform3<T>| {
        let (q, p) = (pose.rotation.coords, pose.translation);
        vec![q.x, q.y, q.z, q.w, p.x, p.y, p.z]
    };
    let of_plane = |pose: Transform2<T>| {
        let p = pose.translation;
        vec![pose.angle, p.x, p.y]
    };
    // How far each second pose is along, and how far to go toward it.
    let (other, share) = (l(-0.4), l(0.3));

    let row = |name, function: &dyn Fn(T) -> Vec<T>| {
        (name, fold(name, between(-1.7, 1.7).flat_map(function)))
    };
    vec![
        row("space exp", &|x| of_space(space(x))),
        row("space log", &|x| {
            space(x).log().to_vector().as_slice().to_vec()
        }),
        row("space product", &|x| of_space(space(x) * space(other * x))),
        row("space interpolate", &|x| {
            of_space(space(x).interpolate(&space(other * x), share))
        }),
        row("space to plane", &|x| of_plane(space(x).to_planar())),
        row("plane exp", &|x| of_plane(plane(x))),
        row("plane log", &|x| {
            plane(x).log().to_vector().as_slice().to_vec()
        }),
        row("plane product", &|x| of_plane(plane(x) * plane(other * x))),
        row("plane interpolate", &|x| {
            of_plane(plane(x).interpolate(&plane(other * x), share))
        }),
        row("plane to space", &|x| of_space(plane(x).to_spatial(x))),
        row("frame to frame", &|x| {
            // Up two frames from the camera, and down one to the lidar.
            let mut tree = FrameTree::new();
            let mut add = |parent, name, at| tree.add(parent, name, at).unwrap();
            let rover = add(FrameId::WORLD, "rover", space(x));
            let mast = add(rover, "rover/mast", space(other * x));
            let camera = add(mast, "rover/camera", space(share * x));
            let lidar = add(rover, "rover/lidar", space(share - x));
            of_space(tree.between(camera, lidar).unwrap())
        }),
        row("detection to parent", &|x| {
            let part = Matrix::<T, 3, 2>::new(x, l(0.3), l(0.1), x, l(0.7), share);
            let seen = Detection {
                position: Point3::new(l(4.0), x, l(0.2)),
                covariance: part * part.transpose(),
            };
            let there = seen.to_parent(&space(x));
            let numbers = there.position.iter().chain(there.covariance.iter());
            numbers.copied().collect()
        }),
        row("pixel ray", &|x| {
            let camera = CameraIntrinsics {
                width: 640,
                height: 480,
                focal: [l(525.3), l(524.7)],
                centre: [l(319.5), l(239.5)],
            };
            let at = l(100.0) * x;
            camera.ray(at, at * share).as_slice().to_vec()
        }),
        row("first hit", &|x| {
            let (from, to) = (Point3::new(x, x, l(0.2)), Point3::new(l(9.0), share, x));
            // How wide a robot fits past the ball decides one bit for each.
            let fits = |radius| T::lit(f64::from(u8::from(Ball.is_sweep_free(&from, &to, radius))));
            let hit = Ball.first_hit(&from, &to).unwrap_or(from);
            let numbers = hit.iter().copied();
            numbers.chain([fits(l(0.1)), fits(l(0.5))]).collect()
        }),
        row("extent", &|x| {
            let (radius, height) = (l(0.3), l(1.7));
            let size = Vector3::new(l(0.4), l(1.1), l(2.3));
            let shapes = [
                Shape::Box { size },
                Shape::Cylinder { radius, height },
                Shape::Capsule { radius, height },
            ];
            let along = Vector3::new(share, x, l(0.9)).normalize();
            let reach = |shape| {
                Solid {
                    shape,
                    at: space(x),
                }
                .extent(&along)
            };
            shapes.map(reach).to_vec()
        }),
    ]
}

/// A ball of radius 1 at 4 m along x, and nothing else.
struct Ball;

impl<T: Float> Occupancy<3, T> for Ball {
    fn is_free(&self, point: &Point3<T>) -> bool {
        self.is_segment_free(point, point)
    }
    fn is_segment_free(&self, from: &Point3<T>, to: &Point3<T>) -> bool {
        let (way, off) = (
            to - from,
            Point3::new(T::lit(4.0), T::zero(), T::zero()) - from,
        );
        let share = off.dot(&way) / way.norm_squared().larger(T::default_epsilon());
        let nearest = way * share.larger(T::zero()).smaller(T::one()) - off;
        nearest.norm() > T::one()
    }
    fn clearance(&self, point: &Point3<T>) -> Option<T> {
        let off = point - Point3::new(T::lit(4.0), T::zero(), T::zero());
        Some((off.norm() - T::one()).larger(T::zero()))
    }
}

/// Each kind of random draw, from a child of one seed.
fn draws<T: Float>() -> Vec<(&'static str, u64)> {
    let l = T::lit;
    let row = |name, index, count, draw: &dyn Fn(&mut Rng) -> T| {
        let mut rng = Rng::new(2026).child(index);
        (name, fold(name, (0..count).map(|_| draw(&mut rng))))
    };
    // Six numbers that go together in four ways, so two ways have no variance.
    let part = Matrix::<T, 6, 4>::from_fn(|row, column| {
        (l(0.7) * l(row as f64) * l(1.0 + column as f64)).cos() * l(0.1)
    });
    let belief = Gaussian {
        mean: Vector::<T, 6>::from_fn(|row, _| l(row as f64)),
        covariance: part * part.transpose(),
    };
    let mut rng = Rng::new(2026).child(5);
    let samples = (0..1000).flat_map(|_| {
        let sample = belief.sample(&mut rng).expect("it is a covariance");
        <[T; 6]>::from(sample)
    });
    let named = (0..100).flat_map(|length| {
        let mut rng = Rng::new(2026).named(&"rover/lidar".repeat(10)[..length]);
        [(); 10].map(|()| rng.uniform::<T>())
    });
    vec![
        row("draw uniform", 0, 1000, &|rng| rng.uniform()),
        // Both types hold every whole number below 2^24.
        row("draw below", 1, 1000, &|rng| l(rng.below(1 << 24) as f64)),
        row("draw happens", 2, 1000, &|rng| {
            l(f64::from(u8::from(rng.happens(l(0.3)))))
        }),
        row("draw poisson", 3, 1000, &|rng| {
            l(f64::from(rng.poisson(l(7.5))))
        }),
        // Enough for every layer and some thirty draws in the tail.
        row("draw gaussian", 4, 100_000, &|rng| {
            rng.gaussian(l(0.1), l(3.0))
        }),
        ("draw sample", fold("draw sample", samples)),
        // Names of every length from 0 to 99.
        ("draw by name", fold("draw by name", named)),
    ]
}

#[test]
fn the_maths_functions_give_the_stored_bits() {
    let found: Vec<_> = results::<f32>()
        .into_iter()
        .zip(results::<f64>())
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
    panic!("the results differ from the stored ones. {HELP}\n{table}");
}
