//! Folds the numbers of a run into one, and holds that to the one stored in a
//! test.

use thunderjaw_core::{Float, Reading};

const HELP: &str = "\
If every system shows the same new numbers, a change here or in a dependency
changed what a world answers, how robots move or what sensors read. Store the
new ones, and say in the changelog that runs no longer match those of the
release before.
If only this system shows them, it breaks the promise that a run is the same
everywhere. Look for a function that does not come from the libm crate, and
do not store the numbers.";

/// Folds the bits of every answer into one number. No step loses anything,
/// so one bit that differs in one answer always shows.
pub fn fold<T: Float>(answers: &[T]) -> u64 {
    fold_bits(answers.iter().map(|answer| {
        // The bits of a NaN may differ, so none may take part.
        assert!(!answer.to_f64().is_nan());
        answer.to_f64().to_bits()
    }))
}

pub fn fold_bits(answers: impl Iterator<Item = u64>) -> u64 {
    answers.fold(0, |so_far, bits| {
        // The multiplication spreads a bit upwards, and the shift back down.
        let mixed = (so_far ^ bits).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        mixed ^ (mixed >> 32)
    })
}

/// Every number in a reading.
pub fn numbers<T: Float>(reading: &Reading<T>) -> Vec<T> {
    match reading {
        Reading::Odometry(moved) => {
            let pose = moved
                .pose
                .rotation
                .coords
                .iter()
                .chain(moved.pose.translation.iter());
            let twist = moved.twist.angular.iter().chain(moved.twist.linear.iter());
            let covariance = moved.twist_covariance.iter();
            pose.chain(twist).chain(covariance).copied().collect()
        }
        Reading::Imu(sample) => {
            let turn = sample.angular_velocity.iter();
            turn.chain(sample.acceleration.iter()).copied().collect()
        }
        Reading::Position(fix) => {
            let place = fix.position.iter();
            place.chain(fix.covariance.iter()).copied().collect()
        }
        Reading::Scan(scan) => {
            let mut all = vec![scan.start_angle, scan.angle_step];
            all.extend(&scan.ranges);
            all
        }
        other => panic!("no sensor here gives {other:?}"),
    }
}

/// Fails if these are not the stored numbers, with a table of them to copy and
/// with what else there is to say.
pub fn hold(found: &[(&str, u64, u64)], stored: &[(&str, u64, u64)], more: &str) {
    if found == stored {
        return;
    }
    let mut table = String::new();
    for row in found {
        let mark = if stored.contains(row) {
            ""
        } else {
            " // differs"
        };
        let (name, single, double) = row;
        table += &format!("    ({name:?}, {single:#018x}, {double:#018x}),{mark}\n");
    }
    panic!("the answers differ from the stored ones. {HELP}\n{table}{more}");
}
