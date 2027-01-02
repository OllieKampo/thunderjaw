//! What is set and what is read, by its name and with its unit, for a panel.

use crate::Range;
use serde::Serialize;
use thunderjaw_core::{Action, Float, Reading, Time, VelocityCommand};

/// One number that a panel shows, or a few that belong together.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Fact {
    /// What it is, for a person to read.
    pub name: &'static str,
    /// How much.
    pub value: Vec<f64>,
    /// In what. Empty for a count or a share.
    pub unit: &'static str,
    /// How far a person can change it, if they can.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub range: Option<Range>,
}

fn fact<const N: usize>(name: &'static str, value: [f64; N], unit: &'static str) -> Fact {
    Fact {
        name,
        value: value.to_vec(),
        unit,
        range: None,
    }
}

/// What a sensor read.
pub(crate) fn reading(reading: &Reading) -> Vec<Fact> {
    match reading {
        Reading::Odometry(odometry) => {
            let (moved, twist) = (odometry.pose.to_planar(), &odometry.twist);
            let along = [moved.translation.x, moved.translation.y];
            vec![
                fact("Counted place", along, "m"),
                fact("Counted heading", [moved.angle], "rad"),
                fact("Velocity", [twist.linear.x, twist.linear.y], "m/s"),
                fact("Turn", [twist.angular.z], "rad/s"),
            ]
        }
        Reading::Imu(sample) => {
            let [turn, push] = [sample.angular_velocity, sample.acceleration].map(Into::into);
            vec![
                fact("Angular velocity", turn, "rad/s"),
                fact("Acceleration", push, "m/s²"),
            ]
        }
        Reading::Position(fix) => vec![fact("Position", fix.position.coords.into(), "m")],
        Reading::Scan(scan) => {
            let met = scan.ranges.iter().filter(|range| range.is_finite());
            let nearest = met.clone().copied().reduce(Float::smaller);
            let mut facts = vec![fact("Beams that hit", [met.count() as f64], "")];
            facts.extend(nearest.map(|range| fact("Nearest", [range], "m")));
            facts
        }
        Reading::Numbers(numbers) => vec![Fact {
            name: "Numbers",
            value: numbers.clone(),
            unit: "",
            range: None,
        }],
        _ => Vec::new(),
    }
}

/// An order in words, with its numbers as a scenario has them: `0.5 m/s, turn
/// 0.5 rad/s`.
pub(crate) fn order(action: &Action) -> String {
    let Action::Velocity(velocity) = action else {
        return match action {
            Action::Stop => "stop".to_owned(),
            _ => format!("{action:?}"),
        };
    };
    let VelocityCommand {
        forward,
        sideways,
        up,
        turn,
    } = velocity;
    let mut words = format!("{forward} m/s");
    for (way, number, unit) in [
        ("sideways", sideways, "m/s"),
        ("up", up, "m/s"),
        ("turn", turn, "rad/s"),
    ] {
        if *number != 0.0 {
            words += &format!(", {way} {number} {unit}");
        }
    }
    words
}

/// A moment in seconds since the start.
pub(crate) fn seconds(time: Time) -> f64 {
    (time - Time::ZERO).as_secs()
}
