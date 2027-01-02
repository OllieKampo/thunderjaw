//! How a robot drives and how far its sensors are off, over the time of a run.

use crate::Stage;
use crate::fact;
use crate::watch::Watch;
use serde::Serialize;
use thunderjaw_core::{Action, Duration, Float, Reading, Transform3, Vector3};
use thunderjaw_sim::{Clock, SensorModel, SensorSpec};

/// A plot of one quantity over the time of the run. Its lines are drawn, so
/// their points are in [`Frame::lines`](crate::Frame::lines), in the order of
/// all plots.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Plot {
    /// What is plotted.
    pub name: &'static str,
    /// In what.
    pub unit: &'static str,
    /// The round numbers of its height, from its bottom to its top.
    pub heights: Vec<f64>,
    /// The round moments within the time so far.
    pub times: Vec<f64>,
    /// What its lines are.
    pub lines: Vec<Plotted>,
}

/// What a line of a plot is.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Plotted {
    /// What it is called.
    pub name: String,
    /// Which way it is drawn.
    pub kind: Kind,
}

/// The kind of a line, by which it gets its looks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Kind {
    /// What the robot did.
    True,
    /// What it was told. It stays until the next point, and does not slope
    /// towards it.
    Ordered,
    /// From what was counted at the wheels.
    Counted,
    /// From single measurements, which no line joins.
    Measured,
}

/// A point of a line: seconds since the start, and how much it was then.
pub type Spot = [f64; 2];

/// As many points as all lines of one plot have together at the most. It is
/// some 300 pixels wide.
const MOST: usize = 1_024;

/// A value over the time of a run, as few points to draw.
///
/// It is cut into parts that are equally long, and of each only its lowest and
/// its highest value stay. So a peak of a single step is still there, at its
/// own moment. When there are too many parts, every two become one.
#[derive(Clone, Debug)]
pub(crate) struct Curve {
    /// The first of the lowest and the first of the highest of each part.
    parts: Vec<[Value; 2]>,
    last: Option<Value>,
    /// How many steps a part has.
    wide: i64,
    /// How many parts there may be.
    most: usize,
}

/// How many steps were made, and how much it was then.
type Value = (i64, f64);

impl Curve {
    /// One that shares a plot with others, which are so many with it.
    pub(crate) fn one_of(lines: usize) -> Self {
        // Each part has two points, and the newest is one more. That is three
        // at the least, for a robot with hundreds of sensors as well.
        let most = ((MOST / lines).saturating_sub(1) / 2).max(1);
        Self {
            parts: Vec::new(),
            last: None,
            wide: 1,
            most,
        }
    }

    /// Takes the value after this step, which is later than the one before.
    pub(crate) fn note(&mut self, step: i64, value: f64) {
        let now = (step, value);
        self.last = Some(now);
        let wide = self.wide;
        match self.parts.last_mut() {
            Some(part) if part[0].0 / wide == step / wide => widen(part, [now; 2]),
            _ => self.parts.push([now; 2]),
        }
        while self.parts.len() > self.most {
            self.wide *= 2;
            let wide = self.wide;
            self.parts.dedup_by(|next, part| {
                let is_one = next[0].0 / wide == part[0].0 / wide;
                if is_one {
                    widen(part, *next);
                }
                is_one
            });
        }
    }

    /// Its points, in the order of time. The newest value is the last one.
    fn spots(&self, step: Duration) -> Vec<Spot> {
        let mut values = Vec::with_capacity(2 * self.parts.len() + 1);
        for [low, high] in &self.parts {
            let (first, second) = if low.0 <= high.0 {
                (low, high)
            } else {
                (high, low)
            };
            values.push(*first);
            values.push(*second);
        }
        values.extend(self.last);
        values.dedup_by_key(|(step, _)| *step);
        let spot = |(steps, value)| [(step * steps).as_secs(), value];
        values.into_iter().map(spot).collect()
    }
}

/// Takes a later part into this one.
fn widen([low, high]: &mut [Value; 2], [next_low, next_high]: [Value; 2]) {
    if next_low.1 < low.1 {
        *low = next_low;
    }
    if next_high.1 > high.1 {
        *high = next_high;
    }
}

/// How one robot drives, after every step.
#[derive(Clone, Debug)]
pub(crate) struct Drive {
    speed: [Curve; 2],
    turn: [Curve; 2],
    /// The speed and the turn that it was told last. It stands before that.
    told: [f64; 2],
}

impl Drive {
    pub(crate) fn new() -> Self {
        let two = || [Curve::one_of(2), Curve::one_of(2)];
        Self {
            speed: two(),
            turn: two(),
            told: [0.0; 2],
        }
    }

    pub(crate) fn is_told(&mut self, order: &Action) {
        self.told = match order {
            Action::Velocity(velocity) => {
                let along = [velocity.forward, velocity.sideways, velocity.up];
                [Vector3::from(along).norm(), velocity.turn]
            }
            _ => [0.0; 2],
        };
    }

    /// Takes how fast it goes and turns after this step.
    pub(crate) fn goes(&mut self, step: i64, speed: f64, turn: f64) {
        let [told_speed, told_turn] = self.told;
        for ([is, told], now) in [
            (&mut self.speed, [speed, told_speed]),
            (&mut self.turn, [turn, told_turn]),
        ] {
            is.note(step, now[0]);
            told.note(step, now[1]);
        }
    }
}

/// The plots of this robot up to now, and the points of their lines.
pub(crate) fn plots(
    watch: &Watch,
    stage: &Stage,
    robot: usize,
    clock: &Clock,
) -> (Vec<Plot>, Vec<Vec<Spot>>) {
    let (mut plots, mut all) = (Vec::new(), Vec::new());
    let (step, now) = (clock.step(), fact::seconds(clock.now()));
    let times = moments(now);
    let mut plot = |name, unit, lines: Vec<(Plotted, &Curve)>| {
        let (lines, spots): (Vec<_>, Vec<_>) = (lines.into_iter())
            .map(|(line, curve)| (line, curve.spots(step)))
            .unzip();
        // Nothing is something to see as well.
        let values = spots.iter().flatten().map(|[_, value]| *value);
        let [low, high] = values.fold([0.0; 2], |[low, high]: [f64; 2], value| {
            [low.smaller(value), high.larger(value)]
        });
        plots.push(Plot {
            name,
            unit,
            heights: ticks(low, high, 3),
            times: times.clone(),
            lines,
        });
        all.extend(spots);
    };

    let line = |name: &str, kind| Plotted {
        name: name.to_owned(),
        kind,
    };
    let Drive { speed, turn, .. } = &watch.robots[robot].drive;
    for (name, unit, [is, told]) in [("Speed", "m/s", speed), ("Turn", "rad/s", turn)] {
        let told = (line("ordered", Kind::Ordered), told);
        plot(name, unit, vec![(line("true", Kind::True), is), told]);
    }
    let sensors = stage.sensors.iter().zip(&watch.sensors);
    let sensors = sensors.filter(|(about, _)| about.robot == robot);
    let off = sensors.filter_map(|(about, sensor)| {
        let Off { kind, curve } = sensor.off.as_ref()?;
        Some((line(&about.name, *kind), curve))
    });
    let off: Vec<_> = off.collect();
    if !off.is_empty() {
        plot("Off the true place", "m", off);
    }
    (plots, all)
}

/// How far a sensor is off, if it tells a place.
#[derive(Clone, Debug)]
pub(crate) struct Off {
    kind: Kind,
    curve: Curve,
}

impl Off {
    /// One for each sensor of a robot, in their order.
    pub(crate) fn of(sensors: &[SensorSpec]) -> Vec<Option<Self>> {
        let kinds = sensors.iter().map(|spec| match spec.sensor {
            SensorModel::WheelOdometry(_) => Some(Kind::Counted),
            SensorModel::Gps(_) => Some(Kind::Measured),
            _ => None,
        });
        let count = kinds.clone().flatten().count();
        let curve = || Curve::one_of(count);
        kinds
            .map(|kind| {
                kind.map(|kind| Self {
                    kind,
                    curve: curve(),
                })
            })
            .collect()
    }

    /// Takes a reading that was measured after this step, when the sensor was
    /// at this place. Odometry counts from where the robot started. On the
    /// level alone, for a robot on wheels cannot count its height.
    pub(crate) fn reads(
        &mut self,
        step: i64,
        reading: &Reading,
        place: &Transform3,
        start: &Transform3,
    ) {
        let told = match reading {
            Reading::Odometry(odometry) => (*start * odometry.pose).translation,
            Reading::Position(fix) => fix.position.coords,
            _ => return,
        };
        self.curve
            .note(step, (told - place.translation).xy().norm());
    }
}

/// The round moments in so many seconds.
pub(crate) fn moments(length: f64) -> Vec<f64> {
    let all = ticks(0.0, length, 4).into_iter();
    all.filter(|time| *time <= length).collect()
}

/// Round numbers that are equally far apart, from `low` or just below to
/// `high` or just above. They are about so many, and two at the least.
fn ticks(low: f64, high: f64, count: usize) -> Vec<f64> {
    let rough = match high > low {
        true => (high - low) / count as f64,
        false => 1.0,
    };
    let mut size = 1.0;
    while size > rough {
        size /= 10.0;
    }
    while size * 10.0 <= rough {
        size *= 10.0;
    }
    let apart = [1.0, 2.0, 5.0, 10.0].map(|times| times * size);
    let apart = apart.into_iter().find(|apart| *apart >= rough);
    let apart = apart.unwrap_or(10.0 * size);
    let from = (low / apart).floor() as i64;
    let to = ((high / apart).ceil() as i64).max(from + 1);
    (from..=to).map(|number| number as f64 * apart).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_core::Rng;

    /// What a curve keeps of these values, by their steps.
    fn kept(curve: &Curve) -> Vec<Value> {
        let spots = curve.spots(Duration::from_hz(1)).into_iter();
        spots.map(|[step, value]| (step as i64, value)).collect()
    }

    #[test]
    fn a_curve_has_few_points_and_all_of_them_are_true() {
        let mut random = Rng::new(5);
        for lines in [1, 2, 3, 2_000] {
            let mut curve = Curve::one_of(lines);
            let values: Vec<f64> = (0..50_000).map(|_| random.uniform()).collect();
            for (step, value) in (1..).zip(&values) {
                curve.note(step, *value);
                if step % 997 != 0 {
                    continue;
                }
                let kept = kept(&curve);
                assert!(
                    kept.len() * lines <= MOST || kept.len() <= 3,
                    "{}",
                    kept.len()
                );
                let so_far = &values[..step as usize];
                let is_true = |(step, value): &Value| so_far[*step as usize - 1] == *value;
                assert!(kept.iter().all(is_true));
                assert!(kept.is_sorted_by(|one, next| one.0 < next.0));
                assert_eq!(kept.last(), Some(&(step, *value)));
                for better in [Float::smaller, Float::larger] {
                    let best = so_far.iter().copied().reduce(better);
                    assert_eq!(kept.iter().map(|(_, value)| *value).reduce(better), best);
                }
            }
        }
    }

    #[test]
    fn a_peak_of_one_step_stays_where_it_was() {
        let mut curve = Curve::one_of(2);
        for step in 1..=1_000_000 {
            curve.note(step, if step == 123_456 { 9.0 } else { 0.5 });
        }
        let kept = kept(&curve);
        assert!(kept.contains(&(123_456, 9.0)));
        assert!((200..=512).contains(&kept.len()), "{}", kept.len());
    }

    /// A sensor reads only now and then.
    #[test]
    fn what_comes_seldom_is_all_there_for_as_long_as_it_fits() {
        let mut curve = Curve::one_of(1);
        let all: Vec<_> = (1..=511)
            .map(|number| (50 * number, number as f64))
            .collect();
        for (step, value) in &all {
            curve.note(*step, *value);
        }
        assert_eq!(kept(&curve), all);
    }

    #[test]
    fn ticks_are_round_and_hold_all_there_is() {
        let of = |low, high, count| -> Vec<f32> {
            let ticks = ticks(low, high, count).into_iter();
            ticks.map(|tick| tick as f32).collect()
        };
        assert_eq!(of(0.0, 1.2, 3), [0.0, 0.5, 1.0, 1.5]);
        assert_eq!(of(-1.0, 0.5, 3), [-1.0, -0.5, 0.0, 0.5]);
        assert_eq!(of(-0.3, 0.0, 3), [-0.3, -0.2, -0.1, 0.0]);
        assert_eq!(of(0.0, 0.034, 3), [0.0, 0.02, 0.04]);
        assert_eq!(of(0.0, 12.4, 4), [0.0, 5.0, 10.0, 15.0]);
        assert_eq!(
            of(0.0, 3_600.0, 4),
            [0.0, 1_000.0, 2_000.0, 3_000.0, 4_000.0]
        );
        // One that stands still has a height as well.
        assert_eq!(of(0.0, 0.0, 3), [0.0, 1.0]);
    }
}
