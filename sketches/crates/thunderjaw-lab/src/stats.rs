use crate::math::{exp, ln};
use crate::runner::in_order;
use crate::{Error, Limit, Objective, Result, Runner, Scores, Setting, Trial};
use std::fmt;
use std::ops::ControlFlow::{Break, Continue};
use std::ops::Range;

const SURE: f64 = 0.95; // of every range given here

/// What many runs of one setting say about a score.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Summary {
    pub runs: usize,
    pub mean: f64,
    /// Where the true mean is, 95% sure. Everything if there are fewer than two runs.
    pub low: f64,
    pub high: f64,
    /// How far one run is from the next, as a standard deviation.
    pub deviation: f64,
    pub least: f64,
    pub most: f64,
}

impl Summary {
    pub fn of(values: &[f64]) -> Self {
        let count = values.len() as f64;
        let mean = values.iter().sum::<f64>() / count;
        let deviation = (values.iter().map(|value| (value - mean) * (value - mean)).sum::<f64>() / (count - 1.0).max(1.0)).sqrt();
        let unsure = match values.len() {
            0 | 1 => f64::INFINITY,
            _ => student((1.0 + SURE) / 2.0, count - 1.0) * deviation / count.sqrt(),
        };
        let (least, most) = values.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| (a.min(*v), b.max(*v)));
        Self { runs: values.len(), mean, low: mean - unsure, high: mean + unsure, deviation, least, most }
    }
}

/// How much a score changes from one setting to another. Every run is compared with the one that
/// had the same seed, so what makes a run hard for both does not count.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Comparison {
    pub before: f64,
    pub after: f64,
    pub change: Summary,
}

impl Comparison {
    /// Over the runs that both have and neither failed.
    pub fn of(before: &Trial, after: &Trial, score: &str, runs: Range<u32>) -> Option<Self> {
        let one = |trial: &Trial, run: u32| {
            trial.runs.get(&run).filter(|run| run.failed.is_none()).and_then(|run| run.scores.get(score).copied())
        };
        let pairs: Vec<_> = runs.filter_map(|run| Some((one(before, run)?, one(after, run)?))).collect();
        (!pairs.is_empty()).then(|| Self::paired(&pairs))
    }

    pub fn paired(pairs: &[(f64, f64)]) -> Self {
        let mean = |side: fn(&(f64, f64)) -> f64| pairs.iter().map(side).sum::<f64>() / pairs.len() as f64;
        let change: Vec<_> = pairs.iter().map(|(before, after)| after - before).collect();
        Self { before: mean(|pair| pair.0), after: mean(|pair| pair.1), change: Summary::of(&change) }
    }

    /// Whether the change is more than luck: zero is outside its 95% range.
    pub fn sure(&self) -> bool { self.change.low > 0.0 || self.change.high < 0.0 }
}

impl fmt::Display for Comparison {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Summary { mean, low, high, runs, .. } = self.change;
        let [before, after, mean, low, high] = [self.before, self.after, mean, low, high].map(crate::setting::short);
        write!(f, "from {before} to {after}, a change of {mean} ({low} to {high}) over {runs} runs")?;
        if self.sure() { Ok(()) } else { write!(f, ", which may be luck") }
    }
}

/// A demo or a release passes with at most so many failures in so many runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rule {
    pub at_most: u32,
    pub of: u32,
}

/// How an acceptance check went.
#[derive(Clone, Debug, PartialEq)]
pub struct Acceptance {
    pub passed: bool,
    /// The seed of each run that failed, and why.
    pub failures: Vec<(u64, String)>,
    pub runs: u32,
}

impl Rule {
    /// How often something gets through that fails with this chance in every run. Worth a look
    /// before a rule is chosen: 3 in 100 lets through one in seven that fail 6 times in 100.
    pub fn lets_through(&self, chance: f64) -> f64 {
        if self.at_most >= self.of { 1.0 } else { beta(1.0 - chance, f64::from(self.of - self.at_most), f64::from(self.at_most + 1)) }
    }

    /// Runs a setting on seeds from `first` on. A run fails if it says so itself or if it breaks
    /// a limit. It ends early once there are too many failures.
    pub fn check(
        &self, runner: &Runner, objective: &(impl Objective + ?Sized), setting: &Setting, limits: &[Limit], first: u64,
    ) -> Result<Acceptance> {
        let work = |index: usize| {
            let seed = first + index as u64;
            let scores = objective.run(setting, seed).map(Scores::checked);
            scores.map_err(|problem| Error::Objective { setting: Box::new(setting.clone()), seed, problem })
        };
        let mut result = Acceptance { passed: false, failures: vec![], runs: 0 };
        let _ = in_order(runner.threads, self.of as usize, &work, &mut |index, scores| {
            result.runs += 1;
            result.failures.extend(why_failed(limits, &scores?)?.map(|why| (first + index as u64, why)));
            Ok(if result.failures.len() > self.at_most as usize { Break(()) } else { Continue(()) })
        })?;
        result.passed = result.failures.len() <= self.at_most as usize;
        Ok(result)
    }
}

fn why_failed(limits: &[Limit], scores: &Scores) -> Result<Option<String>> {
    if scores.failed.is_some() {
        return Ok(scores.failed.clone());
    }
    for limit in limits {
        if limit.excess(scores).ok_or_else(|| Error::NoSuchScore(limit.score.clone()))? > 0.0 {
            return Ok(Some(format!("{} is {}", limit.score, scores.scores[&limit.score])));
        }
    }
    Ok(None)
}

impl Acceptance {
    /// Between which chances of failing the truth lies, 95% sure. Clopper and Pearson (1934).
    /// Only roughly so for a check that ended early.
    pub fn chance(&self) -> (f64, f64) {
        let (failed, runs) = (self.failures.len() as f64, f64::from(self.runs));
        let tail = (1.0 - SURE) / 2.0;
        let low = if failed == 0.0 { 0.0 } else { solve(|p| beta(p, failed, runs - failed + 1.0), tail) };
        let high = if failed == runs { 1.0 } else { solve(|p| beta(p, failed + 1.0, runs - failed), 1.0 - tail) };
        (low, high)
    }
}

/// The value that a number from Student's distribution stays under with this chance.
fn student(chance: f64, freedom: f64) -> f64 {
    // For t = √(freedom·(1/x − 1)), the two tails beyond ±t hold beta(x, freedom/2, 1/2).
    let x = solve(|x| beta(x, freedom / 2.0, 0.5), 2.0 * (1.0 - chance));
    (freedom * (1.0 / x - 1.0)).sqrt()
}

/// Where a rising function on 0 to 1 reaches a value.
fn solve(f: impl Fn(f64) -> f64, wanted: f64) -> f64 {
    let (mut low, mut high) = (0.0, 1.0);
    for _ in 0..60 {
        let middle = 0.5 * (low + high);
        if f(middle) < wanted { low = middle } else { high = middle }
    }
    0.5 * (low + high)
}

/// The regularised incomplete beta function, by its continued fraction. Lentz (1976).
fn beta(x: f64, a: f64, b: f64) -> f64 {
    if x <= 0.0 { return 0.0 }
    if x >= 1.0 { return 1.0 }
    if x > (a + 1.0) / (a + b + 2.0) {
        return 1.0 - beta(1.0 - x, b, a); // where the fraction settles faster
    }
    let front = exp(ln_gamma(a + b) - ln_gamma(a) - ln_gamma(b) + a * ln(x) + b * ln(1.0 - x)) / a;
    let safe = |v: f64| if v.abs() < 1e-300 { 1e-300 } else { v };
    let (mut c, mut d) = (1.0, 1.0 / safe(1.0 - (a + b) * x / (a + 1.0)));
    let mut sum = d;
    for m in 1..500 {
        let m = f64::from(m);
        let even = m * (b - m) * x / ((a + 2.0 * m - 1.0) * (a + 2.0 * m));
        let odd = -(a + m) * (a + b + m) * x / ((a + 2.0 * m) * (a + 2.0 * m + 1.0));
        let mut change = 1.0;
        for term in [even, odd] {
            d = 1.0 / safe(1.0 + term * d);
            c = safe(1.0 + term / c);
            change = c * d;
            sum *= change;
        }
        if (change - 1.0).abs() < 1e-15 { break }
    }
    front * sum
}

/// Lanczos (1964), with the numbers for g = 7 and nine terms.
fn ln_gamma(x: f64) -> f64 {
    const TERMS: [f64; 8] = [
        676.5203681218851, -1259.1392167224028, 771.323_428_777_653_1, -176.615_029_162_140_6, 12.507343278686905,
        -0.13857109526572012, 9.984_369_578_019_572e-6, 1.5056327351493116e-7,
    ];
    let x = x - 1.0;
    let sum = TERMS.iter().enumerate().fold(0.999_999_999_999_809_9, |sum, (i, term)| sum + term / (x + i as f64 + 1.0));
    let t = x + 7.5;
    0.5 * ln(2.0 * std::f64::consts::PI) + (x + 0.5) * ln(t) - t + ln(sum)
}
