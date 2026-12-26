use crate::math::{exp, ln};
use crate::{Error, Result, Setting, Value};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Which values a parameter may take. Both ends are allowed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum Param {
    Real([f64; 2]),
    /// For a number whose size is unknown: 0.01 to 0.1 gets as much attention as 1 to 10.
    Log([f64; 2]),
    Whole([i64; 2]),
    /// Things with no order between them, or a few values picked by hand.
    OneOf(Vec<Value>),
}

/// Every parameter with its values. Kept in the order of the names, so that a space from a file
/// and one from code give the same experiment.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Space(BTreeMap<String, Param>);

impl Space {
    pub fn new() -> Self { Self::default() }

    pub fn with(mut self, name: impl Into<String>, param: Param) -> Self {
        self.0.insert(name.into(), param);
        self
    }
    pub fn real(self, name: &str, from: f64, to: f64) -> Self { self.with(name, Param::Real([from, to])) }
    pub fn log(self, name: &str, from: f64, to: f64) -> Self { self.with(name, Param::Log([from, to])) }
    pub fn whole(self, name: &str, from: i64, to: i64) -> Self { self.with(name, Param::Whole([from, to])) }
    pub fn one_of(self, name: &str, values: impl IntoIterator<Item = impl Into<Value>>) -> Self {
        self.with(name, Param::OneOf(values.into_iter().map(Into::into).collect()))
    }

    pub fn len(&self) -> usize { self.0.len() }
    pub fn is_empty(&self) -> bool { self.0.is_empty() }
    pub fn iter(&self) -> impl Iterator<Item = (&str, &Param)> { self.0.iter().map(|(name, param)| (&**name, param)) }

    /// A search works with numbers from 0 to 1, one for each parameter. This makes them a setting.
    pub fn setting(&self, place: &[f64]) -> Setting {
        let mut setting = Setting::new();
        for ((name, param), u) in self.iter().zip(place) {
            setting = setting.with(name, param.value(*u));
        }
        setting
    }

    /// The way back. It refuses a setting that is not in the space.
    pub fn place(&self, setting: &Setting) -> Result<Vec<f64>> {
        if let Some((extra, _)) = setting.iter().find(|(name, _)| !self.0.contains_key(*name)) {
            return Err(Error::Setting(format!("the space has no parameter called {extra:?}")));
        }
        self.iter()
            .map(|(name, param)| {
                let value = setting.get(name).ok_or_else(|| Error::Setting(format!("{name} is not set")))?;
                param.place(value).ok_or_else(|| Error::Setting(format!("{name} cannot be {value}")))
            })
            .collect()
    }

    pub(crate) fn check(&self) -> Result<()> {
        for (name, param) in self.iter() {
            let sound = match param {
                Param::Real([from, to]) => from < to && (to - from).is_finite(),
                Param::Log([from, to]) => *from > 0.0 && from < to && to.is_finite(),
                Param::Whole([from, to]) => from < to,
                Param::OneOf(values) => !values.is_empty(),
            };
            if !sound {
                return Err(Error::Space(format!("{name} has no values to choose from: {param:?}")));
            }
        }
        Ok(())
    }
}

impl Param {
    /// How many values there are, where they can be counted.
    pub fn count(&self) -> Option<u64> {
        match self {
            Self::Real(_) | Self::Log(_) => None,
            Self::Whole([from, to]) => Some(from.abs_diff(*to) + 1),
            Self::OneOf(values) => Some(values.len() as u64),
        }
    }

    fn value(&self, u: f64) -> Value {
        // Each of `count` values gets an equal piece of the way from 0 to 1.
        let piece = |count: u64| ((u * count as f64) as u64).min(count - 1);
        match self {
            Self::Real([from, to]) => (from + (to - from) * u).clamp(*from, *to).into(),
            Self::Log([from, to]) => exp(ln(*from) + (ln(*to) - ln(*from)) * u).clamp(*from, *to).into(),
            Self::Whole([from, to]) => Value::Whole(from + piece(from.abs_diff(*to) + 1) as i64),
            Self::OneOf(values) => values[piece(values.len() as u64) as usize].clone(),
        }
    }

    fn place(&self, value: &Value) -> Option<f64> {
        let number = match value {
            Value::Real(value) => Some(*value),
            Value::Whole(value) => Some(*value as f64),
            _ => None,
        };
        let middle = |index: usize, count: u64| (index as f64 + 0.5) / count as f64;
        match self {
            Self::Real([from, to]) => number.map(|v| (v - from) / (to - from)),
            Self::Log([from, to]) => number.filter(|v| *v > 0.0).map(|v| (ln(v) - ln(*from)) / (ln(*to) - ln(*from))),
            Self::Whole([from, to]) => match value {
                Value::Whole(v) if v >= from && v <= to => Some(middle((v - from) as usize, from.abs_diff(*to) + 1)),
                _ => None,
            },
            Self::OneOf(values) => values.iter().position(|v| v == value).map(|i| middle(i, values.len() as u64)),
        }
        .filter(|u| (0.0..=1.0).contains(u))
    }
}
