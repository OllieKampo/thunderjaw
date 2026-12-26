use crate::{Error, Result};
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::fmt;

/// What one parameter is set to.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Value {
    Flag(bool),
    Whole(i64),
    Real(f64),
    Word(String),
}

/// One choice for every parameter, by name. It is plain data and can be read, saved and compared.
#[derive(Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Setting(BTreeMap<String, Value>);

impl Setting {
    pub fn new() -> Self { Self::default() }

    pub fn with(mut self, name: impl Into<String>, value: impl Into<Value>) -> Self {
        self.0.insert(name.into(), value.into());
        self
    }

    pub fn get(&self, name: &str) -> Option<&Value> { self.0.get(name) }
    pub fn iter(&self) -> impl Iterator<Item = (&str, &Value)> { self.0.iter().map(|(name, value)| (&**name, value)) }
    pub fn len(&self) -> usize { self.0.len() }
    pub fn is_empty(&self) -> bool { self.0.is_empty() }

    pub fn real(&self, name: &str) -> Result<f64> {
        match self.get(name) {
            Some(Value::Real(value)) => Ok(*value),
            Some(Value::Whole(value)) => Ok(*value as f64),
            other => Err(wrong(name, "a number", other)),
        }
    }
    pub fn whole(&self, name: &str) -> Result<i64> {
        match self.get(name) {
            Some(Value::Whole(value)) => Ok(*value),
            other => Err(wrong(name, "a whole number", other)),
        }
    }
    pub fn word(&self, name: &str) -> Result<&str> {
        match self.get(name) {
            Some(Value::Word(value)) => Ok(value),
            other => Err(wrong(name, "a word", other)),
        }
    }

    /// Fills a settings type of your own, field by field.
    pub fn to<S: DeserializeOwned>(&self) -> Result<S> {
        let unfit = |error: serde_json::Error| Error::Setting(error.to_string());
        serde_json::from_value(serde_json::to_value(self).map_err(unfit)?).map_err(unfit)
    }
}

fn wrong(name: &str, wanted: &str, found: Option<&Value>) -> Error {
    Error::Setting(match found {
        Some(value) => format!("{name} is {value}, which is not {wanted}"),
        None => format!("there is no parameter called {name:?}"),
    })
}

macro_rules! from {
    ($($kind:ty => $variant:ident),*) => { $(
        impl From<$kind> for Value { fn from(value: $kind) -> Self { Self::$variant(value.into()) } }
    )* };
}
from!(bool => Flag, i64 => Whole, i32 => Whole, u32 => Whole, f64 => Real, &str => Word, String => Word);

// Reals are compared as `total_cmp` does, so that a setting can be looked up in a map.
impl Ord for Value {
    fn cmp(&self, other: &Self) -> Ordering {
        match (self, other) {
            (Self::Flag(a), Self::Flag(b)) => a.cmp(b),
            (Self::Whole(a), Self::Whole(b)) => a.cmp(b),
            (Self::Real(a), Self::Real(b)) => a.total_cmp(b),
            (Self::Word(a), Self::Word(b)) => a.cmp(b),
            _ => self.rank().cmp(&other.rank()),
        }
    }
}
impl PartialOrd for Value {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> { Some(self.cmp(other)) }
}
impl PartialEq for Value {
    fn eq(&self, other: &Self) -> bool { self.cmp(other).is_eq() }
}
impl Eq for Value {}
impl Value {
    fn rank(&self) -> u8 {
        match self {
            Self::Flag(_) => 0,
            Self::Whole(_) => 1,
            Self::Real(_) => 2,
            Self::Word(_) => 3,
        }
    }
}

/// Four digits, which is more than a noisy score can tell apart. The record keeps them all.
impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Flag(value) => write!(f, "{value}"),
            Self::Whole(value) => write!(f, "{value}"),
            Self::Real(value) => write!(f, "{}", short(*value)),
            Self::Word(value) => write!(f, "{value}"),
        }
    }
}
pub(crate) fn short(value: f64) -> f64 { format!("{value:.3e}").parse().unwrap_or(value) }

impl fmt::Display for Setting {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, (name, value)) in self.0.iter().enumerate() {
            write!(f, "{}{name} {value}", if i > 0 { ", " } else { "" })?;
        }
        Ok(())
    }
}
