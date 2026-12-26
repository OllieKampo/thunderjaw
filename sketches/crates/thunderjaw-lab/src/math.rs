//! From `libm` through nalgebra and not from the system, so that every machine searches alike.
use nalgebra::ComplexField;

pub fn ln(x: f64) -> f64 { ComplexField::ln(x) }
pub fn exp(x: f64) -> f64 { ComplexField::exp(x) }
pub fn pow(x: f64, by: f64) -> f64 { ComplexField::powf(x, by) }
