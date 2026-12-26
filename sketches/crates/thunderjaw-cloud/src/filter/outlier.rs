use crate::{CloudIndex, Result, error::check};
use thunderjaw_core::Float;

/// Keeps the points whose neighbours are about as near as those of the others. Rusu and others
/// (2008). One limit holds for the whole cloud, so the far end of a lidar's cloud goes too.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct StatisticalOutliers<T: Float = f64> {
    pub neighbours: usize,
    /// How many standard deviations above the average distance a point may lie.
    pub spread: T,
}

impl<T: Float> Default for StatisticalOutliers<T> {
    fn default() -> Self { Self { neighbours: 10, spread: T::lit(2.0) } }
}

impl<T: Float> StatisticalOutliers<T> {
    /// The points to keep, by number.
    pub fn keep(&self, index: &CloudIndex<T>) -> Result<Vec<u32>> {
        check(self.neighbours > 0, "a point is judged by at least one neighbour")?;
        check(self.spread >= T::zero(), "the spread allowed is not below zero")?;
        let mut found = vec![];
        let apart: Vec<T> = index.cloud().points.iter().map(|point| {
            // Each point finds itself first.
            index.look_few(point, self.neighbours + 1, T::INFINITY, &mut found);
            let sum = found.iter().fold(T::zero(), |sum, (far, _)| sum + far.sqrt());
            sum / T::lit((found.len().max(2) - 1) as f64)
        }).collect();
        let count = T::lit(apart.len().max(1) as f64);
        let mean = apart.iter().fold(T::zero(), |sum, &far| sum + far) / count;
        let variance = apart.iter().fold(T::zero(), |sum, &far| sum + (far - mean) * (far - mean)) / count;
        let limit = mean + self.spread * variance.sqrt();
        Ok(numbers(&apart, |&far| far <= limit))
    }
}

/// Keeps the points that have company. The beams of a lidar spread out, so the radius can grow
/// with the distance from the sensor. Charron and others (2018), who clear snow with it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct RadiusOutliers<T: Float = f64> {
    pub radius: T,    // m
    pub per_metre: T, // m more for every metre from the sensor
    pub least: usize, // other points within it
}

impl<T: Float> Default for RadiusOutliers<T> {
    fn default() -> Self { Self { radius: T::lit(0.05), per_metre: T::lit(0.04), least: 3 } }
}

impl<T: Float> RadiusOutliers<T> {
    /// The points to keep, by number.
    pub fn keep(&self, index: &CloudIndex<T>) -> Result<Vec<u32>> {
        check(self.radius >= T::zero() && self.per_metre >= T::zero(), "a radius is not below zero")?;
        let mut found = vec![];
        let company: Vec<usize> = index.cloud().points.iter().map(|point| {
            // Looking for enough and no more is quicker than counting all.
            index.look_few(point, self.least + 1, self.radius + self.per_metre * index.range(point), &mut found);
            found.len().max(1) - 1
        }).collect();
        Ok(numbers(&company, |&company| company >= self.least))
    }
}

fn numbers<V>(all: &[V], good: impl Fn(&V) -> bool) -> Vec<u32> {
    (0..all.len() as u32).filter(|&i| good(&all[i as usize])).collect()
}
