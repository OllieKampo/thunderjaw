use serde::{Deserialize, Serialize};
use super::{Beam, Scene, Sensor};
use crate::Result;
use thunderjaw_core::{CameraIntrinsics, DepthImage, Float, Rng, Vector3};

/// One ray for each pixel. It looks along its x axis like every other sensor, and a depth is
/// the distance along that axis, not along the ray.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct DepthCamera<T: Float = f64> {
    pub camera: CameraIntrinsics<T>,
    pub min_depth: T,
    pub max_depth: T,
    pub noise: T, // m at a depth of 1 m. It grows with the square: Khoshelham and Elberink (2012)
}

impl<T: Float> Default for DepthCamera<T> {
    /// 80 by 60 pixels and 60° wide. Small, because every pixel is a ray.
    fn default() -> Self {
        let l = T::lit;
        let camera = CameraIntrinsics::from_width(80, 60, l(60.0_f64.to_radians()));
        Self { camera, min_depth: l(0.3), max_depth: l(6.0), noise: l(0.0015) }
    }
}

impl<T: Float> Sensor<T> for DepthCamera<T> {
    type Output = DepthImage<T>;
    type State = ();

    fn sense(
        &self,
        _: &mut (),
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        _: Option<&mut Rng>,
    ) -> Result<Option<DepthImage<T>>> {
        let from = scene.pose();
        let CameraIntrinsics { width, height, .. } = self.camera;
        let mut depths = Vec::with_capacity((width * height) as usize);
        for (row, column) in (0..height).flat_map(|r| (0..width).map(move |c| (r, c))) {
            let along: Vector3<T> = self.camera.ray(T::lit(f64::from(column)), T::lit(f64::from(row)));
            let length = along.norm(); // for one metre of depth
            let (min_range, max_range) = (self.min_depth, self.max_depth);
            let beam = Beam { min_range, max_range: max_range * length, noise: self.noise };
            let depth = beam.cast(scene, &from, along / length).map(|hit| hit.range / length);
            let error = noise.gaussian(T::zero(), self.noise);
            let error = error * depth.map_or(T::zero(), |depth| depth * depth);
            depths.push(Beam { max_range, ..beam }.read(depth, error));
        }
        Ok(Some(DepthImage { camera: self.camera, depths }))
    }
}
