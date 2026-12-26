//! `thunderjaw.cloud`. Many points go in and come out as NumPy arrays, in one call.
use crate::convert::{self, ArrayLike, Placed, array2, vector3};
use crate::core::{PointCloud, Rng, Transform3};
use crate::sensors::{DepthImage, Detection, LaserScan};
use numpy::{PyArray1, PyArray2, ToPyArray, ndarray::Array2, prelude::*};
use pyo3::{exceptions::PyValueError, prelude::*};
use std::sync::Arc;
use thunderjaw_cloud as tc;
use thunderjaw_core::{Point3, Twist3, Vector3};

/// What Python finds in this area.
#[pymodule(name = "cloud")]
pub mod area {
    #[pymodule_export]
    use super::{CloudIndex, Cluster, Clusters, Icp, Normals, OnPlane, Plane, PlaneFit, RadiusOutliers, Registration, StatisticalOutliers, ToScan, Voxels, depth_to_cloud, scan_to_cloud, steady};
}

fn raise(error: tc::Error) -> PyErr { PyValueError::new_err(error.to_string()) }

/// Numbers of points, as NumPy takes them to pick rows.
type Numbers<'py> = Bound<'py, PyArray1<i64>>;
type Rows<'py> = Bound<'py, PyArray2<f64>>;
fn numbers<'py>(py: Python<'py>, points: &[u32]) -> Numbers<'py> { PyArray1::from_iter(py, points.iter().map(|&i| i64::from(i))) }

// --- the index

/// A cloud that can be asked which of its points are near a place. Shared, so handing it on is free.
#[pyclass(frozen, module = "thunderjaw.cloud")]
pub struct CloudIndex(pub Arc<tc::CloudIndex>);

#[pymethods]
impl CloudIndex {
    #[new]
    fn new(py: Python<'_>, cloud: &PointCloud) -> PyResult<Self> {
        py.detach(|| tc::CloudIndex::new(cloud.0.clone())).map(|index| Self(Arc::new(index))).map_err(raise)
    }
    #[getter]
    fn cloud(&self) -> PointCloud { PointCloud(self.0.cloud().clone()) }
    fn __len__(&self) -> usize { self.0.cloud().len() }

    /// For each row of `places`, the numbers of its nearest points and how far they are, the nearest
    /// first: two arrays with a row for each place. Where there are fewer, -1 and infinity.
    #[pyo3(signature = (places, count = 1, *, within = f64::INFINITY))]
    fn nearest<'py>(&self, py: Python<'py>, places: ArrayLike<'py>, count: usize, within: f64) -> PyResult<(Bound<'py, PyArray2<i64>>, Rows<'py>)> {
        let places = points(&places)?;
        let (mut found, mut far) = (Array2::from_elem((places.len(), count), -1), Array2::from_elem((places.len(), count), f64::INFINITY));
        py.detach(|| for (row, place) in places.iter().enumerate() {
            for (column, near) in self.0.nearest_few(place, count, within).into_iter().enumerate() {
                (found[[row, column]], far[[row, column]]) = (i64::from(near.point), near.distance);
            }
        });
        Ok((found.to_pyarray(py), far.to_pyarray(py)))
    }

    /// The numbers of all points within a distance of one place, the nearest first.
    fn within<'py>(&self, py: Python<'py>, place: ArrayLike<'_>, distance: f64) -> PyResult<Numbers<'py>> {
        let near = self.0.within(&vector3(&place)?.into(), distance);
        Ok(numbers(py, &near.iter().map(|near| near.point).collect::<Vec<_>>()))
    }
}

fn points(from: &ArrayLike<'_>) -> PyResult<Vec<Point3<f64>>> {
    let [_, 3] = *from.shape() else { return Err(PyValueError::new_err(format!("expected N rows of 3 numbers, got shape {:?}", from.shape()))) };
    Ok(from.as_array().rows().into_iter().map(|row| Point3::new(row[0], row[1], row[2])).collect())
}

// --- filters and normals

/// Settings show what they hold, and compare by it.
macro_rules! settings {
    ($($name:ident)*) => { $(
        #[pyclass(frozen, eq, module = "thunderjaw.cloud")]
        #[derive(Clone, PartialEq)]
        pub struct $name(tc::$name);
    )* };
}
settings!(Voxels StatisticalOutliers RadiusOutliers Normals PlaneFit Clusters Icp ToScan);

#[pymethods]
impl Voxels {
    #[new]
    #[pyo3(signature = (size = 0.1))]
    fn new(size: f64) -> Self { Self(tc::Voxels { size }) }
    fn thin(&self, py: Python<'_>, cloud: &PointCloud) -> PyResult<PointCloud> {
        py.detach(|| self.0.thin(&cloud.0)).map(PointCloud).map_err(raise)
    }
}

#[pymethods]
impl StatisticalOutliers {
    #[new]
    #[pyo3(signature = (neighbours = 10, spread = 2.0))]
    fn new(neighbours: usize, spread: f64) -> Self { Self(tc::StatisticalOutliers { neighbours, spread }) }
    fn keep<'py>(&self, py: Python<'py>, index: &CloudIndex) -> PyResult<Numbers<'py>> {
        Ok(numbers(py, &py.detach(|| self.0.keep(&index.0)).map_err(raise)?))
    }
}

#[pymethods]
impl RadiusOutliers {
    #[new]
    #[pyo3(signature = (radius = 0.05, *, per_metre = 0.04, least = 3))]
    fn new(radius: f64, per_metre: f64, least: usize) -> Self { Self(tc::RadiusOutliers { radius, per_metre, least }) }
    fn keep<'py>(&self, py: Python<'py>, index: &CloudIndex) -> PyResult<Numbers<'py>> {
        Ok(numbers(py, &py.detach(|| self.0.keep(&index.0)).map_err(raise)?))
    }
}

#[pymethods]
impl Normals {
    #[new]
    #[pyo3(signature = (neighbours = 20, *, reach = 1.0, sure = 0.05, flat = false))]
    fn new(neighbours: usize, reach: f64, sure: f64, flat: bool) -> Self { Self(tc::Normals { neighbours, reach, sure, flat }) }
    /// A row for each point. Zeros where the points around do not tell.
    fn estimate<'py>(&self, py: Python<'py>, index: &CloudIndex) -> PyResult<Rows<'py>> {
        let normals = py.detach(|| self.0.estimate(&index.0)).map_err(raise)?;
        let rows: &[[f64; 3]] = bytemuck::cast_slice(&normals);
        Ok(rows.as_flattened().to_pyarray(py).reshape([rows.len(), 3])?)
    }
    /// The same index, with normals in its cloud.
    fn add_to(&self, py: Python<'_>, index: &CloudIndex) -> PyResult<CloudIndex> {
        py.detach(|| {
            let mut index = (*index.0).clone();
            self.0.add_to(&mut index)?;
            Ok(CloudIndex(Arc::new(index)))
        }).map_err(raise)
    }
}

// --- planes and clusters

#[pyclass(frozen, eq, module = "thunderjaw.cloud")]
#[derive(Clone, PartialEq)]
pub struct Plane(tc::Plane);
#[pymethods]
impl Plane {
    #[getter]
    fn normal<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.normal.as_slice().to_pyarray(py) }
    #[getter]
    fn offset(&self) -> f64 { self.0.offset }
    /// How high above it each row of `places` is.
    fn height<'py>(&self, py: Python<'py>, places: ArrayLike<'_>) -> PyResult<Bound<'py, PyArray1<f64>>> {
        Ok(PyArray1::from_iter(py, points(&places)?.iter().map(|place| self.0.height(place))))
    }
}

#[pyclass(frozen, module = "thunderjaw.cloud")]
pub struct OnPlane(tc::OnPlane);
#[pymethods]
impl OnPlane {
    #[getter]
    fn plane(&self) -> Plane { Plane(self.0.plane) }
    #[getter]
    fn points<'py>(&self, py: Python<'py>) -> Numbers<'py> { numbers(py, &self.0.points) }
}

#[pymethods]
impl PlaneFit {
    /// `facing` is a direction and how far off it the plane's normal may be, in rad.
    #[new]
    #[pyo3(signature = (distance = 0.05, *, tries = 1000, facing = None))]
    fn new(distance: f64, tries: u32, facing: Option<([f64; 3], f64)>) -> Self {
        let facing = facing.map(|(direction, within)| tc::Facing { direction: direction.into(), within });
        Self(tc::PlaneFit { distance, tries, facing })
    }
    /// The settings for what a robot can stand on, in a cloud whose z axis points up.
    #[staticmethod]
    fn ground() -> Self { Self(tc::PlaneFit::ground()) }
    fn find(&self, py: Python<'_>, cloud: &PointCloud, rng: &Rng) -> PyResult<Option<OnPlane>> {
        py.detach(|| self.0.find(&cloud.0, &mut rng.lock())).map(|found| found.map(OnPlane)).map_err(raise)
    }
}

#[pyclass(frozen, module = "thunderjaw.cloud")]
pub struct Cluster(tc::Cluster);
#[pymethods]
impl Cluster {
    #[getter]
    fn points<'py>(&self, py: Python<'py>) -> Numbers<'py> { numbers(py, &self.0.points) }
    /// The lowest and the highest corner of a box around the points.
    #[getter]
    fn bounds<'py>(&self, py: Python<'py>) -> Rows<'py> {
        let tj = self.0.bounds;
        PyArray2::from_vec2(py, &[tj.low, tj.high].map(|corner| corner.coords.as_slice().to_vec())).expect("two rows of three")
    }
    #[getter]
    fn detection(&self) -> Detection { Detection(self.0.detection) }
}

#[pymethods]
impl Clusters {
    #[new]
    #[pyo3(signature = (step = 0.2, *, per_metre = 0.03, least = 5))]
    fn new(step: f64, per_metre: f64, least: usize) -> Self {
        Self(tc::Clusters { step, per_metre, least })
    }
    fn find(&self, py: Python<'_>, index: &CloudIndex) -> PyResult<Vec<Cluster>> {
        Ok(py.detach(|| self.0.find(&index.0)).map_err(raise)?.into_iter().map(Cluster).collect())
    }
}

// --- one cloud onto another

#[pyclass(frozen, eq, module = "thunderjaw.cloud")]
#[derive(Clone, PartialEq)]
pub struct Registration(tc::Registration);
#[pymethods]
impl Registration {
    #[new]
    fn new(guess: Placed) -> Self { Self(tc::Registration::new(guess.0)) }
    #[getter]
    fn fixed_to_moving(&self) -> Transform3 { Transform3(self.0.fixed_to_moving) }
    #[getter]
    fn overlap(&self) -> f64 { self.0.overlap }
    #[getter]
    fn error(&self) -> f64 { self.0.error }
    #[getter]
    fn grip<'py>(&self, py: Python<'py>) -> Rows<'py> { array2(py, &self.0.grip) }
    #[getter]
    fn loose(&self) -> u32 { self.0.loose }
    #[getter]
    fn steps(&self) -> u32 { self.0.steps }
    #[getter]
    fn settled(&self) -> bool { self.0.settled }
    fn covariance<'py>(&self, py: Python<'py>, deviation: f64) -> Option<Rows<'py>> { Some(array2(py, &self.0.covariance(deviation)?)) }
    fn flat_covariance<'py>(&self, py: Python<'py>, deviation: f64) -> Option<Rows<'py>> { Some(array2(py, &self.0.flat_covariance(deviation)?)) }
}

#[pymethods]
impl Icp {
    #[new]
    #[pyo3(signature = (pairing = "point_to_plane", *, reach = 1.0, close = 0.2, steps = 50, tolerance = 1e-4, hold = 0.01))]
    fn new(pairing: &str, reach: f64, close: f64, steps: u32, tolerance: f64, hold: f64) -> PyResult<Self> {
        let pairing = match pairing {
            "point_to_plane" => tc::Pairing::PointToPlane,
            "point_to_point" => tc::Pairing::PointToPoint,
            other => return Err(PyValueError::new_err(format!("a pairing is \"point_to_plane\" or \"point_to_point\", not {other:?}"))),
        };
        Ok(Self(tc::Icp { pairing, reach, close, steps, tolerance, hold }))
    }
    fn align(&self, py: Python<'_>, moving: &PointCloud, fixed: &CloudIndex, guess: Placed) -> PyResult<Registration> {
        py.detach(|| self.0.align(&moving.0, &*fixed.0, guess.0)).map(Registration).map_err(raise)
    }
    /// One step on, for whoever wants to watch.
    fn step(&self, py: Python<'_>, moving: &PointCloud, fixed: &CloudIndex, now: &Registration) -> PyResult<Registration> {
        let mut next = now.0;
        py.detach(|| self.0.step(&moving.0, &*fixed.0, &mut next)).map_err(raise)?;
        Ok(Registration(next))
    }
}

// --- conversions

#[pyfunction]
#[pyo3(signature = (scan, *, every = 1, nearest = 0.0, furthest = f64::INFINITY))]
fn scan_to_cloud(scan: &LaserScan, every: u32, nearest: f64, furthest: f64) -> PyResult<PointCloud> {
    tc::scan_to_cloud(&scan.0, &tc::Sampling { every, nearest, furthest }).map(PointCloud).map_err(raise)
}

#[pyfunction]
#[pyo3(signature = (image, *, every = 1, nearest = 0.0, furthest = f64::INFINITY))]
fn depth_to_cloud(image: &DepthImage, every: u32, nearest: f64, furthest: f64) -> PyResult<PointCloud> {
    tc::depth_to_cloud(&image.0, &tc::Sampling { every, nearest, furthest }).map(PointCloud).map_err(raise)
}

/// Undoes the bend of a sweep. The velocity is the sensor's own, in m/s and rad/s.
#[pyfunction]
fn steady(cloud: &PointCloud, linear: ArrayLike<'_>, angular: ArrayLike<'_>) -> PyResult<PointCloud> {
    let velocity: Twist3<f64> = Twist3 { linear: vector3(&linear)?, angular: vector3(&angular)? };
    tc::steady(&cloud.0, &velocity).map(PointCloud).map_err(raise)
}

#[pymethods]
impl ToScan {
    #[new]
    #[pyo3(signature = (beams = 360, *, low = 0.15, high = 0.8, steepest = 0.5, max_range = 20.0))]
    fn new(beams: u32, low: f64, high: f64, steepest: f64, max_range: f64) -> Self { Self(tc::ToScan { beams, low, high, steepest, max_range }) }
    fn scan(&self, cloud: &PointCloud, level_to_sensor: Placed) -> PyResult<LaserScan> {
        self.0.scan(&cloud.0, &level_to_sensor.0).map(LaserScan).map_err(raise)
    }
}

/// Points and all else that is known about them, from NumPy.
pub fn cloud(
    given: &ArrayLike<'_>, normals: Option<ArrayLike<'_>>, intensity: Option<ArrayLike<'_>>, ages: Option<ArrayLike<'_>>, seen_from: [f64; 3],
) -> PyResult<thunderjaw_core::PointCloud> {
    let list = |values: ArrayLike<'_>| convert::vector(&values).map(|values| values.as_slice().to_vec());
    let cloud = thunderjaw_core::PointCloud {
        points: points(given)?,
        normals: normals.map(|rows| points(&rows)).transpose()?.map(|rows| rows.into_iter().map(|row| -> Vector3<f64> { row.coords }).collect()),
        intensity: intensity.map(list).transpose()?,
        ages: ages.map(list).transpose()?,
        seen_from: seen_from.into(),
    };
    cloud.validate().map_err(convert::raise)?;
    Ok(cloud)
}
