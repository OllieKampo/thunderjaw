use crate::convert::{self, ArrayLike, FrameError, Placed, raise};
use numpy::ndarray::Array2;
use numpy::{AllowTypeChange, IntoPyArray, PyArray1, PyArray2, PyArrayDyn, PyArrayLike1, ToPyArray, prelude::*};
use pyo3::{exceptions::{PyIndexError, PyValueError}, prelude::*};
use std::sync::{Mutex, PoisonError};
use thunderjaw_core as tj;

/// What Python finds in this area.
#[pymodule(name = "core")]
pub mod area {
    #[pymodule_export]
    use super::{FrameError, FrameTree, Path, PointCloud, Rng, Shape, Transform3};
}

/// What a solid looks like: `Shape.box((0.4, 0.3, 0.2))`, `Shape.sphere(0.1)`. A cylinder and a
/// capsule stand along z, and the height of a capsule counts its round ends.
#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.core")]
#[derive(Clone, Copy, PartialEq)]
pub struct Shape(pub tj::Shape);

#[pymethods]
impl Shape {
    #[staticmethod]
    #[pyo3(name = "box")]
    fn block(size: ArrayLike<'_>) -> PyResult<Self> { Ok(Self(tj::Shape::Box { size: convert::vector3(&size)? })) }
    #[staticmethod]
    fn sphere(radius: f64) -> Self { Self(tj::Shape::Sphere { radius }) }
    #[staticmethod]
    fn cylinder(radius: f64, height: f64) -> Self { Self(tj::Shape::Cylinder { radius, height }) }
    #[staticmethod]
    fn capsule(radius: f64, height: f64) -> Self { Self(tj::Shape::Capsule { radius, height }) }
    fn __repr__(&self) -> String { format!("{:?}", self.0) }
}

/// A value: frozen, compared by value, shared between threads freely.
#[pyclass(frozen, eq, module = "thunderjaw.core")]
#[derive(Clone, Copy, PartialEq)]
pub struct Transform3(pub tj::Transform3<f64>);

#[pymethods]
impl Transform3 {
    #[staticmethod]
    fn identity() -> Self {
        Self(tj::Transform3::identity())
    }

    #[staticmethod]
    fn from_translation(x: f64, y: f64, z: f64) -> Self {
        Self(tj::Transform3::from_translation(x, y, z))
    }

    #[staticmethod]
    #[pyo3(signature = (yaw, pitch, roll, translation = None))]
    fn from_yaw_pitch_roll(
        yaw: f64,
        pitch: f64,
        roll: f64,
        translation: Option<ArrayLike<'_>>,
    ) -> PyResult<Self> {
        let translation = translation.map_or(Ok(tj::Vector3::zeros()), |t| convert::vector3(&t))?;
        let rotation = tj::Rotation::from_euler_angles(roll, pitch, yaw);
        Ok(Self(tj::Transform3::new(rotation, translation)))
    }

    /// From a 4×4 matrix. One that does more than turn and shift is refused.
    #[staticmethod]
    fn from_matrix(matrix: ArrayLike<'_>) -> PyResult<Self> {
        convert::transform(&matrix).map(Self)
    }

    fn __mul__(&self, next: Placed) -> Self {
        Self(self.0 * next.0)
    }

    fn inverse(&self) -> Self {
        Self(self.0.inverse())
    }

    /// One point, or an N×3 array of them.
    fn to_parent<'py>(
        &self,
        py: Python<'py>,
        points: ArrayLike<'py>,
    ) -> PyResult<Bound<'py, PyArrayDyn<f64>>> {
        convert::map_points(py, &points, |p| self.0.to_parent(p))
    }

    #[getter]
    fn translation<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.0.translation.as_slice().to_pyarray(py)
    }

    /// The 4×4 matrix.
    #[getter]
    fn matrix<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> {
        let m = tj_matrix(&self.0);
        numpy::ndarray::Array2::from_shape_fn((4, 4), |(r, c)| m[(r, c)]).to_pyarray(py)
    }
    // to_child, direction_to_*, interpolate, exp, log, plus, minus, __repr__, __reduce__
}

fn tj_matrix(t: &tj::Transform3<f64>) -> tj::Matrix<f64, 4, 4> {
    let mut m = t.rotation.to_homogeneous();
    m.fixed_view_mut::<3, 1>(0, 3).copy_from(&t.translation);
    m
}

/// A thing with state: `&self` and a lock inside, so it is safe without the GIL.
#[pyclass(frozen, module = "thunderjaw.core")]
pub struct Rng(Mutex<tj::Rng>);

#[pymethods]
impl Rng {
    #[new]
    fn new(seed: u64) -> Self {
        Self(Mutex::new(tj::Rng::new(seed)))
    }

    fn child(&self, index: u64) -> Self {
        Self(Mutex::new(self.lock().child(index)))
    }

    fn gaussian(&self, mean: f64, deviation: f64) -> f64 {
        self.lock().gaussian(mean, deviation)
    }

    /// The bulk form: the same numbers as `count` single calls, in one call.
    fn gaussian_array<'py>(
        &self,
        py: Python<'py>,
        mean: f64,
        deviation: f64,
        count: usize,
    ) -> Bound<'py, PyArray1<f64>> {
        let mut rng = self.lock();
        convert::array1(py, (0..count).map(|_| rng.gaussian(mean, deviation)).collect())
    }
}

impl From<tj::Rng> for Rng {
    fn from(rng: tj::Rng) -> Self { Self(Mutex::new(rng)) }
}

impl Rng {
    pub fn lock(&self) -> std::sync::MutexGuard<'_, tj::Rng> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

#[pyclass(frozen, module = "thunderjaw.core")]
pub struct FrameTree(Mutex<tj::FrameTree<f64>>);

#[pymethods]
impl FrameTree {
    #[new]
    fn new() -> Self {
        Self(Mutex::new(tj::FrameTree::new()))
    }

    // Python says frame names. The numbers stay in Rust.
    fn add(&self, parent: &str, name: &str, at: Placed) -> PyResult<()> {
        let mut tree = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        tree.add(tj::FrameId::named(parent), name, at.0).map_err(raise)?;
        Ok(())
    }

    fn between(&self, parent: &str, child: &str) -> PyResult<Transform3> {
        let tree = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        let step = tree.between(tj::FrameId::named(parent), tj::FrameId::named(child));
        step.map(Transform3).map_err(raise)
    }
}

/// Data: frozen, so NumPy can look at the memory in place.
#[pyclass(frozen, module = "thunderjaw.core")]
pub struct PointCloud(pub tj::PointCloud<f64>);

#[pymethods]
impl PointCloud {
    /// `points` has a row for each point. So has `normals`, and the other two have a number for each.
    #[new]
    #[pyo3(signature = (points, *, normals = None, intensity = None, ages = None, seen_from = [0.0; 3]))]
    fn new(points: ArrayLike<'_>, normals: Option<ArrayLike<'_>>, intensity: Option<ArrayLike<'_>>, ages: Option<ArrayLike<'_>>, seen_from: [f64; 3]) -> PyResult<Self> {
        crate::cloud::cloud(&points, normals, intensity, ages, seen_from).map(Self)
    }

    // All four are views and not copies.
    #[getter]
    fn points<'py>(slf: &Bound<'py, Self>) -> Bound<'py, PyArray2<f64>> {
        convert::view_rows(slf.clone().into_any(), &slf.get().0.points)
    }
    #[getter]
    fn normals<'py>(slf: &Bound<'py, Self>) -> Option<Bound<'py, PyArray2<f64>>> {
        Some(convert::view_rows(slf.clone().into_any(), slf.get().0.normals.as_deref()?))
    }
    #[getter]
    fn intensity<'py>(slf: &Bound<'py, Self>) -> Option<Bound<'py, PyArray1<f64>>> {
        Some(convert::view_numbers(slf.clone().into_any(), slf.get().0.intensity.as_deref()?))
    }
    #[getter]
    fn ages<'py>(slf: &Bound<'py, Self>) -> Option<Bound<'py, PyArray1<f64>>> {
        Some(convert::view_numbers(slf.clone().into_any(), slf.get().0.ages.as_deref()?))
    }
    #[getter]
    fn seen_from<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { convert::array1(py, self.0.seen_from.coords.as_slice().to_vec()) }
    fn __len__(&self) -> usize { self.0.len() }

    /// The same cloud seen from the parent frame, such as the robot for a cloud of its lidar.
    fn to_parent(&self, parent_to_child: Placed) -> Self { Self(self.0.to_parent(&parent_to_child.0)) }
    fn select(&self, points: PyArrayLike1<'_, i64, AllowTypeChange>) -> PyResult<Self> { Ok(Self(self.0.select(&self.numbers(&points)?))) }
    fn without(&self, points: PyArrayLike1<'_, i64, AllowTypeChange>) -> PyResult<Self> { Ok(Self(self.0.without(&self.numbers(&points)?))) }
    /// Both in one. What only one of them knows about its points is lost.
    fn __add__(&self, other: &Self) -> Self {
        let mut both = self.0.clone();
        both.append(&other.0);
        Self(both)
    }
}

impl PointCloud {
    fn numbers(&self, points: &PyArrayLike1<'_, i64, AllowTypeChange>) -> PyResult<Vec<u32>> {
        points.as_array().iter().map(|&i| match usize::try_from(i) {
            Ok(at) if at < self.0.len() => Ok(at as u32),
            _ => Err(PyIndexError::new_err(format!("there is no point {i} among {}", self.0.len()))),
        }).collect()
    }
}

/// Where to go, and once a speed profile has been worked out, how fast.
#[pyclass(frozen, module = "thunderjaw.core")]
pub struct Path(pub tj::Path<f64>);

#[pymethods]
impl Path {
    /// Through N places in 2D or 3D, facing the next one at each.
    #[new]
    fn new(positions: ArrayLike<'_>) -> PyResult<Self> {
        let (rows, columns) = match *positions.shape() {
            [rows, columns @ (2 | 3)] => (rows, columns),
            _ => return Err(PyValueError::new_err(format!("expected N rows of 2 or 3 numbers, got shape {:?}", positions.shape()))),
        };
        let all = positions.as_array();
        let places: Vec<_> = (0..rows).map(|i| tj::Vector3::from_fn(|k, _| if k < columns { all[[i, k]] } else { 0.0 })).collect();
        Ok(Self(tj::Path::through(&places)))
    }
    #[getter]
    fn positions<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> {
        Array2::from_shape_fn((self.0.poses.len(), 3), |(i, k)| self.0.poses[i].translation[k]).into_pyarray(py)
    }
    #[getter]
    fn yaws<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.0.poses.iter().map(|pose| pose.rotation.euler_angles().2).collect::<Vec<_>>().into_pyarray(py)
    }
    #[getter]
    fn speeds<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> { Some(self.0.speeds.clone()?.into_pyarray(py)) }
    #[getter]
    fn length(&self) -> f64 { self.0.length() }
    /// In seconds, or `None` without speeds.
    #[getter]
    fn duration(&self) -> Option<f64> { Some(self.0.duration()?.as_secs()) }
    fn __len__(&self) -> usize { self.0.poses.len() }
}
