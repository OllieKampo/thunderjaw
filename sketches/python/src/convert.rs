use nalgebra::{DMatrix, DVector, Dim, Matrix, Matrix3, RawStorage};
use numpy::ndarray::{Array2, ArrayView1, ArrayView2};
use numpy::{AllowTypeChange, IntoPyArray, PyArray1, PyArray2, PyArrayDyn, PyArrayLikeDyn, prelude::*};
use pyo3::{exceptions::{PyTypeError, PyValueError}, prelude::*, types::PyTuple};
use thunderjaw_core::{Error, Point3, Rotation, Transform3, Vector3};

/// An error of our own, as a class like any other, so that the type stubs show it too.
macro_rules! exception {
    ($(#[$doc:meta])* $name:ident, $base:ty, $module:literal) => {
        $(#[$doc])*
        #[pyclass(module = $module, extends = $base, subclass)]
        pub struct $name;

        #[pymethods]
        impl $name {
            #[new]
            #[pyo3(signature = (*_args))]
            fn new(_args: &Bound<'_, PyTuple>) -> Self { Self }
        }
    };
}
pub(crate) use exception;

exception! {
    /// Raised when frames do not fit together, or a tree does not know one of them.
    FrameError, PyValueError, "thunderjaw.core"
}

/// Rust errors become built-in exceptions, or a subclass of one.
pub fn raise(error: Error) -> PyErr {
    match error {
        Error::FramesDoNotChain { .. }
        | Error::UnknownFrame(_)
        | Error::FrameAlreadyPlaced(_)
        | Error::FrameNameClash(_) => PyErr::new::<FrameError, _>(error.to_string()),
        _ => PyValueError::new_err(error.to_string()),
    }
}

/// What code written in Python raised goes back out as itself.
pub fn outside(error: Box<dyn std::error::Error + Send + Sync>) -> PyErr {
    match error.downcast::<PyErr>() {
        Ok(python) => *python,
        Err(other) => PyValueError::new_err(other.to_string()),
    }
}

/// Anything NumPy can read as f64: a list, a tuple, an f32 array.
pub type ArrayLike<'py> = PyArrayLikeDyn<'py, f64, AllowTypeChange>;

pub fn vector3(from: &ArrayLike<'_>) -> PyResult<Vector3<f64>> {
    match *from.as_array().as_slice().unwrap_or_default() {
        [x, y, z] => Ok(Vector3::new(x, y, z)),
        _ => Err(PyValueError::new_err(format!("expected 3 numbers, got shape {:?}", from.shape()))),
    }
}

/// A transform of ours, or one of any library that can tell its 4×4 matrix, such as aloy. It goes by
/// the matrix and not by the class, so neither library has to know the other.
pub struct Placed(pub Transform3<f64>);

impl<'a, 'py> FromPyObject<'a, 'py> for Placed {
    type Error = PyErr;
    fn extract(given: Borrowed<'a, 'py, PyAny>) -> PyResult<Self> {
        if let Ok(ours) = given.cast::<crate::core::Transform3>() { return Ok(Self(ours.get().0)) }
        let kind = given.get_type().name()?;
        let wrong = || PyTypeError::new_err(format!("expected a transform, got {kind}, which has no 4×4 `matrix`"));
        let matrix = given.getattr("matrix").map_err(|_| wrong())?;
        let matrix = if matrix.is_callable() { matrix.call0()? } else { matrix };
        transform(&matrix.extract().map_err(|_| wrong())?).map(Self)
    }
}

/// From a 4×4 matrix that turns and shifts, and does nothing else.
pub fn transform(from: &ArrayLike<'_>) -> PyResult<Transform3<f64>> {
    let m = matrix(from)?;
    if m.shape() != (4, 4) { return Err(PyValueError::new_err(format!("expected 4 rows and 4 columns, got shape {:?}", from.shape()))) }
    rigid(&m.fixed_view::<4, 4>(0, 0).into())
}

pub fn rigid(m: &nalgebra::Matrix4<f64>) -> PyResult<Transform3<f64>> {
    let turn: Matrix3<f64> = m.fixed_view::<3, 3>(0, 0).into();
    let last = m.row(3) - nalgebra::RowVector4::new(0.0, 0.0, 0.0, 1.0);
    // What an f32 matrix is off by is let through, and taken out.
    let off = (turn.transpose() * turn - Matrix3::identity()).amax().max(last.amax());
    if !(off <= 1e-6 && turn.determinant() > 0.0 && m.iter().all(|v| v.is_finite())) {
        return Err(PyValueError::new_err("this matrix is not a rotation and a shift"));
    }
    let rotation = nalgebra::Rotation3::from_matrix_unchecked(turn);
    Ok(Transform3::new(Rotation::from_rotation_matrix(&rotation), m.fixed_view::<3, 1>(0, 3).into()))
}

/// Runs `f` over one point or over N of them. The answer has the shape that was given.
pub fn map_points<'py>(
    py: Python<'py>,
    points: &ArrayLike<'py>,
    f: impl Fn(Point3<f64>) -> Point3<f64>,
) -> PyResult<Bound<'py, PyArrayDyn<f64>>> {
    if points.shape().last() != Some(&3) {
        return Err(PyValueError::new_err(format!(
            "points must have 3 columns, got shape {:?}",
            points.shape()
        )));
    }
    let mut out = points.as_array().as_standard_layout().into_owned();
    for row in out.as_slice_mut().expect("standard layout").chunks_exact_mut(3) {
        let moved = f(Point3::new(row[0], row[1], row[2]));
        row.copy_from_slice(moved.coords.as_slice());
    }
    Ok(out.into_pyarray(py))
}

/// A read-only NumPy view of memory that a frozen Python object owns. No copy.
pub fn view_rows<'py, P: bytemuck::Pod>(owner: Bound<'py, PyAny>, data: &[P]) -> Bound<'py, PyArray2<f64>> {
    let rows = ArrayView2::from_shape((data.len(), 3), bytemuck::cast_slice(data))
        .expect("three numbers per point or normal");
    // SAFETY: the owner is frozen, so its memory never moves or changes, and the array
    // holds a reference to the owner, so the memory outlives every view.
    let array = unsafe { PyArray2::borrow_from_array(&rows, owner) };
    array.readwrite().make_nonwriteable();
    array
}

/// The same for a plain list of numbers.
pub fn view_numbers<'py>(owner: Bound<'py, PyAny>, data: &[f64]) -> Bound<'py, PyArray1<f64>> {
    // SAFETY: as in `view_rows`.
    let array = unsafe { PyArray1::borrow_from_array(&ArrayView1::from(data), owner) };
    array.readwrite().make_nonwriteable();
    array
}

pub fn array1<'py>(py: Python<'py>, values: Vec<f64>) -> Bound<'py, PyArray1<f64>> {
    values.into_pyarray(py)
}

pub fn vector(from: &ArrayLike<'_>) -> PyResult<DVector<f64>> {
    match from.shape() {
        [count] => Ok(DVector::from_iterator(*count, from.as_array().iter().copied())),
        shape => Err(PyValueError::new_err(format!("expected a list of numbers, got shape {shape:?}"))),
    }
}

pub fn matrix(from: &ArrayLike<'_>) -> PyResult<DMatrix<f64>> {
    match from.shape() {
        [rows, columns] => Ok(DMatrix::from_row_iterator(*rows, *columns, from.as_array().iter().copied())),
        shape => Err(PyValueError::new_err(format!("expected a matrix, got shape {shape:?}"))),
    }
}

pub fn matrix3(from: &ArrayLike<'_>) -> PyResult<Matrix3<f64>> {
    let wrong = || PyValueError::new_err(format!("expected 3 rows and 3 columns, got shape {:?}", from.shape()));
    let given = matrix(from)?;
    if given.shape() == (3, 3) { Ok(Matrix3::from_column_slice(given.as_slice())) } else { Err(wrong()) }
}

/// NumPy keeps a matrix row by row and nalgebra column by column, so this is a copy.
pub fn array2<'py, R: Dim, C: Dim, S: RawStorage<f64, R, C>>(
    py: Python<'py>,
    from: &Matrix<f64, R, C, S>,
) -> Bound<'py, PyArray2<f64>> {
    Array2::from_shape_fn(from.shape(), |at| from[at]).into_pyarray(py)
}
