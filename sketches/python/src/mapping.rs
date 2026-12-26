//! `thunderjaw.mapping`. A map and a field are shared until somebody changes them, because a
//! navigator looks at them at every step, and a search may still be reading the last one.
use crate::convert::{ArrayLike, Placed};
use crate::core::PointCloud;
use crate::planning::{self, Map, Seen, Told};
use crate::sensors::LaserScan;
use crate::sim::lock;
use numpy::ndarray::{Array1, Array2, Array3, ArrayD, IxDyn};
use numpy::{IntoPyArray, PyArray2, PyArray3, PyArrayDyn, PyReadonlyArrayDyn, prelude::*};
use pyo3::{exceptions::PyValueError, prelude::*};
use std::sync::{Arc, Mutex};
use thunderjaw_core::{Bounds, CellState, Grid, Occupancy};
use thunderjaw_mapping as tm;

/// What Python finds in this area.
#[pymodule(name = "mapping")]
pub mod area {
    #[pymodule_export]
    use super::{DistanceField, Hopeful, MapSettings, OccupancyGrid, VoxelMap};
}

fn raise(error: tm::Error) -> PyErr { PyValueError::new_err(error.to_string()) }

/// How large the cells are, and how much the map believes a beam.
#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.mapping")]
#[derive(Clone, PartialEq)]
pub struct MapSettings(pub tm::MapSettings);

#[pymethods]
impl MapSettings {
    #[new]
    #[pyo3(signature = (cell = 0.05, *, hit = 0.7, miss = 0.4, least = 0.12, most = 0.97, free = 0.45, occupied = 0.65, reach = 30.0))]
    #[expect(clippy::too_many_arguments)]
    fn new(cell: f64, hit: f64, miss: f64, least: f64, most: f64, free: f64, occupied: f64, reach: f64) -> Self {
        Self(tm::MapSettings { cell, hit, miss, least, most, free, occupied, reach })
    }
    fn __repr__(&self) -> String { format!("{:?}", self.0) }
}

/// Boxes, as `Route.replan`, `Navigator.step` and `DistanceField.update` take them: K by 2 by D.
pub fn boxes<'py, const D: usize>(py: Python<'py>, all: &[Bounds<D>]) -> Bound<'py, PyArray3<f64>> {
    Array3::from_shape_fn((all.len(), 2, D), |(k, end, i)| if end == 0 { all[k].low[i] } else { all[k].high[i] }).into_pyarray(py)
}

fn ends<'py, const D: usize>(py: Python<'py>, area: &Bounds<D>) -> Bound<'py, PyArray2<f64>> {
    Array2::from_shape_fn((2, D), |(end, i)| if end == 0 { area.low[i] } else { area.high[i] }).into_pyarray(py)
}

/// NumPy counts the last axis fastest, and that is x.
fn shape<const D: usize>(grid: &Grid<D>) -> IxDyn { IxDyn(&grid.size.iter().rev().copied().collect::<Vec<_>>()) }

fn code(state: CellState) -> i8 { match state { CellState::Unknown => -1, CellState::Free => 0, CellState::Occupied => 1 } }
fn state(code: i8) -> CellState { match code { 0 => CellState::Free, 1.. => CellState::Occupied, _ => CellState::Unknown } }

type Cells<'py> = (Bound<'py, PyArrayDyn<i8>>, Bound<'py, PyArray2<f64>>);

macro_rules! map {
    ($name:ident, $axes:literal, $what:literal, { $($own:tt)* }) => {
        #[doc = $what]
        #[pyclass(frozen, module = "thunderjaw.mapping")]
        pub struct $name(Mutex<Arc<tm::$name>>);

        #[pymethods]
        impl $name {
            #[new]
            #[pyo3(signature = (settings = MapSettings(tm::MapSettings::default())))]
            fn new(settings: MapSettings) -> PyResult<Self> { tm::$name::new(settings.0).map(|map| Self(Mutex::new(Arc::new(map)))).map_err(raise) }
            #[getter]
            fn settings(&self) -> MapSettings { MapSettings(*lock(&self.0).settings()) }

            /// Takes in a cloud whose frame stands at `pose`. Gives back what has changed.
            fn add_cloud<'py>(&self, py: Python<'py>, cloud: &PointCloud, pose: Placed) -> PyResult<Bound<'py, PyArray3<f64>>> {
                let changed = py.detach(|| Arc::make_mut(&mut lock(&self.0)).add_cloud(&cloud.0, &pose.0)).map_err(raise)?;
                Ok(boxes(py, &changed))
            }
            /// Takes in beams from one place: rows where they ended, and rows that they went beyond.
            #[pyo3(signature = (seen_from, hits, open = None))]
            fn add<'py>(&self, py: Python<'py>, seen_from: ArrayLike<'_>, hits: ArrayLike<'_>, open: Option<ArrayLike<'_>>) -> PyResult<Bound<'py, PyArray3<f64>>> {
                let (from, hits, open) = (planning::point(&seen_from)?, planning::rows(Some(&hits))?, planning::rows(open.as_ref())?);
                let changed = py.detach(|| Arc::make_mut(&mut lock(&self.0)).add(from, &hits, &open)).map_err(raise)?;
                Ok(boxes(py, &changed))
            }

            /// The state of every cell in a box, or of all that have been seen: -1 nobody knows, 0
            /// free, 1 occupied. And the two corners of that array in the world.
            #[pyo3(signature = (bounds = None))]
            fn states<'py>(&self, py: Python<'py>, bounds: Option<ArrayLike<'_>>) -> PyResult<Cells<'py>> {
                let map = lock(&self.0).clone();
                let grid = bounds.map_or(Ok(map.grid()), |area| Ok::<_, PyErr>(map.grid_over(&planning::bounds(&area)?)))?;
                let cells = py.detach(|| (0..grid.len()).map(|index| code(map.state(&grid.center(grid.cell(index))))).collect());
                Ok((ArrayD::from_shape_vec(shape(&grid), cells).unwrap().into_pyarray(py), ends(py, &grid.bounds())))
            }
            /// Writes down what is known from elsewhere, in cells as large as those of the map.
            #[pyo3(signature = (states, low = [0.0; $axes]))]
            fn draw<'py>(&self, py: Python<'py>, states: PyReadonlyArrayDyn<'_, i8>, low: [f64; $axes]) -> PyResult<Bound<'py, PyArray3<f64>>> {
                let (states, mut map) = (states.as_array(), lock(&self.0));
                let size: [usize; $axes] = states.shape().iter().rev().copied().collect::<Vec<_>>().try_into().map_err(|_| PyValueError::new_err(concat!("the array has ", $axes, " axes")))?;
                let cell = map.settings().cell;
                if low.iter().any(|at| (at / cell - (at / cell).round()).abs() > 1e-6) { return Err(PyValueError::new_err("`low` is not a corner of one of the map's cells")) }
                let mut in_order = states.iter().copied();
                let changed = Arc::make_mut(&mut map).draw(&Grid { low: low.into(), cell, size }, |_| state(in_order.next().unwrap()));
                Ok(boxes(py, &changed))
            }

            /// How likely it is that something stands at each of these places.
            fn chance<'py>(&self, py: Python<'py>, places: ArrayLike<'_>) -> PyResult<Bound<'py, numpy::PyArray1<f64>>> {
                let map = lock(&self.0).clone();
                Ok(Array1::from_iter(planning::rows::<$axes>(Some(&places))?.iter().map(|place| map.chance(place))).into_pyarray(py))
            }
            /// How far each of these places is from anything that is not known to be free.
            fn clearance<'py>(&self, py: Python<'py>, places: ArrayLike<'_>) -> PyResult<Bound<'py, numpy::PyArray1<f64>>> {
                let map = lock(&self.0).clone();
                Ok(Array1::from_iter(planning::rows::<$axes>(Some(&places))?.iter().map(|place| map.clearance(place).unwrap_or(f64::NAN))).into_pyarray(py))
            }
            /// The same map for a planner that may go where nobody has looked. It follows the map.
            fn hopeful(slf: Py<Self>) -> Hopeful { Hopeful { map: slf.into_any() } }
            #[getter]
            fn bounds<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> { ends(py, &lock(&self.0).grid().bounds()) }

            $($own)*
        }
    };
}
map!(OccupancyGrid, 2, "What a robot believes about the ground around it, a square cell at a time.", {
    /// Takes in a scan of a level lidar that stands at `pose`. Gives back what has changed.
    fn add_scan<'py>(&self, py: Python<'py>, scan: &LaserScan, pose: Placed) -> PyResult<Bound<'py, PyArray3<f64>>> {
        let changed = py.detach(|| Arc::make_mut(&mut lock(&self.0)).add_scan(&scan.0, &pose.0)).map_err(raise)?;
        Ok(boxes(py, &changed))
    }
});
map!(VoxelMap, 3, "What a robot believes about the space around it, a cube at a time.", {
    /// What stands between two heights, seen from above.
    fn flatten(&self, py: Python<'_>, low: f64, high: f64) -> OccupancyGrid {
        let map = lock(&self.0).clone();
        OccupancyGrid(Mutex::new(Arc::new(py.detach(|| map.flatten(low, high)))))
    }
});

impl OccupancyGrid {
    pub fn of(map: Arc<tm::OccupancyGrid>) -> Self { Self(Mutex::new(map)) }
    pub fn now(&self) -> Arc<tm::OccupancyGrid> { lock(&self.0).clone() }
}

/// A map in which what nobody has seen counts as free.
#[pyclass(frozen, get_all, module = "thunderjaw.mapping")]
struct Hopeful { map: Py<PyAny> }

/// What a planner can read of anything in here, as it is now.
pub fn seen(world: &Bound<'_, PyAny>) -> Option<Map> {
    let (given, hopeful) = world.cast::<Hopeful>().map_or((world.clone(), false), |view| (view.get().map.bind(world.py()).clone(), true));
    if let Ok(map) = given.cast::<OccupancyGrid>() {
        let map = lock(&map.get().0).clone();
        let bounds = map.grid().bounds();
        return Some(Map::Flat(Told { world: if hopeful { Arc::new(tm::Hopeful(map)) } else { map }, bounds }));
    }
    if let Ok(map) = given.cast::<VoxelMap>() {
        let map = lock(&map.get().0).clone();
        let bounds = map.grid().bounds();
        return Some(Map::Space(Told { world: if hopeful { Arc::new(tm::Hopeful(map)) } else { map }, bounds }));
    }
    Some(match lock(&given.cast::<DistanceField>().ok()?.get().0).clone() {
        Field::Flat(field) => Map::Flat(Told { bounds: field.grid().bounds(), world: field }),
        Field::Space(field) => Map::Space(Told { bounds: field.grid().bounds(), world: field }),
    })
}

#[derive(Clone)]
enum Field { Flat(Arc<tm::DistanceField<2>>), Space(Arc<tm::DistanceField<3>>) }

/// How far every cell is from the nearest thing in the way. Planners ask it like a map.
#[pyclass(frozen, module = "thunderjaw.mapping")]
struct DistanceField(Mutex<Field>);

/// The cells of a map that cover a box, or cells of a size that the caller gives.
fn grid<const D: usize>(area: Option<&ArrayLike<'_>>, cell: Option<f64>, of: Option<(Grid<D>, impl Fn(&Bounds<D>) -> Grid<D>)>) -> PyResult<Grid<D>> {
    let area = area.map(planning::bounds).transpose()?;
    match (of, area, cell) {
        (Some((all, over)), area, None) => Ok(area.map_or(all, |area| over(&area))),
        (None, Some(area), Some(cell)) if cell > 0.0 => Ok(Grid { low: area.low, cell, size: std::array::from_fn(|i| ((area.high[i] - area.low[i]) / cell - 1e-3).ceil().max(0.0) as usize) }),
        (Some(_), ..) => Err(PyValueError::new_err("a field over a map has cells as large as those of the map")),
        _ => Err(PyValueError::new_err("this world has no cells, so say where and how large with bounds=(low, high) and cell=0.05")),
    }
}

#[pymethods]
impl DistanceField {
    /// Of a map, a hopeful one, or any other world. Beyond `reach` it only knows that it is far.
    #[new]
    #[pyo3(signature = (world, reach = 1.0, *, bounds = None, cell = None))]
    fn new(py: Python<'_>, world: &Bound<'_, PyAny>, reach: f64, bounds: Option<ArrayLike<'_>>, cell: Option<f64>) -> PyResult<Self> {
        let map = world.cast::<Hopeful>().map_or(world.clone(), |view| view.get().map.bind(py).clone());
        let seen = Seen::new(world)?;
        let flat = map.cast::<OccupancyGrid>().ok().map(|map| lock(&map.get().0).clone());
        let space = map.cast::<VoxelMap>().ok().map(|map| lock(&map.get().0).clone());
        let in_space = space.is_some() || flat.is_none() && bounds.as_ref().is_some_and(|area| area.shape().last() == Some(&3));
        Ok(Self(Mutex::new(if in_space {
            let grid = grid(bounds.as_ref(), cell, space.as_ref().map(|map| (map.grid(), |area: &Bounds<3>| map.grid_over(area))))?;
            let world = seen.occupancy::<3>()?;
            Field::Space(Arc::new(py.detach(|| tm::DistanceField::new(&*world, grid, reach)).map_err(raise)?))
        } else {
            let grid = grid(bounds.as_ref(), cell, flat.as_ref().map(|map| (map.grid(), |area: &Bounds<2>| map.grid_over(area))))?;
            let world = seen.occupancy::<2>()?;
            Field::Flat(Arc::new(py.detach(|| tm::DistanceField::new(&*world, grid, reach)).map_err(raise)?))
        })))
    }

    /// The same as a new one, if the world has changed in these boxes only.
    fn update(&self, py: Python<'_>, world: &Bound<'_, PyAny>, changed: Vec<ArrayLike<'_>>) -> PyResult<()> {
        let seen = Seen::new(world)?;
        match &mut *lock(&self.0) {
            Field::Flat(field) => {
                let (world, changed) = (seen.occupancy::<2>()?, changed.iter().map(planning::bounds).collect::<PyResult<Vec<_>>>()?);
                py.detach(|| Arc::make_mut(field).update(&*world, &changed));
            }
            Field::Space(field) => {
                let (world, changed) = (seen.occupancy::<3>()?, changed.iter().map(planning::bounds).collect::<PyResult<Vec<_>>>()?);
                py.detach(|| Arc::make_mut(field).update(&*world, &changed));
            }
        }
        Ok(())
    }

    /// From the middle of every cell to the nearest side of one that is in the way, in m.
    #[getter]
    fn distances<'py>(&self, py: Python<'py>) -> Bound<'py, PyArrayDyn<f64>> {
        fn all<const D: usize>(field: &tm::DistanceField<D>) -> ArrayD<f64> { ArrayD::from_shape_vec(shape(field.grid()), field.distances().to_vec()).unwrap() }
        match &*lock(&self.0) { Field::Flat(field) => all(field), Field::Space(field) => all(field) }.into_pyarray(py)
    }
    #[getter]
    fn bounds<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> {
        match &*lock(&self.0) { Field::Flat(field) => ends(py, &field.grid().bounds()), Field::Space(field) => ends(py, &field.grid().bounds()) }
    }
    fn clearance<'py>(&self, py: Python<'py>, places: ArrayLike<'_>) -> PyResult<Bound<'py, numpy::PyArray1<f64>>> {
        fn all<const D: usize>(field: &tm::DistanceField<D>, places: &ArrayLike<'_>) -> PyResult<Array1<f64>> {
            Ok(planning::rows::<D>(Some(places))?.iter().map(|place| field.clearance(place).unwrap_or(f64::NAN)).collect())
        }
        Ok(match &*lock(&self.0) { Field::Flat(field) => all(field, &places), Field::Space(field) => all(field, &places) }?.into_pyarray(py))
    }
    /// The blended distance at each place, and a row that says which way it grows. NaN outside.
    fn slope<'py>(&self, py: Python<'py>, places: ArrayLike<'_>) -> PyResult<(Bound<'py, numpy::PyArray1<f64>>, Bound<'py, PyArray2<f64>>)> {
        fn all<const D: usize>(field: &tm::DistanceField<D>, places: &ArrayLike<'_>) -> PyResult<(Array1<f64>, Array2<f64>)> {
            let found: Vec<_> = planning::rows::<D>(Some(places))?.iter().map(|place| field.slope(place)).collect();
            Ok((found.iter().map(|found| found.map_or(f64::NAN, |(far, _)| far)).collect(), Array2::from_shape_fn((found.len(), D), |(k, i)| found[k].map_or(f64::NAN, |(_, slope)| slope[i]))))
        }
        let (far, slope) = match &*lock(&self.0) { Field::Flat(field) => all(field, &places), Field::Space(field) => all(field, &places) }?;
        Ok((far.into_pyarray(py), slope.into_pyarray(py)))
    }
}
