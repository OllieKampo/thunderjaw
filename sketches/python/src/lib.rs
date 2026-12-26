use pyo3::prelude::*;

mod cloud;
mod control;
mod convert;
mod core;
mod demos;
mod dynamics;
mod filters;
mod gym;
mod lab;
mod link;
mod lockstep;
mod mapping;
mod nav;
mod pilot;
mod planning;
mod scenario;
mod sensors;
mod sim;
mod slam;
mod tracking;

/// Each area has a module of its own in here. In one for all, the second class called `Goal` would
/// quietly take the place of the first. They are declared and not filled by hand, because then
/// `maturin generate-stubs` can read from the library what is in them.
#[pymodule]
mod _core {
    use pyo3::prelude::*;
    #[pymodule_export]
    use crate::cloud::area as cloud;
    #[pymodule_export]
    use crate::control::area as control;
    #[pymodule_export]
    use crate::core::area as core;
    #[pymodule_export]
    use crate::demos::area as demos;
    #[pymodule_export]
    use crate::dynamics::area as dynamics;
    #[pymodule_export]
    use crate::filters::area as filters;
    #[pymodule_export]
    use crate::gym::area as gym;
    #[pymodule_export]
    use crate::lab::area as lab;
    #[pymodule_export]
    use crate::link::area as link;
    #[pymodule_export]
    use crate::lockstep::area as lockstep;
    #[pymodule_export]
    use crate::mapping::area as mapping;
    #[pymodule_export]
    use crate::nav::area as nav;
    #[pymodule_export]
    use crate::pilot::area as pilot;
    #[pymodule_export]
    use crate::planning::area as planning;
    #[pymodule_export]
    use crate::scenario::area as scenario;
    #[pymodule_export]
    use crate::sensors::area as sensors;
    #[pymodule_export]
    use crate::sim::area as sim;
    #[pymodule_export]
    use crate::slam::area as slam;
    #[pymodule_export]
    use crate::tracking::area as tracking;

    /// Python only imports from a module inside another one if it is listed here.
    #[pymodule_init]
    fn list(m: &Bound<'_, PyModule>) -> PyResult<()> {
        let all = m.py().import("sys")?.getattr("modules")?;
        for (name, inner) in m.dict() {
            if inner.is_instance_of::<PyModule>() { all.set_item(format!("thunderjaw._core.{name}"), inner)? }
        }
        Ok(())
    }
}
