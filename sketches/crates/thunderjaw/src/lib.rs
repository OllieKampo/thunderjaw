//! Every Thunderjaw crate behind one name. The types that all of them share are at the root, and
//! each crate is a module of its own, behind a feature of the same name.
//!
//! ```
//! # #[cfg(all(feature = "sim", feature = "planning", feature = "control", feature = "nav"))] {
//! use thunderjaw::control::PurePursuit;
//! use thunderjaw::nav::{Around, Goal, Navigator};
//! use thunderjaw::planning::ThetaStar;
//! use thunderjaw::sim::{Place, WorldGen};
//! use thunderjaw::{Bounds, Duration, Transform3};
//!
//! let hall = WorldGen { place: Place::Hall { crates: 20 }, size: [20.0, 15.0], seed: 1, robot_radius: 0.3 };
//! let hall = hall.build()?;
//! let navigator = Navigator::new(ThetaStar::default(), PurePursuit::default(), 0.3, Bounds::new([0.0, 0.0], [20.0, 15.0]));
//! let mut trip = navigator.start(Goal::at([hall.goal.x, hall.goal.y]))?;
//! let pose = Transform3::from_translation(hall.start.x, hall.start.y, 0.0);
//! let order = navigator.step(&mut trip, &pose, &Around::new(&hall.world), Duration::from_millis(20))?;
//! # assert!(order.forward > 0.0 || order.turn != 0.0);
//! # }
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! | Features | What they bring |
//! | --- | --- |
//! | `filters`, `tracking`, `cloud`, `mapping`, `slam`, `planning`, `control`, `nav` | the algorithms, all on by default |
//! | `sim`, `dynamics`, `gym`, `link`, `lab` | the simulator and what is built on it, all off by default |
//! | `mcap`, `mavlink` | other tools' formats |
//! | `serde` | saving and loading, for everything that is on |
//! | `full` | all of it |
//!
//! Without `std`, `filters` and `control` still work, for a robot's own small computer.
#![no_std]

pub use thunderjaw_core::*;

macro_rules! crates {
    ($($name:ident $feature:literal $krate:ident),* $(,)?) => {
        $(#[cfg(feature = $feature)] #[doc(inline)] pub use $krate as $name;)*
    };
}
crates! {
    filters "filters" thunderjaw_filters,
    tracking "tracking" thunderjaw_tracking,
    cloud "cloud" thunderjaw_cloud,
    mapping "mapping" thunderjaw_mapping,
    slam "slam" thunderjaw_slam,
    planning "planning" thunderjaw_planning,
    control "control" thunderjaw_control,
    nav "nav" thunderjaw_nav,
    sim "sim" thunderjaw_sim,
    dynamics "dynamics" thunderjaw_dynamics,
    gym "gym" thunderjaw_gym,
    link "link" thunderjaw_link,
    lab "lab" thunderjaw_lab,
}
