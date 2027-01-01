//! A GPS receiver: where it is, give or take a few metres.

use super::{Scene, Sensor, SensorFrame};
use crate::{Error, Result};
use thunderjaw_core::checks::{finite, possible, zero_or_more};
use thunderjaw_core::{Float, Matrix, Point3, PositionFix, Rng, Time, Vector3};

/// A GPS receiver, which gives the place of its antenna in the world.
///
/// Each fix is off by an error of its own, that of the height apart from the
/// other two, and says how large such errors are. Those of a real receiver
/// wander slowly, so that two fixes in a row are off by much the same. This
/// one has no such drift yet, so the mean of many fixes is better than that
/// of a real one.
///
/// ```
/// use thunderjaw_core::{Duration, Solid, Time, Transform2, Transform3};
/// use thunderjaw_sim::{DiffDrive, Gps, Kinematic, Outage, Simulation, World};
///
/// let mut simulation = Simulation::new(World::new(), Duration::from_millis(5), 1)?;
/// let body = Solid::block([0.4, 0.3, 0.2], 0.0, 0.0, 0.0);
/// let rover = Kinematic::new(DiffDrive::default(), body, Transform2::new(0.0, 20.0, 5.0))?;
/// let rover = simulation.add_robot("rover", rover)?;
///
/// // It has no fix from the third second to the fifth.
/// let time = |seconds| Time::ZERO + Duration::from_secs(seconds);
/// let outages = vec![Outage::During { from: time(3.0), to: time(5.0) }];
/// let gps = Gps { outages, ..Gps::default() };
/// let mast = Transform3::from_translation(0.0, 0.0, 0.5);
/// let gps = simulation.mount(rover, "gps", mast, 1.0, gps)?;
///
/// let mut times = Vec::new();
/// for _ in 0..1200 {
///     for fix in simulation.step()?.readings_of(gps) {
///         assert!((fix.value.position.x - 20.0_f64).abs() < 6.0);
///         times.push((fix.time - Time::ZERO).as_secs::<f64>());
///     }
/// }
/// assert_eq!(times, [1.0, 2.0, 5.0, 6.0]);
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", deny_unknown_fields)
)]
pub struct Gps<T: Float = f64> {
    /// The deviation of a fix along x, and that along y, in metres.
    pub level_noise: T,
    /// The deviation of its height, in metres.
    pub height_noise: T,
    /// When and where it has no fix.
    pub outages: Vec<Outage<T>>,
}

/// When or where a GPS receiver has no fix.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", rename_all = "snake_case", deny_unknown_fields)
)]
pub enum Outage<T: Float = f64> {
    /// For some time.
    During {
        /// The first instant without a fix.
        from: Time,
        /// The first instant with one again.
        to: Time,
    },
    /// While its antenna is in a box, such as a tunnel or a hall. The sides
    /// of the box are along the axes of the world.
    Inside {
        /// The corner where x, y and z are least, in metres.
        low: Point3<T>,
        /// The corner where they are most.
        high: Point3<T>,
    },
}

impl<T: Float> Default for Gps<T> {
    /// A small receiver that sees the whole sky: 1.5 m on the level, and 2 m
    /// in height.
    ///
    /// Half of its fixes are then within 1.8 m on the level. The data sheet
    /// of the u-blox NEO-M9N says 1.5 m with corrections and 2 m without.
    fn default() -> Self {
        Self {
            level_noise: T::lit(1.5),
            height_noise: T::lit(2.0),
            outages: Vec::new(),
        }
    }
}

impl<T: Float> Gps<T> {
    /// Without any error, and with a fix everywhere.
    pub fn perfect() -> Self {
        Self {
            level_noise: T::zero(),
            height_noise: T::zero(),
            outages: Vec::new(),
        }
    }
}

impl<T: Float> Outage<T> {
    fn covers(&self, time: Time, place: &Point3<T>) -> bool {
        match self {
            Self::During { from, to } => (*from..*to).contains(&time),
            Self::Inside { low, high } => {
                (0..3).all(|axis| (low[axis]..=high[axis]).contains(&place[axis]))
            }
        }
    }

    fn validate(&self) -> Result<()> {
        match self {
            Self::During { from, to } if from > to => Err(Error::EndsBeforeItBegins {
                from: *from,
                to: *to,
            }),
            Self::During { .. } => Ok(()),
            Self::Inside { low, high } => {
                finite("low", low.coords.as_slice())?;
                finite("high", high.coords.as_slice())?;
                let size = high - low;
                let some = |size| size >= T::zero();
                Ok(possible(
                    "high - low",
                    size.as_slice(),
                    some,
                    "zero or more",
                )?)
            }
        }
    }
}

impl<T: Float> Sensor<T> for Gps<T> {
    type Output = PositionFix<T>;
    type State = ();

    fn frame(&self) -> SensorFrame {
        SensorFrame::World
    }

    fn validate(&self) -> Result<()> {
        zero_or_more("level_noise", &[self.level_noise])?;
        zero_or_more("height_noise", &[self.height_noise])?;
        self.outages.iter().try_for_each(Outage::validate)
    }

    fn sense(
        &self,
        _: &mut (),
        scene: &Scene<'_, T>,
        noise: &mut Rng,
    ) -> Result<Option<PositionFix<T>>> {
        let truth = Point3::from(scene.pose().translation);
        let deviations = Vector3::new(self.level_noise, self.level_noise, self.height_noise);
        // Drawn without a fix too, so that an outage changes none after it.
        let error = deviations.map(|deviation| noise.gaussian(T::zero(), deviation));
        let mut outages = self.outages.iter();
        if outages.any(|outage| outage.covers(scene.time, &truth)) {
            return Ok(None);
        }
        Ok(Some(PositionFix {
            position: truth + error,
            covariance: Matrix::from_diagonal(&deviations.component_mul(&deviations)),
        }))
    }
}
