use serde::{Deserialize, Serialize};
use super::{Scene, Sensor};
use crate::{Error, Result};
use thunderjaw_core::{Float, FootContacts, JointState, Rng};

/// Joint angles in whole counts of the encoder, and noisy velocities. Arrives in 0.6.0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct JointEncoders<T: Float = f64> {
    pub resolution: T,     // rad per count, zero for a perfect one
    pub velocity_noise: T, // rad/s
}

impl<T: Float> Sensor<T> for JointEncoders<T> {
    type Output = JointState<T>;
    type State = ();

    fn start(&self, scene: &Scene<'_, T>, _: &mut Rng) -> Result<()> {
        scene.robot.joints().map(|_| ()).ok_or(Error::NothingToSense("joints"))
    }

    fn sense(
        &self,
        _: &mut (),
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        _: Option<&mut Rng>,
    ) -> Result<Option<JointState<T>>> {
        let Some(mut joints) = scene.robot.joints().cloned() else { return Ok(None) };
        if self.resolution > T::zero() {
            for position in &mut joints.positions {
                *position = (*position / self.resolution).round() * self.resolution;
            }
        }
        for velocity in &mut joints.velocities {
            *velocity = noise.gaussian(*velocity, self.velocity_noise);
        }
        Ok(Some(joints))
    }
}

/// Whether each foot is down. Arrives in 0.6.0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct FootSwitches<T: Float = f64> {
    pub threshold: T, // N
}

impl<T: Float> Sensor<T> for FootSwitches<T> {
    type Output = FootContacts<T>;
    type State = ();

    fn start(&self, scene: &Scene<'_, T>, _: &mut Rng) -> Result<()> {
        scene.robot.feet().map(|_| ()).ok_or(Error::NothingToSense("feet"))
    }

    fn sense(
        &self,
        _: &mut (),
        scene: &Scene<'_, T>,
        _: &mut Rng,
        _: Option<&mut Rng>,
    ) -> Result<Option<FootContacts<T>>> {
        Ok(scene.robot.feet().map(|feet| FootContacts {
            touching: feet.forces.iter().map(|force| force.norm() > self.threshold).collect(),
            forces: Vec::new(), // a switch cannot tell how hard
        }))
    }
}
