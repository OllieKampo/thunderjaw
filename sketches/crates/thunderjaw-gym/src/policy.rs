use crate::error::fits;
use crate::{Error, Result, Task};
use safetensors::{Dtype, SafeTensors, tensor::TensorView};
use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;
use thunderjaw_core::{Duration, Float, ImuSample, JointCommand, Vector3};
use thunderjaw_filters::{Attitude, ComplementaryAttitude, level};
use thunderjaw_sim::{ControlLoop, Senses};

/// A small trained network: what is seen goes in and an action comes out. It holds the task it was
/// trained on, robot and all, so that its file is all that anyone needs to run it.
///
/// It is an ordinary network of full layers with ELU between them, and it works in f32 without any
/// library, so its answers have the same bits everywhere.
#[derive(Clone, Debug, PartialEq)]
pub struct Policy {
    pub task: Task,
    /// What to take away from each number that is seen, and what to multiply the rest by.
    pub mean: Vec<f32>,
    pub scale: Vec<f32>,
    pub layers: Vec<Layer>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Layer {
    /// One row for each number that comes out.
    pub weights: Vec<f32>,
    pub biases: Vec<f32>,
}

const FORMAT: &str = "thunderjaw policy 1";

impl Policy {
    pub fn new(task: Task, mean: Vec<f32>, scale: Vec<f32>, layers: Vec<Layer>) -> Result<Self> {
        let mut size = mean.len();
        fits("numbers to scale by", scale.len(), size)?;
        for layer in &layers {
            fits("weights in a layer", layer.weights.len(), size * layer.biases.len())?;
            size = layer.biases.len();
        }
        if layers.is_empty() || mean.is_empty() { return Err(Error::NotAPolicy("a network needs at least one layer".to_owned())) }
        let all = layers.iter().flat_map(|layer| layer.weights.iter().chain(&layer.biases)).chain(&mean).chain(&scale);
        if !all.into_iter().all(|v| v.is_finite()) { return Err(Error::NotAPolicy("some of the network's numbers are not numbers".to_owned())) }
        Ok(Self { task, mean, scale, layers })
    }

    pub fn act(&self, seen: &[f32]) -> Result<Vec<f32>> {
        fits("numbers seen", seen.len(), self.mean.len())?;
        let mut now: Vec<f32> = seen.iter().zip(&self.mean).zip(&self.scale).map(|((v, mean), scale)| (v - mean) * scale).collect();
        for (i, layer) in self.layers.iter().enumerate() {
            now = layer.biases.iter().zip(layer.weights.chunks_exact(now.len())).map(|(&bias, row)| bias + dot(row, &now)).collect();
            if i + 1 < self.layers.len() { now.iter_mut().filter(|v| **v < 0.0).for_each(|v| *v = nalgebra::ComplexField::exp(*v) - 1.0) }
        }
        Ok(now)
    }

    /// The loop that runs it on a robot, or on a simulated one.
    pub fn control<T: Float>(self: &Arc<Self>) -> Result<PolicyLoop<T>> {
        let Task::QuadrupedVelocity(task) = &self.task else { return Err(Error::NotAPolicy("this one was not trained to move a robot of links".to_owned())) };
        let stance = task.arena.robot.robot::<T>(Default::default(), &[])?.motion().state.positions.clone();
        fits("numbers seen", self.mean.len(), 9 + 3 * stance.len())?;
        fits("numbers in an action", self.layers.last().expect("it has layers").biases.len(), stance.len())?;
        let action = vec![0.0; stance.len()];
        Ok(PolicyLoop { policy: self.clone(), stance, reach: T::lit(task.reach), period: task.arena.period, filter: ComplementaryAttitude::default(), attitude: None, action })
    }

    /// In the safetensors format, which every training library reads and writes.
    pub fn save(&self, path: impl AsRef<Path>) -> Result<()> { Ok(std::fs::write(path, self.to_bytes()?)?) }
    pub fn load(path: impl AsRef<Path>) -> Result<Self> { Self::from_bytes(&std::fs::read(path)?) }

    pub fn to_bytes(&self) -> Result<Vec<u8>> {
        let bytes = |list: &[f32]| -> Vec<u8> { list.iter().flat_map(|v| v.to_le_bytes()).collect() };
        let mut tensors = vec![("mean".to_owned(), vec![self.mean.len()], bytes(&self.mean)), ("scale".to_owned(), vec![self.scale.len()], bytes(&self.scale))];
        for (i, Layer { weights, biases }) in self.layers.iter().enumerate() {
            tensors.push((format!("{i}.weight"), vec![biases.len(), weights.len() / biases.len()], bytes(weights)));
            tensors.push((format!("{i}.bias"), vec![biases.len()], bytes(biases)));
        }
        let views = tensors.iter().map(|(name, shape, data)| (name, TensorView::new(Dtype::F32, shape.clone(), data).expect("the sizes are right")));
        let notes = HashMap::from([("format".to_owned(), FORMAT.to_owned()), ("task".to_owned(), self.task.to_toml()?)]);
        safetensors::serialize(views, Some(notes)).map_err(|e| Error::NotAPolicy(e.to_string()))
    }

    pub fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let wrong = |e: safetensors::SafeTensorError| Error::NotAPolicy(format!("this is not a safetensors file with a policy in it: {e}"));
        let (_, about) = SafeTensors::read_metadata(bytes).map_err(wrong)?;
        let note = |key: &str| about.metadata().as_ref().and_then(|notes| notes.get(key)).map(String::as_str);
        if note("format") != Some(FORMAT) { return Err(Error::NotAPolicy(format!("this file does not say that it is a \"{FORMAT}\""))) }
        let task = Task::from_toml(note("task").unwrap_or_default())?;
        let file = SafeTensors::deserialize(bytes).map_err(wrong)?;
        let read = |name: &str| -> Result<Vec<f32>> {
            let tensor = file.tensor(name).map_err(wrong)?;
            if tensor.dtype() != Dtype::F32 { return Err(Error::NotAPolicy(format!("{name} is not in f32"))) }
            Ok(tensor.data().chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect())
        };
        let count = file.names().iter().filter(|name| name.ends_with(".weight")).count();
        let layers = (0..count).map(|i| Ok(Layer { weights: read(&format!("{i}.weight"))?, biases: read(&format!("{i}.bias"))? })).collect::<Result<_>>()?;
        Self::new(task, read("mean")?, read("scale")?, layers)
    }
}

/// Eight sums side by side, always in the same order, which a compiler can turn into one wide one.
fn dot(a: &[f32], b: &[f32]) -> f32 {
    let mut sums = [0.0f32; 8];
    let (first, second) = (a.chunks_exact(8), b.chunks_exact(8));
    let rest: f32 = first.remainder().iter().zip(second.remainder()).map(|(x, y)| x * y).sum();
    for (x, y) in first.zip(second) { for i in 0..8 { sums[i] += x[i] * y[i] } }
    sums.iter().sum::<f32>() + rest
}

/// A policy with what it needs around it: which way is up, from the IMU alone, and what it last did.
#[derive(Clone, Debug)]
pub struct PolicyLoop<T: Float = f64> {
    policy: Arc<Policy>,
    stance: Vec<T>,
    reach: T,
    period: Duration,
    pub filter: ComplementaryAttitude<T>,
    attitude: Option<Attitude<T>>,
    action: Vec<f32>,
}

impl<T: Float> PolicyLoop<T> {
    /// Forgets the last run.
    pub fn restart(&mut self) { (self.attitude = None, self.action.fill(0.0)); }

    fn look(&mut self, imu: &ImuSample<T>) -> Result<Vector3<T>> {
        let attitude = self.attitude.get_or_insert_with(|| Attitude { rotation: level(&imu.acceleration, T::zero()), ..Attitude::default() });
        self.filter.step(attitude, imu, None, self.period).map_err(|_| Error::Settings("the IMU gives something that is not a number".to_owned()))?;
        Ok(attitude.rotation.inverse() * Vector3::z())
    }

    fn next(&mut self, senses: &Senses<T>) -> Result<JointCommand<T>> {
        let (joints, command) = (&senses.joints, &senses.command);
        fits("joints", joints.positions.len(), self.stance.len())?;
        let up = self.look(&senses.imu)?;
        let f = |v: T| v.to_f64() as f32;
        let mut seen: Vec<f32> = senses.imu.angular_velocity.iter().chain(&up).map(|&v| f(v)).collect();
        seen.extend(joints.positions.iter().zip(&self.stance).map(|(&v, &rest)| f(v - rest)));
        seen.extend(joints.velocities.iter().map(|&v| f(v)));
        seen.extend(&self.action);
        seen.extend([command.forward, command.sideways, command.turn].map(f));
        self.action = self.policy.act(&seen)?;
        let positions = self.stance.iter().zip(&self.action).map(|(&rest, &a)| rest + T::lit(f64::from(a)) * self.reach).collect();
        Ok(JointCommand::Targets { positions, feed_forward: None })
    }
}

impl<T: Float> ControlLoop<T> for PolicyLoop<T> {
    fn step(&mut self, senses: &Senses<T>) -> thunderjaw_sim::Result<JointCommand<T>> {
        self.next(senses).map_err(|error| match error {
            Error::Sim(error) => error,
            other => thunderjaw_sim::Error::Outside(Box::new(other)),
        })
    }
}
