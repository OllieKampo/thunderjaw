use crate::{BodyState, Error, Result, Robot, Shove, Strain, Touch, World};
use serde::{Deserialize, Serialize};
use std::path::Path;
use std::sync::Arc;
use thunderjaw_core::{Action, Duration, Float, FootContacts, JointCommand, JointState, Solid, Transform3, Twist3, Vector3};
use thunderjaw_dynamics::contact::{Impulses, Soft};
use thunderjaw_dynamics::{Gains, Inertia, Machine, Motion, Motor, Push, Scratch, Site, State, Wrench3, load};

/// A robot of links and joints, moved by gravity and its motors, that meets the ground and every
/// solid of the world. Until its first order, and after a stop, its motors hold every joint where
/// it is, if they have the gains for it.
#[derive(Clone)]
pub struct DynamicRobot<T: Float = f64> {
    pub machine: Machine<T>,
    /// What pushes it all the time, such as wind.
    pub pushes: Vec<Push<T>>,
    shoves: Vec<(Push<T>, Duration)>, // and for how much longer
    feet: Vec<usize>,                 // which of its parts they are
    motion: Motion<T>,
    order: JointCommand<T>,
    scratch: Scratch<T>,
    seen: BodyState<T>,
    joints: JointState<T>,
    down: FootContacts<T>,
    strain: Vec<Strain<T>>,
}

impl<T: Float> DynamicRobot<T> {
    pub fn new(machine: Machine<T>, state: State<T>) -> Result<Self> {
        let (mut scratch, body) = (Scratch::default(), machine.body());
        body.look(&state, &mut scratch)?;
        let feet = body.feet();
        let (seen, joints, down) = (BodyState::at_rest(state.pose), JointState::default(), FootContacts::default());
        let (motion, order) = (Motion::new(state), JointCommand::Torques(vec![]));
        let mut new = Self { machine, pushes: vec![], shoves: vec![], feet, motion, order, scratch, seen, joints, down, strain: vec![] };
        new.stop();
        new.show();
        Ok(new)
    }

    pub fn motion(&self) -> &Motion<T> { &self.motion }
    /// Which of its parts it stands on.
    pub fn stands_on(&self) -> &[usize] { &self.feet }

    /// Puts it somewhere else, moving as the state says, with nothing left of what it did before.
    pub fn restart(&mut self, state: &State<T>) -> Result<()> {
        self.machine.body().look(state, &mut self.scratch)?;
        self.motion.restart(state);
        self.shoves.clear();
        self.stop();
        self.show();
        self.seen.acceleration = Vector3::zeros();
        Ok(())
    }

    fn stop(&mut self) {
        let hold = JointCommand::Targets { positions: self.motion.state.positions.clone(), feed_forward: None };
        let limp = || JointCommand::Torques(vec![T::zero(); self.machine.motors.len()]);
        self.order = if self.machine.check(&hold).is_ok() { hold } else { limp() };
    }

    /// What sensors see of the motion.
    fn show(&mut self) {
        let State { pose, twist, positions, velocities } = &self.motion.state;
        (self.seen.pose, self.seen.twist) = (*pose, if self.machine.body().is_floating() { *twist } else { Twist3::zero() });
        self.joints.positions.clone_from(positions);
        self.joints.velocities.clone_from(velocities);
        self.joints.efforts.clone_from(&self.motion.torques);
        (self.down.forces.clear(), self.down.touching.clear());
        for &foot in &self.feet {
            let force = self.motion.force_on(foot);
            (self.down.forces.push(force), self.down.touching.push(force != Vector3::zeros()));
        }
        self.strain.clear();
        self.strain.extend(self.machine.motors.iter().zip(&self.motion.torques).zip(velocities).map(|((motor, &torque), &speed)| {
            let along = if torque < T::zero() { -T::one() } else { T::one() };
            let most = motor.limit(speed * along);
            Strain { torque: if most > T::zero() { (torque.abs() / most).min(T::one()) } else { T::one() }, speed: speed.abs() / motor.no_load }
        }));
    }

    /// The hardest push of anything that it does not stand on: a wall, or the ground under
    /// something that is not a foot.
    fn touch(&self) -> Option<Touch<T>> {
        let stands = |part, normal: &Vector3<T>| self.feet.contains(&part) && normal.z > T::lit(0.5);
        let hard = self.motion.contacts.iter().map(|c| (c, c.force.dot(&c.normal))).filter(|(c, force)| *force > T::zero() && !stands(c.part, &c.normal));
        let (hardest, _) = hard.max_by(|a, b| a.1.partial_cmp(&b.1).expect("a finite force"))?;
        Some(Touch { solid: hardest.solid, point: hardest.point, normal: hardest.normal })
    }
}

impl<T: Float> Robot<T> for DynamicRobot<T> {
    fn state(&self) -> &BodyState<T> { &self.seen }
    fn joints(&self) -> Option<&JointState<T>> { Some(&self.joints) }
    fn feet(&self) -> Option<&FootContacts<T>> { if self.feet.is_empty() { None } else { Some(&self.down) } }
    fn strain(&self) -> &[Strain<T>] { &self.strain }

    fn check(&self, action: &Action<T>) -> Result<()> {
        match action {
            Action::Joints(order) => Ok(self.machine.check(order)?),
            Action::Stop => Ok(()),
            Action::Velocity(_) => Err(Error::NeedsLoop),
            _ => Err(Error::CannotObey { robot: "robot of links", action: "thrust" }),
        }
    }

    fn command(&mut self, action: &Action<T>) -> Result<()> {
        self.check(action)?;
        if let Action::Joints(order) = action { self.order.clone_from(order) } else { self.stop() }
        Ok(())
    }

    fn push(&mut self, shove: &Shove<T>) -> Result<()> {
        let body = self.machine.body();
        let site = match &shove.on {
            Some(name) => body.find(name)?,
            None => Site { link: None, place: Transform3 { translation: body.inertia(None).center, ..Transform3::identity() } },
        };
        self.shoves.push((Push { site, wrench: Wrench3 { force: shove.force, torque: Vector3::zeros() } }, shove.time));
        Ok(())
    }

    fn advance(&mut self, world: &World, dt: Duration) -> Result<Option<Touch<T>>> {
        let before = self.seen.velocity();
        let lasting = self.pushes.len();
        self.pushes.extend(self.shoves.iter().map(|(push, _)| *push));
        let done = self.machine.step(&mut self.motion, &self.order, &self.pushes, world, dt, &mut self.scratch);
        self.pushes.truncate(lasting);
        done?;
        self.shoves.retain_mut(|(_, left)| { *left = *left - dt; *left > Duration::ZERO });
        self.show();
        self.seen.acceleration = (self.seen.velocity() - before) / dt.as_secs::<T>();
        Ok(self.touch())
    }

    fn solids(&mut self, tell: &mut dyn FnMut(Solid<T>)) {
        let body = self.machine.body();
        let now = body.look(&self.motion.state, &mut self.scratch).expect("it has just been there");
        body.parts().iter().for_each(|part| tell(now.solid(part)));
    }
}

/// A robot from a file, as a scenario names it. Loading the scenario puts the file itself in
/// its place, so that a saved scenario or a log has the whole robot in it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Dynamic {
    /// An MJCF or URDF file, beside the scenario.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub file: Option<String>,
    /// What stands in that file.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub text: Option<String>,
    /// What the file asks for and may be left out.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub leave_out: Vec<String>,
    /// A posture that the file names. Without one every joint is at zero.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub posture: Option<String>,
    /// A URDF file does not say whether the robot is bolted down.
    #[serde(default, skip_serializing_if = "core::ops::Not::not")]
    pub floating: bool,
    /// How each motor holds its joint at a target, where the file does not say.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gains: Option<Gains>,
    /// The parts it stands on, by name. If left out, the furthest part of each leg.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub feet: Vec<String>,
    /// What it carries.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub load: Option<Load>,
    #[serde(default)]
    pub contact: ContactModel,
}

/// Something heavy that is strapped on, the same all through and never touching anything.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Load {
    pub mass: f64,       // kg
    pub at: [f64; 3],    // its middle, m
    pub size: [f64; 3],  // m, and nothing for a point
    /// A link or a place that the robot's file names. The base if left out.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub on: Option<String>,
}

/// How hard everything is that it meets.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum ContactModel {
    /// Nothing gives way. Stable at long steps, and the one to begin with.
    Hard(Impulses),
    /// Everything gives way a little, as in MuJoCo.
    Soft(Soft),
}

impl Default for ContactModel {
    fn default() -> Self { Self::Hard(Impulses::default()) }
}

impl Dynamic {
    /// The same, with the file read.
    pub fn from_file(path: impl AsRef<Path>, leave_out: &[&str]) -> Result<Self> {
        let path = path.as_ref();
        let mut new = Self { file: Some(path.to_string_lossy().into_owned()), leave_out: leave_out.iter().map(|&s| s.to_owned()).collect(), ..Self::default() };
        new.fetch(Path::new(""))?;
        Ok(new)
    }

    pub(crate) fn fetch(&mut self, beside: &Path) -> Result<()> {
        let Some(file) = &self.file else { return Ok(()) };
        let path = beside.join(file);
        self.text = Some(std::fs::read_to_string(&path).map_err(|e| Error::Scenario(format!("{}: {e}", path.display())))?);
        self.file = None;
        Ok(())
    }

    /// The robot that it stands for, ready to be added to a simulation.
    pub fn robot<T: Float>(&self, start: Transform3<T>, joints: &[T]) -> Result<DynamicRobot<T>> {
        let said = |e: thunderjaw_dynamics::Error| Error::Scenario(e.to_string());
        let Some(text) = &self.text else { return Err(Error::Scenario(format!("{} is not read yet: load the scenario from its file", self.file.as_deref().unwrap_or("the robot's file")))) };
        let leave_out: Vec<&str> = self.leave_out.iter().map(String::as_str).collect();
        let is_urdf = text.contains("<robot");
        let loaded = if is_urdf { load::urdf_text(text, self.floating, &leave_out) } else { load::mjcf_text(text, &leave_out) }.map_err(said)?;
        let mut state = match &self.posture {
            Some(wanted) => loaded.postures.into_iter().find(|(name, _)| name == wanted).ok_or_else(|| Error::NoSuchName(wanted.clone()))?.1,
            None => loaded.start,
        }.cast::<T>();
        if !joints.is_empty() { state.positions = joints.to_vec() }
        // The file says how high the robot stands, and the scenario where.
        state.pose = start * state.pose;
        let mut body = loaded.body;
        if !self.feet.is_empty() { body.set_feet(&self.feet)? }
        if let Some(load) = &self.load {
            let on = load.on.as_ref().map_or(Ok(Site { link: None, place: Transform3::identity() }), |name| body.find(name))?;
            let place = on.place * Transform3 { translation: load.at.into(), ..Transform3::identity() };
            let loaded = body.inertia(on.link).with(&Inertia::cuboid(load.mass, load.size.into()).moved(&place));
            body.set_inertia(on.link, loaded)?;
        }
        let mut machine = Machine::new(body.cast());
        machine.motors = loaded.motors.iter().map(Motor::cast).collect();
        for motor in &mut machine.motors { motor.gains = motor.gains.or(self.gains.map(|gains| gains.cast())) }
        machine.contact = match &self.contact { ContactModel::Hard(hard) => Arc::new(hard.cast()), ContactModel::Soft(soft) => Arc::new(soft.cast()) };
        DynamicRobot::new(machine, state).map_err(|e| Error::Scenario(e.to_string()))
    }
}
