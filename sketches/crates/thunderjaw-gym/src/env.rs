use crate::Result;

/// How many numbers go in and out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sizes {
    /// What the robot can sense, and so what a policy may use.
    pub seen: usize,
    /// What only training can know, such as the true speed. It stands behind what is seen.
    pub hidden: usize,
    pub action: usize,
}

impl Sizes {
    pub fn observation(&self) -> usize { self.seen + self.hidden }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepResult {
    pub reward: f32,
    /// It fell, or whatever else ends an attempt at this task. Nothing good can come after.
    pub failed: bool,
}

/// Something to learn: a robot in a world of its own, told what to do and paid for how well it
/// does it. Every array belongs to the caller, and a step takes no new memory once it has run for a while.
pub trait Env: Send {
    fn sizes(&self) -> Sizes;

    /// How many steps an attempt lasts if it does not fail. Whoever runs the environment counts
    /// them, so that many can start at different ages.
    fn limit(&self) -> u32;

    /// Begins again. The seed decides everything that is left to chance, up to the next `reset`.
    fn reset(&mut self, seed: u64, observation: &mut [f32]) -> Result<()>;

    /// Acts for one control period.
    fn step(&mut self, action: &[f32], observation: &mut [f32]) -> Result<StepResult>;

    /// The parts that the reward is made of, and what each has added up to since the last `reset`.
    fn terms(&self) -> (&'static [&'static str], &[f32]) { (&[], &[]) }
}

/// So that one batch can hold a kind that is only known when the program runs, as in Python.
impl<E: Env + ?Sized> Env for Box<E> {
    fn sizes(&self) -> Sizes { (**self).sizes() }
    fn limit(&self) -> u32 { (**self).limit() }
    fn reset(&mut self, seed: u64, observation: &mut [f32]) -> Result<()> { (**self).reset(seed, observation) }
    fn step(&mut self, action: &[f32], observation: &mut [f32]) -> Result<StepResult> { (**self).step(action, observation) }
    fn terms(&self) -> (&'static [&'static str], &[f32]) { (**self).terms() }
}
