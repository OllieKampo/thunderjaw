mod common;
use common::*;
use thunderjaw_core::Rng;
use thunderjaw_gym::*;

/// Everything that comes out of some hundred steps.
fn run(batch: &mut BatchEnv<Box<dyn Env>>, steps: usize, size: f64) -> (Vec<Rows>, Tally) {
    let (mut rows, mut rng) = (batch.rows(), Rng::new(3));
    batch.reset(&mut rows.observations).unwrap();
    let mut all = vec![rows.clone()];
    for _ in 0..steps {
        batch.step(&anything(&mut rng, batch.len() * batch.sizes().action, size), rows.each()).unwrap();
        all.push(rows.clone());
    }
    (all, batch.take_tally())
}

fn tasks() -> [Task; 3] { [PendulumTask::default().into(), CartPoleTask::default().into(), walking().into()] }

#[test]
fn any_number_of_threads_gives_the_same() {
    for task in tasks() {
        let of = |threads: usize| {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
            pool.install(|| run(&mut task.batch::<f64>(37, 7).unwrap(), 120, 1.5))
        };
        let (one, three) = (of(1), of(3));
        assert_eq!(one, three);
        assert!(one.1.failed > 0 || matches!(task, Task::Pendulum(_)));
    }
}

#[test]
fn a_seed_is_the_whole_batch_and_another_seed_another() {
    let of = |seed: u64| run(&mut walking().into_task().batch::<f64>(5, seed).unwrap(), 30, 0.5).0;
    assert_eq!(of(1), of(1));
    assert_ne!(of(1), of(2));
    // An environment does not care how many others there are.
    let more = run(&mut CartPoleTask::default().into_task().batch::<f64>(9, 1).unwrap(), 0, 0.0).0;
    let fewer = run(&mut CartPoleTask::default().into_task().batch::<f64>(4, 1).unwrap(), 0, 0.0).0;
    assert_eq!(more[0].observations[..16], fewer[0].observations);
}

trait IntoTask { fn into_task(self) -> Task; }
impl<T: Into<Task>> IntoTask for T { fn into_task(self) -> Task { self.into() } }

#[test]
fn an_attempt_that_ends_shows_its_end_and_begins_again() {
    let mut batch = CartPoleTask::default().into_task().batch::<f64>(3, 1).unwrap();
    let mut rows = batch.rows();
    batch.reset(&mut rows.observations).unwrap();
    let mut steps = 0;
    while !rows.failed[1] {
        batch.step(&[0.0, 1.0, 0.0], rows.each()).unwrap();
        steps += 1;
    }
    assert!((8..12).contains(&steps), "{steps}"); // as in Gymnasium, about ten with a full push
    let (last, next) = (&rows.last[4..8], &rows.observations[4..8]);
    assert!(last[1].abs() > 0.2, "{last:?}");
    assert!(next.iter().all(|v| v.abs() <= 0.05), "{next:?}");
    assert_eq!((rows.failed.clone(), rows.timed_out.clone(), rows.rewards[1]), (vec![false, true, false], vec![false; 3], 1.0));
    assert_eq!(batch.ages().collect::<Vec<_>>(), [steps, 0, steps]);
    let tally = batch.take_tally();
    assert_eq!((tally.episodes, tally.failed, tally.length, tally.reward), (1, 1, f64::from(steps), f64::from(steps)));
    assert_eq!(batch.take_tally(), Tally::default());
}

#[test]
fn time_runs_out_when_it_should() {
    let mut batch = PendulumTask::default().into_task().batch::<f64>(2, 1).unwrap();
    assert_eq!(batch.limit(), 200);
    let mut rows = batch.rows();
    batch.reset(&mut rows.observations).unwrap();
    batch.set_ages(&[0, 150]).unwrap();
    for step in 1..=200 {
        batch.step(&[0.0; 2], rows.each()).unwrap();
        assert_eq!(rows.timed_out, [step == 200, step == 50], "{step}");
        assert_eq!(rows.failed, [false; 2]);
    }
}

#[test]
fn only_the_marked_ones_begin_again() {
    let mut batch = CartPoleTask::default().into_task().batch::<f64>(3, 1).unwrap();
    let mut rows = batch.rows();
    batch.reset(&mut rows.observations).unwrap();
    for _ in 0..5 { batch.step(&[0.5; 3], rows.each()).unwrap() }
    let before = rows.observations.clone();
    batch.reset_where(&[false, true, false], &mut rows.observations).unwrap();
    assert_eq!((&rows.observations[..4], &rows.observations[8..]), (&before[..4], &before[8..]));
    assert_ne!(rows.observations[4..8], before[4..8]);
    assert_eq!(batch.ages().collect::<Vec<_>>(), [5, 0, 5]);
}

#[test]
fn arrays_that_do_not_fit_move_nothing() {
    let mut batch = CartPoleTask::default().into_task().batch::<f64>(3, 1).unwrap();
    let mut rows = batch.rows();
    batch.reset(&mut rows.observations).unwrap();
    let message = |result: Result<()>| result.unwrap_err().to_string();
    assert_eq!(message(batch.step(&[0.0; 4], rows.each())), "expected 3 numbers in the actions, and not 4");
    assert_eq!(message(batch.step(&[0.0, f32::NAN, 0.0], rows.each())), "the action for environment 1 is not a number");
    rows.rewards.pop();
    assert_eq!(message(batch.step(&[0.0; 3], rows.each())), "expected 3 rewards, and not 2");
    assert_eq!(batch.ages().collect::<Vec<_>>(), [0; 3]);
    assert!(CartPoleTask::default().into_task().batch::<f64>(0, 1).is_err());
}

/// A task whose physics breaks in the third step of some attempts.
struct Fragile { steps: u32, breaks: bool }
impl Env for Fragile {
    fn sizes(&self) -> Sizes { Sizes { seen: 1, hidden: 0, action: 1 } }
    fn limit(&self) -> u32 { 5 }
    fn reset(&mut self, seed: u64, observation: &mut [f32]) -> Result<()> {
        (self.steps, self.breaks) = (0, seed % 2 == 1);
        observation[0] = 7.0;
        Ok(())
    }
    fn step(&mut self, _: &[f32], observation: &mut [f32]) -> Result<StepResult> {
        self.steps += 1;
        observation[0] = 8.0;
        if self.breaks && self.steps == 3 { return Err(thunderjaw_dynamics::Error::NotFinite.into()) }
        Ok(StepResult { reward: 1.0, failed: false })
    }
}

#[test]
fn broken_physics_ends_one_attempt_and_is_not_forgotten() {
    let mut batch = BatchEnv::new(8, 1, |_| Ok(Fragile { steps: 0, breaks: false })).unwrap();
    let mut rows = batch.rows();
    batch.reset(&mut rows.observations).unwrap();
    let breaks: Vec<bool> = batch.envs().map(|env| env.breaks).collect();
    assert!(breaks.contains(&true) && breaks.contains(&false));
    for _ in 0..3 { batch.step(&[0.0; 8], rows.each()).unwrap() }
    assert_eq!(rows.failed, breaks);
    let troubles = batch.take_troubles();
    assert_eq!(troubles.iter().map(|trouble| trouble.env).collect::<Vec<_>>(), (0..8).filter(|&i| breaks[i]).collect::<Vec<_>>());
    for trouble in &troubles {
        assert!(trouble.seed % 2 == 1 && matches!(trouble.error, Error::Dynamics(_)));
        assert_eq!((rows.rewards[trouble.env], rows.last[trouble.env], rows.observations[trouble.env]), (0.0, 0.0, 7.0));
    }
    assert!(batch.take_troubles().is_empty());
}
