#![allow(dead_code)]
use thunderjaw_core::{Float, JointCommand, Point3, Rng, Rotation, Transform3, Twist3, Vector3};
use thunderjaw_dynamics::*;

/// What the file asks for and is not there yet: its feet pass through one another.
pub const LEAVE_OUT: [&str; 1] = ["own contact"];

pub fn quadruped() -> load::Loaded {
    load::mjcf(concat!(env!("CARGO_MANIFEST_DIR"), "/../thunderjaw-dynamics/tests/models/quadruped.xml"), &LEAVE_OUT).unwrap()
}

/// Somewhere, moving somehow.
pub fn any_state<T: Float>(body: &ArticulatedBody<T>, rng: &mut Rng) -> State<T> {
    let mut one = |size: f64| T::lit(rng.gaussian(0.0, size));
    let mut v = |size: f64| Vector3::new(one(size), one(size), one(size));
    let mut state = body.at_rest(Transform3::new(Rotation::from_scaled_axis(v(2.0)), v(1.0)));
    state.twist = Twist3 { linear: v(1.0), angular: v(2.0) };
    state.positions.iter_mut().for_each(|p| *p = one(1.0));
    state.velocities.iter_mut().for_each(|p| *p = one(4.0));
    state
}

/// Without anything that takes energy away.
pub fn loose(body: &ArticulatedBody) -> ArticulatedBody {
    let mut body = body.clone();
    for i in 0..body.links().len() { body.change_joint(i, |joint| joint.damping = 0.0) }
    body
}

/// The quadruped with motors that hold it up, and the state in which it stands.
pub fn standing(stiffness: f64) -> (Machine, State) {
    let loaded = quadruped();
    let mut state = loaded.postures[0].1.clone();
    state.pose.translation.z -= 0.21 - 0.181143744430263 - 0.015; // its feet touch the floor
    let mut machine = loaded.machine();
    machine.motors.fill(Motor::servo(stiffness, 0.5, 5.0));
    (machine, state)
}

pub fn targets(positions: &[f64]) -> JointCommand { JointCommand::Targets { positions: positions.to_vec(), feed_forward: None } }

/// The plainest gait: two feet across from one another swing while the other two push back.
/// Nothing looks at where the robot is, so it does not keep its heading.
pub struct Trot { pub speed: f64, pub period: f64, pub begin: f64, sites: Vec<Site>, rest: Vec<Point3<f64>>, plan: State }

impl Trot {
    pub fn new(body: &ArticulatedBody, stand: &State, speed: f64) -> Self {
        let plan = State { pose: Transform3::identity(), ..stand.clone() };
        let sites: Vec<Site> = body.feet().iter().map(|&foot| { let part = &body.parts()[foot]; Site { link: part.link, place: part.solid.at } }).collect();
        let mut scratch = Scratch::default();
        let now = body.look(&plan, &mut scratch).unwrap();
        let rest = sites.iter().map(|site| now.point(site)).collect();
        Self { speed, period: 0.36, begin: 0.0, sites, rest, plan }
    }

    pub fn at(&mut self, time: f64, body: &ArticulatedBody, scratch: &mut Scratch) -> JointCommand {
        let stride = self.speed * time.min(1.0) * self.period / 2.0;
        let aims: Vec<(Site, Aim)> = (0..4).map(|leg| {
            let phase = (time / self.period + self.begin + if leg == 0 || leg == 3 { 0.0 } else { 0.5 }).fract() * 2.0;
            let (x, z) = if phase < 1.0 { (0.5 - phase, 0.0) } else { (phase - 1.5, 0.03 * ((phase - 1.0) * core::f64::consts::PI).sin()) };
            (self.sites[leg], Aim::Point(self.rest[leg] + Vector3::new(stride * x, 0.0, z)))
        }).collect();
        let found = Reach::default().solve(body, &self.plan, &aims, scratch).unwrap();
        assert!(found.done);
        self.plan.positions = found.positions;
        targets(&self.plan.positions)
    }
}
