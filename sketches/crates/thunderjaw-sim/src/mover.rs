use crate::{Route, Shape, Solid, SolidId, World};
use thunderjaw_core::{Duration, Float, Point3, Rotation, Transform3, Vector3};

/// Something solid that follows a route: a trolley, a door, a person. Arrives in 0.9.0.
#[derive(Clone, Debug)]
pub struct Mover<T: Float = f64> {
    figure: Figure<T>,
    route: Route<T>,
    /// 0 follows the script whatever happens. 1 stops for a robot in its way.
    pub reactivity: T,
    clock: Duration, // time spent on the route, which runs slow while it gives way
    walked: T,       // m, which sets the swing of a person's legs
    pub position: Point3<T>, // with the velocity, its true track, for scoring trackers
    pub velocity: Vector3<T>,
    heading: T,
    parts: Vec<SolidId>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Figure<T: Float = f64> {
    Solid(Solid<T>),
    /// A body and two legs that swing in step with the pace.
    Person { height: T },
}

impl<T: Float> Mover<T> {
    pub fn new(figure: Figure<T>, route: Route<T>, world: &mut World) -> Self {
        let (position, velocity) = route.at(Duration::ZERO);
        let heading = velocity.y.atan2(velocity.x);
        let (clock, walked, reactivity) = (Duration::ZERO, T::zero(), T::zero());
        let mut mover =
            Self { figure, route, reactivity, clock, walked, position, velocity, heading, parts: vec![] };
        mover.parts = mover.solids().into_iter().map(|solid| world.add(solid)).collect();
        mover
    }

    /// Moves along the route. `robots` are where the robots stood at the end of the last step,
    /// so the answer never depends on the order in which things move.
    pub(crate) fn advance(&mut self, robots: &[Point3<T>], dt: Duration, world: &mut World) {
        let pace = T::one() - self.reactivity * self.crowding(robots);
        let spent = Duration::from_nanos((dt.as_nanos() as f64 * pace.to_f64()).round() as i64);
        self.clock = self.clock + spent;
        let (position, along) = self.route.at(self.clock);
        self.walked += (position - self.position).norm();
        self.velocity = along * pace;
        self.position = position;
        if along.norm_squared() > T::zero() {
            self.heading = along.y.atan2(along.x);
        }
        for (id, solid) in self.parts.iter().zip(self.solids()) {
            world.place(*id, solid.at);
        }
    }

    /// Which of the world's solids it is made of.
    pub(crate) fn parts(&self) -> &[SolidId] { &self.parts }

    /// How much the nearest robot ahead is in the way: 0 from 2 m, up to 1 at 0.8 m.
    fn crowding(&self, robots: &[Point3<T>]) -> T {
        let ahead = Vector3::new(self.heading.cos(), self.heading.sin(), T::zero());
        robots
            .iter()
            .map(|robot| robot - self.position)
            .filter(|gap| gap.dot(&ahead) > T::zero())
            .map(|gap| ((T::lit(2.0) - gap.xy().norm()) / T::lit(1.2)).clamp(T::zero(), T::one()))
            .fold(T::zero(), |most, one| most.max(one))
    }

    /// The figure's solids in the world, as it stands now.
    fn solids(&self) -> Vec<Solid<T>> {
        let l = T::lit;
        let turned = Rotation::from_euler_angles(T::zero(), T::zero(), self.heading);
        let at = Transform3::new(turned, self.position.coords);
        match self.figure {
            Figure::Solid(solid) => vec![Solid::new(solid.shape, at * solid.at)],
            Figure::Person { height } => {
                let hip = height * l(0.5);
                // One full swing of both legs for every 0.8 body heights walked.
                let swing = (T::two_pi() * self.walked / (height * l(0.8))).sin() * l(0.4);
                let leg = |side: f64, swing: T| {
                    let joint = Transform3::from_translation(T::zero(), l(side), hip);
                    let turn = Rotation::from_euler_angles(T::zero(), swing, T::zero());
                    let hang = Transform3::from_translation(T::zero(), T::zero(), -hip * l(0.48));
                    let shape = Shape::Capsule { radius: l(0.07), height: hip * l(0.96) };
                    Solid::new(shape, at * joint * Transform3::new(turn, Vector3::zeros()) * hang)
                };
                let trunk = Shape::Capsule { radius: l(0.18), height: height * l(0.55) };
                let chest = Transform3::from_translation(T::zero(), T::zero(), height * l(0.72));
                vec![Solid::new(trunk, at * chest), leg(0.1, swing), leg(-0.1, -swing)]
            }
        }
    }
}
