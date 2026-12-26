use crate::{ArticulatedBody, Error, Result, Scratch, Site, State};
use nalgebra::{DMatrix, DVector};
use thunderjaw_core::{Float, Point3, Rotation, Transform3, Vector3};

/// Finds the joint positions that bring parts of a body to their goals: inverse kinematics.
/// Damped least squares, Buss (2004), with more damping whenever a step makes things worse.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Reach<T: Float = f64> {
    /// How much it holds back where a small move of a goal takes a large one of the joints, such as
    /// near a straight leg.
    pub damping: T,
    /// Near enough: m, and rad.
    pub tolerance: T,
    pub rounds: u32,
}

impl<T: Float> Default for Reach<T> {
    fn default() -> Self { Self { damping: T::lit(1e-3), tolerance: T::lit(1e-4), rounds: 100 } }
}

/// Where a place on the body should be in the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Aim<T: Float = f64> {
    /// A point, whichever way it is turned. Enough for a foot.
    Point(Point3<T>),
    /// A place and a direction, as a gripper needs.
    Pose(Transform3<T>),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Reached<T: Float = f64> {
    /// One for each joint, and within its range.
    pub positions: Vec<T>,
    /// How far the worst goal is still off, m or rad.
    pub off: T,
    /// Whether that is near enough. If not, this is as near as it gets.
    pub done: bool,
    pub rounds: u32,
}

impl<T: Float> Reach<T> {
    /// Moves the joints only: the base stays where the state has it. It starts from the state, and
    /// of two answers, such as a knee forward or backward, it finds the one nearer to that.
    pub fn solve(&self, body: &ArticulatedBody<T>, from: &State<T>, goals: &[(Site<T>, Aim<T>)], scratch: &mut Scratch<T>) -> Result<Reached<T>> {
        let (first, count, zero) = (body.first(), body.links().len(), T::zero());
        let limits: Vec<_> = body.links().iter().map(|link| link.joint.range.unwrap_or([-T::max_value().unwrap(), T::max_value().unwrap()])).collect();
        let mut state = from.clone();
        for (position, [low, high]) in state.positions.iter_mut().zip(&limits) { *position = position.max(*low).min(*high) }

        let (mut whole, mut one) = (DMatrix::zeros(0, 0), DMatrix::zeros(0, 0));
        let mut off = self.errors(body, &state, goals, scratch)?;
        let (mut damping, mut rounds) = (self.damping, 0);
        while rounds < self.rounds && worst(&off) > self.tolerance {
            rounds += 1;
            let now = body.look(&state, scratch)?;
            whole.resize_mut(off.len(), count, zero);
            let mut row = 0;
            for (site, goal) in goals {
                now.jacobian(site, &mut one);
                let rows = if let Aim::Point(_) = goal { 3 } else { 6 };
                whole.view_mut((row, 0), (rows, count)).copy_from(&one.view((0, first), (rows, count)));
                row += rows;
            }
            // A joint at the end of its range that is asked to go further stays there, and the
            // others are asked again.
            let pull = whole.tr_mul(&off);
            for i in 0..count {
                let [low, high] = limits[i];
                let stuck = state.positions[i] <= low && pull[i] < zero || state.positions[i] >= high && pull[i] > zero;
                if stuck { whole.column_mut(i).fill(zero) }
            }
            let mut square = &whole * whole.transpose();
            for i in 0..off.len() { square[(i, i)] += damping * damping }
            let step = whole.tr_mul(&square.cholesky().ok_or(Error::NotFinite)?.solve(&off));

            let mut next = state.clone();
            for (i, position) in next.positions.iter_mut().enumerate() { *position = (*position + step[i]).max(limits[i][0]).min(limits[i][1]) }
            let then = self.errors(body, &next, goals, scratch)?;
            if then.norm_squared() < off.norm_squared() {
                (state, off) = (next, then);
                damping = (damping * T::lit(0.3)).max(self.damping);
            } else {
                damping *= T::lit(4.0);
                // It no longer moves, so this is as near as it gets.
                if damping > T::lit(1e3) { break }
            }
        }
        let off = worst(&off);
        Ok(Reached { positions: state.positions, off, done: off <= self.tolerance, rounds })
    }

    fn errors(&self, body: &ArticulatedBody<T>, state: &State<T>, goals: &[(Site<T>, Aim<T>)], scratch: &mut Scratch<T>) -> Result<DVector<T>> {
        let now = body.look(state, scratch)?;
        let mut off: Vec<T> = vec![];
        for (site, goal) in goals {
            match goal {
                Aim::Point(point) => off.extend((point - now.point(site)).iter()),
                Aim::Pose(pose) => {
                    let at = now.pose(site);
                    let turn: Rotation<T> = pose.rotation * at.rotation.inverse();
                    let turn: Vector3<T> = turn.scaled_axis();
                    off.extend((pose.translation - at.translation).iter().chain(turn.iter()));
                }
            }
        }
        if off.iter().all(|v| v.is_finite()) { Ok(DVector::from_vec(off)) } else { Err(Error::NotFinite) }
    }
}

fn worst<T: Float>(off: &DVector<T>) -> T { off.amax() }
