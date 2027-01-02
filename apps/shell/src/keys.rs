//! What a robot is told by the arrow keys.

use thunderjaw_core::nalgebra::ComplexField;
use thunderjaw_core::{Action, VelocityCommand};
use thunderjaw_sim::{Limits, RobotModel};

/// The order for each way to hold the arrow keys, so that a front end only has
/// to pick one and send it.
///
/// The first place is 1 if Shift is held, for all of the robot's speed in
/// place of half. The second is 0 for back, 1 for neither and 2 for ahead, and
/// the third is 0 for right, 1 for neither and 2 for left.
pub type Keys = [[[Action; 3]; 3]; 2];

/// The orders for a robot of this kind.
pub(crate) fn keys(model: &RobotModel) -> Keys {
    let ways = [-1.0, 0.0, 1.0];
    [0.5, 1.0].map(|share| {
        ways.map(|along| ways.map(|round| order(model, share * along, share * round, round)))
    })
}

/// The order for this share of the top speed and of the fastest turn, with the
/// front wheels of a car all the way to one side.
fn order(model: &RobotModel, along: f64, round: f64, wheels: f64) -> Action {
    let by_limits = |limits: &Limits| (along * limits.speed, round * limits.turn);
    let (forward, turn) = match model {
        RobotModel::DiffDrive(drive) => by_limits(&drive.limits),
        RobotModel::Omni(omni) => by_limits(&omni.limits),
        // Its wheels point where the arrow does, so it turns the other way
        // round when it goes back. At rest it cannot turn.
        RobotModel::Ackermann(car) => {
            let forward = along * car.speed;
            let curve = ComplexField::tan(wheels * car.max_steer) / car.wheel_base;
            (forward, forward * curve)
        }
        // The simulator may come to have more kinds than this knows.
        _ => by_limits(&Limits::default()),
    };
    if forward == 0.0 && turn == 0.0 {
        return Action::Stop;
    }
    Action::Velocity(VelocityCommand {
        forward: readable(forward),
        turn: readable(turn),
        ..VelocityCommand::default()
    })
}

/// The number to three digits, for a person reads it in the log.
fn readable(number: f64) -> f64 {
    format!("{number:.2e}").parse().expect("it is a number")
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_sim::{Ackermann, DiffDrive, Omni};

    fn velocities(model: &RobotModel) -> Vec<(f64, f64)> {
        let orders = keys(model).into_iter().flatten().flatten();
        let velocities = orders.map(|order| match order {
            Action::Velocity(order) => (order.forward, order.turn),
            _ => (0.0, 0.0),
        });
        velocities.collect()
    }

    #[test]
    fn half_or_all_of_what_a_robot_can_do() {
        let limits = Limits {
            speed: 1.2,
            turn: 3.0,
            ..Limits::default()
        };
        let drive = DiffDrive {
            limits,
            ..DiffDrive::default()
        };
        let half = [
            [(-0.6, -1.5), (-0.6, 0.0), (-0.6, 1.5)],
            [(0.0, -1.5), (0.0, 0.0), (0.0, 1.5)],
            [(0.6, -1.5), (0.6, 0.0), (0.6, 1.5)],
        ];
        let all = half.map(|row| row.map(|(forward, turn)| (2.0 * forward, 2.0 * turn)));
        let wanted = [half, all].concat().concat();
        assert_eq!(velocities(&RobotModel::DiffDrive(drive)), wanted);
        assert_eq!(velocities(&RobotModel::Omni(Omni { limits })), wanted);
        let none = keys(&RobotModel::DiffDrive(drive))[0][1][1];
        assert_eq!(none, Action::Stop);
    }

    #[test]
    fn the_wheels_of_a_car_point_where_the_arrow_does() {
        let car = Ackermann::default();
        // tan(0.6) / 0.5 m, at half a metre a second.
        let wanted = [
            [(-0.5, 0.684), (-0.5, 0.0), (-0.5, -0.684)],
            [(0.0, 0.0); 3],
            [(0.5, -0.684), (0.5, 0.0), (0.5, 0.684)],
        ];
        let found = velocities(&RobotModel::Ackermann(car));
        assert_eq!(found[..9], wanted.concat());
        assert_eq!(found[9], (-1.0, 1.37));
    }
}
