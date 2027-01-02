//! What a person does to the robots: who drives each, and by which orders.

use std::collections::BTreeSet;

use thunderjaw_core::{Action, RobotId};
use thunderjaw_sim::{Cue, Scenario};

/// Who drives each robot, and every order that was given by hand.
///
/// Moments are counted in steps. What happens at step 5 happens as the run
/// has made five steps, and acts in its sixth. So the same orders come at the
/// same moment whenever the run is played from its start again.
#[derive(Clone, Debug, Default)]
pub(crate) struct Hands {
    /// In the order of their starts.
    turns: Vec<Turn>,
    /// In the order of their steps.
    orders: Vec<Order>,
}

/// The time during which a person drives a robot.
#[derive(Clone, Copy, Debug)]
struct Turn {
    /// By its place in the scenario.
    robot: usize,
    from: i64,
    /// None while it lasts.
    to: Option<i64>,
}

#[derive(Clone, Copy, Debug)]
struct Order {
    step: i64,
    robot: RobotId,
    action: Action,
}

impl Hands {
    /// Whether a person drives this robot now.
    pub(crate) fn drive(&self, robot: usize) -> bool {
        self.turns.iter().any(|turn| turn.is_of(robot))
    }

    /// At which steps the person took this robot over.
    pub(crate) fn taken_over(&self, robot: usize) -> impl Iterator<Item = i64> {
        let turns = self.turns.iter().filter(move |turn| turn.robot == robot);
        turns.map(|turn| turn.from)
    }

    /// The person takes the robot over from the script, and it stops: nobody
    /// has pressed a key yet.
    pub(crate) fn take(&mut self, robot: RobotId, step: i64) {
        let at = usize::from(robot.0);
        if !self.drive(at) {
            self.turns.push(Turn {
                robot: at,
                from: step,
                to: None,
            });
            self.order(robot, step, Action::Stop);
        }
    }

    /// The script has the robot again, which stands until its next order.
    pub(crate) fn give_back(&mut self, robot: RobotId, step: i64) {
        let at = usize::from(robot.0);
        if let Some(turn) = self.turns.iter_mut().find(|turn| turn.is_of(at)) {
            turn.to = Some(step);
            if self.goes(robot) {
                self.order(robot, step, Action::Stop);
            }
        }
    }

    /// Whether the last order by hand for this robot was not to stop.
    fn goes(&self, robot: RobotId) -> bool {
        let told = self.orders.iter().rev().find(|order| order.robot == robot);
        told.is_some_and(|order| order.action != Action::Stop)
    }

    /// The person gives this order. None comes at an earlier step than the one
    /// before it.
    pub(crate) fn order(&mut self, robot: RobotId, step: i64, action: Action) {
        let order = Order {
            step,
            robot,
            action,
        };
        self.orders.push(order);
    }

    /// What was ordered at this step, in the order that it was.
    pub(crate) fn orders_at(&self, step: i64) -> impl Iterator<Item = (RobotId, Action)> {
        let first = self.orders.partition_point(|order| order.step < step);
        let orders = self.orders[first..].iter();
        let orders = orders.take_while(move |order| order.step == step);
        orders.map(|order| (order.robot, order.action))
    }

    /// Forgets all that was done, but not who drives.
    pub(crate) fn begin_again(&mut self) {
        self.orders.clear();
        self.turns.retain(|turn| turn.to.is_none());
        for turn in &mut self.turns {
            turn.from = 0;
        }
    }

    /// Whether this line of the scenario's script is left out, because its
    /// robot is driven by hand as it comes.
    pub(crate) fn leave_out(&self, cue: &Cue, scenario: &Scenario) -> bool {
        let step = cue.steps_before(scenario.step);
        self.turns.iter().any(|turn| {
            (scenario.robots.get(turn.robot)).is_some_and(|robot| robot.name == cue.robot)
                && (turn.from..turn.to.unwrap_or(i64::MAX)).contains(&step)
        })
    }

    /// The scenario that is played while these hands are in it: the same, but
    /// for the lines of the script that are left out. An order of the script
    /// would otherwise count for more than one by hand.
    pub(crate) fn cut(&self, scenario: &Scenario) -> Scenario {
        let mut cut = scenario.clone();
        cut.script.retain(|cue| !self.leave_out(cue, scenario));
        cut
    }

    /// The scenario that gives the same run without these hands: the
    /// [cut](Self::cut) one, with each order by hand as a line of its script.
    /// Whoever drives at this step lets go of the keys. The run takes so many
    /// steps in all.
    pub(crate) fn written_into(&self, scenario: &Scenario, now: i64, steps: i64) -> Scenario {
        let mut hands = self.clone();
        for turn in self.turns.iter().filter(|turn| turn.to.is_none()) {
            let robot = RobotId(turn.robot.try_into().expect("a robot's id gave it"));
            if self.goes(robot) {
                hands.order(robot, now, Action::Stop);
            }
        }
        // What was ordered after the last step began never acted.
        let acted = hands.orders.iter().filter(|order| order.step < steps);
        let by_hand = acted.map(|order| Cue {
            time: scenario.step * order.step,
            robot: scenario.robots[usize::from(order.robot.0)].name.clone(),
            order: order.action,
        });
        let mut script: Vec<_> = by_hand.collect();
        let given = script.len();

        let mut whole = self.cut(scenario);
        whole.script.sort_by_key(|cue| cue.time);
        script.append(&mut whole.script);
        let (by_hand, rest) = script.split_at_mut(given);
        // An order of the script comes after one by hand in the same step. It
        // can have any time since the step before, and a run sorts by these.
        let times: BTreeSet<_> = by_hand.iter().map(|cue| cue.time).collect();
        for cue in rest {
            let acts = scenario.step * cue.steps_before(scenario.step);
            if times.contains(&acts) {
                cue.time = acts;
            }
        }
        script.sort_by_key(|cue| cue.time);
        whole.script = script;
        whole
    }
}

impl Turn {
    fn is_of(&self, robot: usize) -> bool {
        self.robot == robot && self.to.is_none()
    }
}
