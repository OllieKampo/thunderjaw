//! What goes to the window, and when.

use std::path::{Path, PathBuf};

use crate::flow::Flow;
use crate::{Change, Driver, Frame, Jump, Live, Past, Stage, Written};
use serde::Serialize;
use thunderjaw_core::{ClockCommand, Command, Duration, RobotId};
use thunderjaw_sim as sim;

/// A run that a window can watch: one that is [live](Live), or one from the
/// [past](Past).
pub trait Show {
    /// What is wrong if there is none.
    const NONE: &str;

    /// What stands still.
    fn stage(&self) -> &Stage;

    /// Whether that is another one since this was last asked.
    fn has_new_stage(&mut self) -> bool;

    /// What there is to see now, as the frame of this number.
    fn frame(&mut self, number: u64) -> Frame<'_>;

    /// Whether there is anything new to see since the last frame.
    fn changed(&self) -> bool;

    /// Makes what there is to see new again, for a window that has not seen
    /// it.
    fn show_again(&mut self);

    /// Has the plots of this robot from now on, or none: in each frame, or once
    /// in the stage if they stand still.
    fn plot(&mut self, robot: Option<RobotId>) -> sim::Result<()>;

    /// Goes on by this much real time.
    fn pass(&mut self, gone: Duration);

    /// Stays where it is for this much real time.
    fn wait(&mut self, gone: Duration);

    /// Makes up to so many steps of those that it is behind, and says whether
    /// it still is. One from the past never is.
    fn catch_up(&mut self, _steps: u32) -> bool {
        false
    }

    /// Another one takes its place.
    fn leave(&mut self) {}
}

/// A run and the window that watches it.
///
/// Real time goes in through [`pass`](Self::pass), which gives a message back
/// when one should go. Whoever calls it carries it to the window, and hands on
/// what the window says.
pub struct Feed<S = Live> {
    /// The run, or why there is none. Nothing was opened yet if this is none.
    run: Option<Result<S, String>>,
    flow: Flow,
    open: bool,
    /// Whether the window knows what it looks at.
    is_set: bool,
    /// Whether the run waits where it is.
    waits: bool,
}

impl<S> Default for Feed<S> {
    fn default() -> Self {
        Self {
            run: None,
            flow: Flow::default(),
            open: false,
            is_set: false,
            waits: false,
        }
    }
}

/// What goes to the window. The order matters: a frame belongs to the stage
/// before it.
#[derive(Clone, Debug, PartialEq)]
pub enum Message {
    /// What stands still, or why there is nothing to see, as JSON. It is
    /// `{"stage": ...}` with a [`Stage`](crate::Stage) at first, `{"again":
    /// ...}` with all of the same one when something of it is new, such as who
    /// drives or a route that is found only later, `{"refused": "..."}`, or
    /// `"nothing"` if nothing was opened yet.
    Stage(String),
    /// A packed [`Frame`](crate::Frame).
    Frame(Vec<u8>),
}

/// What the window looks at.
#[derive(Serialize)]
#[serde(rename_all = "snake_case")]
enum Looks<'a> {
    Stage(&'a crate::Stage),
    Again(&'a crate::Stage),
    Refused(&'a str),
    Nothing,
}

impl Looks<'_> {
    fn message(&self) -> Message {
        Message::Stage(serde_json::to_string(self).expect("it is plain data"))
    }
}

impl<S: Show> Feed<S> {
    /// Shows this run from now on, or the reason why there is none. The run
    /// before it ends here, and its recording with it.
    pub fn show(&mut self, run: Result<S, String>) {
        if let Some(before) = self.run() {
            before.leave();
        }
        self.run = Some(run);
        self.is_set = false;
        self.flow.forget();
    }

    /// Lets the run wait where it is, or go on. It waits while the window shows
    /// something else. Gives whether it did before.
    pub fn wait(&mut self, waits: bool) -> bool {
        std::mem::replace(&mut self.waits, waits)
    }

    /// The run, or why there is none.
    fn shown(&mut self) -> Result<&mut S, String> {
        match &mut self.run {
            Some(Ok(run)) => Ok(run),
            Some(Err(why)) => Err(why.clone()),
            None => Err(S::NONE.to_owned()),
        }
    }

    /// The window is ready for messages. One that was loaded again says so
    /// once more: the run goes on where it was, and what was on its way is
    /// gone.
    pub fn open(&mut self) {
        self.open = true;
        self.is_set = false;
        self.flow = Flow::default();
        if let Some(run) = self.run() {
            run.show_again();
            // It begins with another tab.
            _ = run.plot(None);
        }
    }

    /// The window is gone, or is being loaded again.
    pub fn close(&mut self) {
        self.open = false;
    }

    /// The window drew the frame of this number.
    pub fn drawn(&mut self, number: u64) {
        self.flow.drawn(number);
    }

    /// Makes up to so many steps of a run that was started again and is still
    /// behind, and says whether it still is.
    pub fn catch_up(&mut self, steps: u32) -> bool {
        self.run().is_some_and(|run| run.catch_up(steps))
    }

    /// Has the [plots](Show::plot) of this robot from now on, or none.
    pub fn plot(&mut self, robot: Option<RobotId>) -> Result<(), String> {
        let run = self.shown()?;
        run.plot(robot).map_err(|why| why.to_string())
    }

    /// The run, if there is one.
    pub fn run(&mut self) -> Option<&mut S> {
        self.run.as_mut()?.as_mut().ok()
    }

    /// Lets this much real time pass, and gives what should go to the window,
    /// if there is something new and the window can take it. No time passes
    /// before the window knows what it looks at.
    pub fn pass(&mut self, gone: Duration) -> Option<Message> {
        if !self.open {
            return None;
        }
        let is_first = !self.is_set;
        self.is_set = true;
        let run = match &mut self.run {
            Some(Ok(run)) => run,
            Some(Err(why)) => return is_first.then(|| Looks::Refused(why).message()),
            None => return is_first.then(|| Looks::Nothing.message()),
        };
        if self.waits {
            run.wait(gone);
        } else if !is_first {
            run.pass(gone);
        }
        let is_new = run.has_new_stage();
        if is_first {
            return Some(Looks::Stage(run.stage()).message());
        } else if is_new {
            return Some(Looks::Again(run.stage()).message());
        }
        if run.changed() && self.flow.may_send() {
            let number = self.flow.send();
            Some(Message::Frame(run.frame(number).pack()))
        } else {
            None
        }
    }
}

impl Feed {
    /// Does the same, unless it is just what is there before its first step, or
    /// after a run to its end. A file that nobody changed then stays as it is.
    pub fn look_at(&mut self, run: Result<Live, String>) {
        let is_there = match (&self.run, &run) {
            (Some(Ok(there)), Ok(run)) => run.is_of_the_same_file(there),
            (Some(Err(there)), Err(why)) => there == why,
            _ => false,
        };
        if !is_there {
            self.show(run);
        }
    }

    /// Passes an order on to the run. What is wrong comes back as text.
    pub fn tell(&mut self, command: &Command) -> Result<(), String> {
        let run = self.shown()?;
        run.tell(command).map_err(|why| why.to_string())
    }

    /// Lets a person drive this robot from now on, or the script.
    pub fn hand_over(&mut self, robot: RobotId, to: Driver) -> Result<(), String> {
        let run = self.shown()?;
        run.hand_over(robot, to).map_err(|why| why.to_string())
    }

    /// Sets something of the run or of what is in it.
    pub fn change(&mut self, change: &Change) -> Result<(), String> {
        let run = self.shown()?;
        run.change(change).map_err(|why| why.to_string())
    }

    /// Plays the scenario from its start again.
    pub fn start_again(&mut self) -> Result<(), String> {
        let run = self.shown()?;
        run.start_again().map_err(|why| why.to_string())
    }

    /// Goes on to the end of the run as fast as the computer can. Whoever
    /// lets it [catch up](Self::catch_up) decides how long at a time.
    pub fn play_to_end(&mut self) -> Result<(), String> {
        self.shown()?.play_to_end();
        Ok(())
    }

    /// What is on screen as [a file](Live::as_file), and a name for it that is
    /// not the one it was opened by.
    pub fn as_file(&mut self) -> Result<(String, String), String> {
        let run = self.shown()?;
        let text = run.as_file().map_err(|why| why.to_string())?;
        Ok((format!("{}-2.toml", run.stage().name), text))
    }

    /// The run so far, to be played back.
    pub fn written(&mut self) -> Result<Written, String> {
        self.shown().map(|run| run.written())
    }

    /// Runs the run so far again without the window, and compares the two.
    pub fn compare(&mut self) -> Result<(), String> {
        let run = self.shown()?;
        run.compare();
        Ok(())
    }

    /// Keeps the recording of this run in this folder.
    pub fn keep(&mut self, folder: &Path) -> Result<(), String> {
        let run = self.shown()?;
        let kept = run.keep(folder).map(drop);
        kept.map_err(|why| format!("the recording can't be kept: {why}"))
    }

    /// The recording of this run, if it is kept in a file and still goes on.
    pub fn is_writing(&mut self) -> Option<PathBuf> {
        let run = self.run().filter(|run| !run.has_ended())?;
        run.tape().kept_in()
    }
}

impl Feed<Past> {
    /// Does what the clock is told.
    pub fn pace(&mut self, command: ClockCommand) -> Result<(), String> {
        let run = self.shown()?;
        run.pace(command).map_err(|why| why.to_string())
    }

    /// Goes to another moment.
    pub fn jump(&mut self, jump: Jump) -> Result<(), String> {
        self.shown()?.jump(jump);
        Ok(())
    }

    /// Runs the run once more without the window, and compares the two. With a
    /// file, it compares the run with the one in there.
    pub fn compare(&mut self, with: Option<&Path>) -> Result<(), String> {
        let run = self.shown()?;
        match with {
            Some(path) => run.compare_with(path),
            None => run.compare(),
        }
        Ok(())
    }
}

impl Show for Live {
    const NONE: &str = "no scenario is open";

    fn stage(&self) -> &Stage {
        self.stage()
    }

    fn has_new_stage(&mut self) -> bool {
        self.has_new_stage()
    }

    fn frame(&mut self, number: u64) -> Frame<'_> {
        self.frame(number)
    }

    fn changed(&self) -> bool {
        self.changed()
    }

    fn show_again(&mut self) {
        self.show_again();
    }

    fn plot(&mut self, robot: Option<RobotId>) -> sim::Result<()> {
        self.plot(robot)
    }

    fn pass(&mut self, gone: Duration) {
        self.pass(gone);
    }

    fn wait(&mut self, gone: Duration) {
        self.wait(gone);
    }

    fn catch_up(&mut self, steps: u32) -> bool {
        self.catch_up(steps)
    }

    /// Its recording has all that was seen.
    fn leave(&mut self) {
        if self.tape().kept_in().is_some() {
            self.end();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ahead::{Ahead, Ways};
    use thunderjaw_core::ClockCommand;
    use thunderjaw_sim::Scenario;

    const STEP: Duration = Duration::from_millis(2);

    /// Ten seconds on an empty floor.
    fn live() -> Live {
        let mut live = Live::new("empty", Scenario::default()).unwrap();
        // It would come whenever it is found.
        live.wait_for_route();
        live
    }

    fn feed() -> Feed {
        feed_of(Ok(live()))
    }

    fn feed_of(run: Result<Live, String>) -> Feed {
        let mut feed = Feed::default();
        feed.show(run);
        feed
    }

    /// Opens the window and takes the stage, which comes first.
    fn open<S: Show>(feed: &mut Feed<S>) {
        feed.open();
        let Some(Message::Stage(text)) = feed.pass(STEP) else {
            panic!("the window does not know what it looks at");
        };
        assert!(text.starts_with(r#"{"stage":{"name":"empty""#), "{text}");
    }

    /// The number and the step of a packed frame.
    fn read(message: Option<Message>) -> (u64, u64) {
        let Some(Message::Frame(frame)) = message else {
            panic!("this is no frame: {message:?}");
        };
        let length = u32::from_le_bytes(frame[4..8].try_into().unwrap());
        let text = &frame[8..8 + length as usize];
        let values: serde_json::Value = serde_json::from_slice(text).unwrap();
        let number = |name: &str| values[name].as_u64().unwrap();
        (number("number"), number("step"))
    }

    #[test]
    fn two_frames_go_and_the_third_waits_until_one_is_drawn() {
        let mut feed = feed();
        open(&mut feed);
        assert_eq!(read(feed.pass(STEP)), (1, 1));
        assert_eq!(read(feed.pass(STEP)), (2, 2));
        for _ in 0..10 {
            assert_eq!(feed.pass(STEP), None);
        }
        feed.drawn(1);
        // Time went on all the while, and the frame shows where it is now.
        assert_eq!(read(feed.pass(STEP)), (3, 13));
        assert_eq!(feed.pass(STEP), None);
    }

    #[test]
    fn a_run_that_waits_says_when_it_takes_long_to_its_end() {
        let mut feed = feed();
        open(&mut feed);
        feed.wait(true);
        assert_eq!(read(feed.pass(STEP)), (1, 0));
        feed.play_to_end().unwrap();
        assert!(feed.catch_up(50));
        assert_eq!(feed.pass(Duration::from_millis(200)), None);
        // The frame has it that the run goes on, or nobody could tell.
        let frame = feed.pass(Duration::from_millis(200));
        assert_eq!(read(frame), (2, 50));
        assert!(feed.catch_up(50));
        while feed.catch_up(50) {}
        feed.drawn(2);
        assert_eq!(read(feed.pass(STEP)), (3, 5_000));
    }

    #[test]
    fn a_route_that_is_found_late_comes_once_and_stops_nothing() {
        let (found, ways) = std::sync::mpsc::channel();
        let mut live = live();
        live.ahead = Ahead::of(ways);
        let mut feed = feed_of(Ok(live));
        open(&mut feed);
        assert_eq!(read(feed.pass(STEP)), (1, 1));
        let (trails, marks) = (Vec::new(), Vec::new());
        found.send(Ways { trails, marks }).unwrap();
        feed.drawn(1);
        let mut came = Vec::new();
        while came.is_empty() {
            match feed.pass(Duration::ZERO) {
                Some(Message::Stage(text)) => came.push(text),
                _ => std::thread::yield_now(),
            }
        }
        assert!(
            came[0].starts_with(r#"{"again":{"name":"empty""#),
            "{came:?}"
        );
        assert_eq!(read(feed.pass(STEP)), (2, 2));
    }

    #[test]
    fn who_drives_is_told_before_the_next_frame() {
        let scenario = Scenario::from_toml(
            r#"
            format = 1

            [[robots]]
            name = "rover"
            model = { diff_drive = {} }

            [[script]]
            time = 1.0
            robot = "rover"
            order = "stop"
            "#,
        );
        let mut live = Live::new("rover", scenario.unwrap()).unwrap();
        live.wait_for_route();
        let mut feed = feed_of(Ok(live));
        feed.open();
        feed.pass(STEP);
        assert_eq!(read(feed.pass(STEP * 50)), (1, 50));
        feed.hand_over(RobotId(0), Driver::Person).unwrap();
        // The run begins anew, for the script is another one.
        assert!(feed.catch_up(20));
        let Some(Message::Stage(text)) = feed.pass(STEP) else {
            panic!("the window is not told who drives");
        };
        assert!(text.starts_with(r#"{"again":{"name":"rover""#), "{text}");
        assert!(text.contains(r#""driver":"person""#), "{text}");
        assert_eq!(feed.pass(STEP), None, "it has not caught up yet");
        assert!(!feed.catch_up(30));
        assert_eq!(read(feed.pass(STEP)), (2, 51));
    }

    #[test]
    fn nothing_goes_while_nothing_changes() {
        let mut feed = feed();
        open(&mut feed);
        feed.tell(&Command::Clock(ClockCommand::Pause)).unwrap();
        assert!(feed.pass(STEP).is_some(), "the window shows the pause");
        assert_eq!(feed.pass(STEP), None);
    }

    #[test]
    fn time_stands_still_without_a_window() {
        let mut feed = feed();
        assert_eq!(feed.pass(STEP), None);
        open(&mut feed);
        assert_eq!(read(feed.pass(Duration::ZERO)), (1, 0));
        feed.close();
        assert_eq!(feed.pass(STEP), None);
        open(&mut feed);
        assert_eq!(read(feed.pass(Duration::ZERO)), (1, 0));
    }

    #[test]
    fn a_window_that_was_loaded_again_gets_the_run_where_it_is() {
        let mut feed = feed();
        open(&mut feed);
        feed.pass(STEP);
        feed.tell(&Command::Clock(ClockCommand::Pause)).unwrap();
        feed.pass(STEP);
        assert_eq!(feed.pass(STEP), None, "two are on their way");
        open(&mut feed);
        assert_eq!(read(feed.pass(STEP)), (1, 1));
    }

    #[test]
    fn a_run_that_waits_stays_where_it_is_and_goes_on_from_there() {
        let mut feed = feed();
        open(&mut feed);
        assert_eq!(read(feed.pass(STEP)), (1, 1));
        feed.wait(true);
        for _ in 0..10 {
            assert_eq!(feed.pass(STEP), None);
        }
        feed.wait(false);
        assert_eq!(read(feed.pass(STEP)), (2, 2));
    }

    #[test]
    fn what_is_opened_takes_the_place_of_what_was_there() {
        let mut feed = feed();
        open(&mut feed);
        feed.pass(STEP);
        feed.pass(STEP);
        assert_eq!(feed.pass(STEP), None, "two are on their way");
        feed.show(Ok(live()));
        let Some(Message::Stage(text)) = feed.pass(STEP) else {
            panic!("the window does not know what it looks at");
        };
        assert!(text.starts_with(r#"{"stage":"#), "{text}");
        // None of those before hold it up, and it begins at its start.
        assert_eq!(read(feed.pass(Duration::ZERO)), (3, 0));
        feed.drawn(2);
        assert_eq!(read(feed.pass(STEP)), (4, 1));
        assert_eq!(feed.pass(STEP), None);
    }

    #[test]
    fn what_is_looked_at_again_stays_unless_its_file_was_changed() {
        let mut feed = feed();
        open(&mut feed);
        feed.pass(STEP * 5);
        feed.look_at(Ok(live()));
        assert_eq!(read(feed.pass(STEP)), (2, 6));
        let seed = 9;
        let other = Scenario {
            seed,
            ..Scenario::default()
        };
        feed.look_at(Live::new("empty", other).map_err(|why| why.to_string()));
        assert!(matches!(feed.pass(STEP), Some(Message::Stage(_))));
        for (why, is_new) in [
            ("line 3: no", true),
            ("line 3: no", false),
            ("line 4: no", true),
        ] {
            feed.look_at(Err(why.to_owned()));
            assert_eq!(feed.pass(STEP).is_some(), is_new, "{why}");
        }
    }

    #[test]
    fn a_window_where_nothing_is_open_says_so() {
        let mut feed = Feed::default();
        feed.open();
        let text = r#""nothing""#.to_owned();
        assert_eq!(feed.pass(STEP), Some(Message::Stage(text)));
        assert_eq!(feed.pass(STEP), None);
        let refused = Err("no scenario is open".to_owned());
        assert_eq!(feed.start_again(), refused);
        assert!(!feed.catch_up(1));
        feed.show(Ok(live()));
        assert!(matches!(feed.pass(STEP), Some(Message::Stage(_))));
        assert_eq!(read(feed.pass(STEP)), (1, 1));
    }

    #[test]
    fn a_scenario_that_was_refused_says_why_in_the_window() {
        let mut feed = feed_of(Err("line 3: no".to_owned()));
        feed.open();
        let text = r#"{"refused":"line 3: no"}"#.to_owned();
        assert_eq!(feed.pass(STEP), Some(Message::Stage(text)));
        assert_eq!(feed.pass(STEP), None);
        let order = Command::Clock(ClockCommand::Pause);
        let refused = Err("line 3: no".to_owned());
        assert_eq!(feed.tell(&order), refused);
        assert_eq!(feed.hand_over(RobotId(0), Driver::Person), refused);
        assert!(!feed.catch_up(1));
        assert_eq!(feed.start_again(), refused);
        assert_eq!(feed.keep(Path::new("nowhere")), refused);
    }
    #[test]
    fn a_run_from_the_past_goes_to_the_window_as_a_live_one_does() {
        let mut feed = Feed::<Past>::default();
        let refused = Err("no recording is open".to_owned());
        assert_eq!(feed.jump(Jump::By(1)), refused);
        let mut live = live();
        live.play_to_end();
        while live.catch_up(1_000) {}
        feed.show(Past::new(live.written()).map_err(|why| why.to_string()));
        open(&mut feed);
        // It stands at its end until it is told otherwise.
        assert_eq!(read(feed.pass(STEP)), (1, 5_000));
        assert_eq!(feed.pass(STEP), None);
        feed.jump(Jump::To(100)).unwrap();
        assert_eq!(read(feed.pass(STEP)), (2, 100));
        feed.drawn(2);
        feed.pace(ClockCommand::Resume).unwrap();
        assert_eq!(read(feed.pass(STEP)), (3, 101));
        feed.wait(true);
        feed.drawn(3);
        assert_eq!(feed.pass(STEP * 50), None);
        feed.wait(false);
        assert_eq!(read(feed.pass(STEP)), (4, 102));
        assert!(feed.plot(Some(RobotId(0))).is_err());
        assert!(feed.compare(None).is_ok());
    }
}
