//! What goes to the window, and when.

use crate::Live;
use crate::flow::Flow;
use thunderjaw_core::{Command, Duration};
use thunderjaw_sim::Result;

/// A run and the window that watches it.
///
/// Real time goes in through [`pass`](Self::pass), which gives a frame back
/// when one should go. Whoever calls it carries the bytes to the window, and
/// hands on what the window says.
pub struct Feed {
    run: Live,
    flow: Flow,
    open: bool,
}

impl Feed {
    /// A run that no window watches yet.
    pub fn new(run: Live) -> Self {
        let flow = Flow::default();
        let open = false;
        Self { run, flow, open }
    }

    /// The window is ready for frames. One that was loaded again says so once
    /// more: the run goes on where it was, and what was on its way is gone.
    pub fn open(&mut self) {
        self.open = true;
        self.flow = Flow::default();
        self.run.show_again();
    }

    /// The window is gone, or is being loaded again.
    pub fn close(&mut self) {
        self.open = false;
    }

    /// The window drew the frame of this number.
    pub fn drawn(&mut self, number: u64) {
        self.flow.drawn(number);
    }

    /// Passes an order on to the run.
    pub fn tell(&mut self, command: &Command) -> Result<()> {
        self.run.tell(command)
    }

    /// The run.
    pub fn run(&mut self) -> &mut Live {
        &mut self.run
    }

    /// Lets this much real time pass, and gives the frame to send, packed, if
    /// there is something new and the window can take it. No time passes
    /// before there is a window to see it.
    pub fn pass(&mut self, gone: Duration) -> Option<Vec<u8>> {
        if !self.open {
            return None;
        }
        self.run.pass(gone);
        if self.run.changed() && self.flow.may_send() {
            let number = self.flow.send();
            Some(self.run.frame(number).pack())
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_core::ClockCommand;
    use thunderjaw_sim::Scenario;

    const STEP: Duration = Duration::from_millis(2);

    /// Ten seconds on an empty floor.
    fn feed() -> Feed {
        Feed::new(Live::new("empty", Scenario::default()).unwrap())
    }

    /// The number and the step of a packed frame.
    fn read(frame: &[u8]) -> (f64, f64) {
        let number = |at: usize| f64::from_le_bytes(frame[at..at + 8].try_into().unwrap());
        (number(16), number(24))
    }

    #[test]
    fn two_frames_go_and_the_third_waits_until_one_is_drawn() {
        let mut feed = feed();
        feed.open();
        assert_eq!(read(&feed.pass(STEP).unwrap()), (1.0, 1.0));
        assert_eq!(read(&feed.pass(STEP).unwrap()), (2.0, 2.0));
        for _ in 0..10 {
            assert_eq!(feed.pass(STEP), None);
        }
        feed.drawn(1);
        // Time went on all the while, and the frame shows where it is now.
        assert_eq!(read(&feed.pass(STEP).unwrap()), (3.0, 13.0));
        assert_eq!(feed.pass(STEP), None);
    }

    #[test]
    fn nothing_goes_while_nothing_changes() {
        let mut feed = feed();
        feed.open();
        feed.tell(&Command::Clock(ClockCommand::Pause)).unwrap();
        assert!(feed.pass(STEP).is_some(), "the window shows the pause");
        assert_eq!(feed.pass(STEP), None);
    }

    #[test]
    fn time_stands_still_without_a_window() {
        let mut feed = feed();
        assert_eq!(feed.pass(STEP), None);
        feed.open();
        assert_eq!(read(&feed.pass(Duration::ZERO).unwrap()), (1.0, 0.0));
        feed.close();
        assert_eq!(feed.pass(STEP), None);
        feed.open();
        assert_eq!(read(&feed.pass(Duration::ZERO).unwrap()), (1.0, 0.0));
    }

    #[test]
    fn a_window_that_was_loaded_again_gets_the_run_where_it_is() {
        let mut feed = feed();
        feed.open();
        feed.pass(STEP);
        feed.tell(&Command::Clock(ClockCommand::Pause)).unwrap();
        feed.pass(STEP);
        assert_eq!(feed.pass(STEP), None, "two are on their way");
        feed.open();
        assert_eq!(read(&feed.pass(STEP).unwrap()), (1.0, 1.0));
    }
}
