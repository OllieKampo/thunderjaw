//! How many frames may be on their way to the window.

/// Keeps frames from piling up in front of a window that draws slowly, and
/// so sends as many as the window draws and no more.
///
/// Two may be on their way: one that is being drawn, and one that is ready
/// when it is done.
#[derive(Clone, Copy, Debug, Default)]
pub struct Flow {
    /// The number of the last frame that was sent. They count from 1.
    sent: u64,
    /// The number of the last frame that was drawn.
    drawn: u64,
}

impl Flow {
    /// The most frames that are on their way at once.
    pub const MOST: u64 = 2;

    /// Whether another frame may go now.
    pub fn may_send(&self) -> bool {
        self.sent - self.drawn < Self::MOST
    }

    /// Notes that one goes, and gives its number.
    pub fn send(&mut self) -> u64 {
        self.sent += 1;
        self.sent
    }

    /// Notes that the window drew this frame, and with it those before, which
    /// it may have passed over. A number that was never sent changes nothing:
    /// it is from a window that was since loaded again.
    pub fn drawn(&mut self, number: u64) {
        if number <= self.sent {
            self.drawn = self.drawn.max(number);
        }
    }

    /// Counts nothing as on its way any more: the window got something else to
    /// look at, and passes over what it had not drawn yet.
    pub fn forget(&mut self) {
        self.drawn = self.sent;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_go_and_the_next_waits_for_one_to_be_drawn() {
        let mut flow = Flow::default();
        assert_eq!((flow.send(), flow.send()), (1, 2));
        assert!(!flow.may_send());
        flow.drawn(1);
        assert!(flow.may_send());
        assert_eq!(flow.send(), 3);
        assert!(!flow.may_send());
    }

    #[test]
    fn drawing_the_newest_settles_those_before() {
        let mut flow = Flow::default();
        flow.send();
        flow.send();
        flow.drawn(2);
        flow.drawn(1);
        flow.send();
        assert!(flow.may_send());
    }

    #[test]
    fn what_is_forgotten_holds_up_nothing_and_settles_nothing_later() {
        let mut flow = Flow::default();
        flow.send();
        flow.send();
        flow.forget();
        assert_eq!((flow.send(), flow.send()), (3, 4));
        flow.drawn(2);
        assert!(!flow.may_send());
    }

    #[test]
    fn a_number_that_was_never_sent_changes_nothing() {
        let mut flow = Flow::default();
        flow.send();
        flow.send();
        flow.drawn(900);
        assert!(!flow.may_send());
    }
}
