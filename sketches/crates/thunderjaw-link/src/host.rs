use crate::message::sound;
use crate::{Ask, Error, Hello, Result, Tell, Welcome, Wire, wire};
use std::collections::VecDeque;
use std::io::Write;
use std::net::{Ipv4Addr, SocketAddr, TcpListener, TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration as Wait, Instant};
use thunderjaw_core::{Post, RobotId, Telemetry};

/// What sessions may do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rules {
    /// Whether they may be told where everything really is. A real robot cannot say.
    pub truth: bool,
    /// Whether they may pause the clock, set its speed, and hold it.
    pub clock: bool,
    pub most: usize, // sessions at once
    /// Bytes that wait for a session that does not read. Beyond that the oldest readings, telemetry
    /// and truth are left out. Answers, posts and refusals never are.
    pub waiting: usize,
}

impl Default for Rules {
    fn default() -> Self { Self { truth: true, clock: true, most: 16, waiting: 16 << 20 } }
}

/// The end that has the robots. It takes sessions in and passes messages on, and knows nothing of
/// what the robots are: a simulation, through `Server`, or real ones.
pub struct Host {
    rules: Rules,
    welcome: Welcome,
    guests: Vec<Guest>,
    latest: Vec<Option<Arc<Frame>>>, // the last telemetry of each robot
    posts: Vec<Post>,                // one for each robot that has posted, with all its tiles
    heard: Receiver<(u32, Event)>,
    hear: SyncSender<(u32, Event)>,
    joined: u32, // sessions so far
    address: Option<SocketAddr>,
    closing: Arc<AtomicBool>,
}

pub(crate) struct Guest {
    pub number: u32,
    pub hello: Hello,
    out: Arc<Outbox>,
    writer: Option<JoinHandle<()>>,
    close: Close,
}

impl Guest {
    #[cfg(feature = "sim")]
    pub fn put(&self, frame: &Arc<Frame>) { self.out.put(frame.clone()) }
    /// Whether it has so much to read that something may soon be left out.
    #[cfg(feature = "sim")]
    pub fn is_behind(&self) -> bool { self.out.lock().bytes > self.out.most / 2 }
}

/// What a session did. The number says which session it was.
#[derive(Clone, Debug, PartialEq)]
pub enum Heard {
    Joined(u32, Hello),
    /// An order, or time that the clock may run. Posts are passed on, and are here too.
    Asked(u32, Ask),
    Left(u32),
}

enum Event { Joined(Hello, Out, Close), Asked(Ask), Left }
type Out = Box<dyn Write + Send>;
type Close = Arc<dyn Fn() + Send + Sync>;

impl Host {
    /// Takes sessions in at an address, on a thread of its own. A port of 0 takes any that is free.
    pub fn listen(at: impl ToSocketAddrs, rules: Rules, welcome: Welcome) -> Result<Self> {
        let listener = TcpListener::bind(at)?;
        let mut new = Self::new(rules, welcome);
        new.address = Some(listener.local_addr()?);
        let (hear, closing) = (new.hear.clone(), new.closing.clone());
        thread::spawn(move || {
            let numbers = 1..;
            for (stream, number) in listener.incoming().zip(numbers) {
                if closing.load(Ordering::Relaxed) { return }
                let (Ok(stream), hear) = (stream, hear.clone()) else { continue };
                thread::spawn(move || {
                    // Whoever connects and says nothing is not waited for.
                    let patience = |wait| stream.set_read_timeout(wait).and_then(|()| stream.set_write_timeout(wait));
                    if patience(Some(Wait::from_secs(5))).is_err() { return }
                    let Ok(wire) = stream.try_clone().and_then(Wire::tcp) else { return };
                    let Some((hello, wire)) = welcome_in(wire) else { return };
                    if patience(None).is_err() { return }
                    attend(number, hello, wire, &hear);
                });
            }
        });
        Ok(new)
    }

    /// One that listens nowhere, for wires that are handed to `add`.
    pub fn new(rules: Rules, welcome: Welcome) -> Self {
        // A session that floods us fills this, and then its own wire.
        let (hear, heard) = sync_channel(1024);
        Self { rules, latest: vec![None; welcome.robots.len()], welcome, guests: vec![], posts: vec![], heard, hear, joined: 0, address: None, closing: Arc::default() }
    }

    /// Takes in a session over any other wire.
    pub fn add(&mut self, wire: Wire) {
        self.joined += 1;
        let (number, hear) = (u32::MAX - self.joined, self.hear.clone());
        thread::spawn(move || if let Some((hello, wire)) = welcome_in(wire) { attend(number, hello, wire, &hear) });
    }

    pub fn address(&self) -> Option<SocketAddr> { self.address }
    pub fn welcome(&self) -> &Welcome { &self.welcome }
    /// The number and the name of every session.
    pub fn sessions(&self) -> impl Iterator<Item = (u32, &str)> { self.guests.iter().map(|guest| (guest.number, &*guest.hello.name)) }
    /// The last post of every robot, with all that it has seen.
    pub fn posts(&self) -> &[Post] { &self.posts }
    #[cfg(feature = "sim")]
    pub(crate) fn guests(&self) -> &[Guest] { &self.guests }
    #[cfg(feature = "sim")]
    pub(crate) fn welcome_mut(&mut self) -> &mut Welcome { &mut self.welcome }

    /// The next thing that a session did, or `None` if nobody does anything within `wait`.
    pub fn hear(&mut self, wait: Wait) -> Option<Heard> {
        let until = Instant::now() + wait;
        loop {
            // One that reads nothing, not even answers, cannot be told that it has to go.
            if let Some(guest) = self.guests.iter().find(|guest| guest.out.lock().ended) {
                let number = guest.number;
                (guest.close)();
                self.dismiss(number);
                return Some(Heard::Left(number));
            }
            let (number, event) = self.heard.recv_timeout(until.saturating_duration_since(Instant::now())).ok()?;
            match event {
                Event::Joined(hello, write, close) => {
                    let out = Arc::new(Outbox::new(self.rules.waiting));
                    let writer = Some(thread::spawn({ let (out, close) = (out.clone(), close.clone()); move || out.write_to(write, close) }));
                    self.guests.push(Guest { number, hello: hello.clone(), out, writer, close });
                    let why = if self.guests.len() > self.rules.most { "there is no room for another session" }
                        else if hello.wants.truth.is_some() && !self.rules.truth { "nobody is told the truth here" }
                        else if hello.wants.clock && !self.rules.clock { "nobody may hold the clock here" }
                        else {
                            self.tell(number, &Tell::Welcome(self.welcome.clone()));
                            // What it has missed.
                            let guest = self.guests.last().unwrap();
                            for telemetry in self.latest.iter().flatten() { guest.out.put(telemetry.clone()) }
                            for post in &self.posts { guest.out.put(Frame::of(&Tell::Post(post.clone()))) }
                            return Some(Heard::Joined(number, hello));
                        };
                    self.refuse(number, why);
                    self.dismiss(number);
                }
                Event::Left => if self.dismiss(number) { return Some(Heard::Left(number)) },
                // One that has been sent away may have said more before it heard of it.
                Event::Asked(_) if !self.guests.iter().any(|guest| guest.number == number) => {}
                Event::Asked(ask) => {
                    let known = |robot: RobotId| usize::from(robot.0) < self.welcome.robots.len();
                    let why = match &ask {
                        Ask::Hello(_) => Some("a session says hello only once".to_owned()),
                        Ask::Command(thunderjaw_core::Command::Robot { robot, .. }) | Ask::Post(Post { robot, .. }) if !known(*robot) => Some(Error::NoSuchRobot(robot.0).to_string()),
                        Ask::Command(thunderjaw_core::Command::Clock(_)) if !self.rules.clock => Some("nobody may change the clock here".to_owned()),
                        ask => sound(ask).err().map(|error| error.to_string()),
                    };
                    if let Some(why) = why { self.refuse(number, &why); continue }
                    if let Ask::Post(post) = &ask { self.pass_on(post, Some(number)) }
                    return Some(Heard::Asked(number, ask));
                }
            }
        }
    }

    /// To one session.
    pub fn tell(&self, session: u32, tell: &Tell) {
        if let Some(guest) = self.guests.iter().find(|guest| guest.number == session) { guest.out.put(Frame::of(tell)) }
    }
    pub fn refuse(&self, session: u32, why: &str) { self.tell(session, &Tell::Refused(why.to_owned())) }

    /// To every session. One that joins later gets the last of each robot.
    pub fn tell_all(&mut self, telemetry: Telemetry) {
        let robot = usize::from(telemetry.robot.0);
        let frame = Frame::of(&Tell::Telemetry(telemetry));
        for guest in &self.guests { guest.out.put(frame.clone()) }
        if let Some(latest) = self.latest.get_mut(robot) { *latest = Some(frame) }
    }

    /// What a robot that is driven here tells the others.
    pub fn post(&mut self, post: &Post) { self.pass_on(post, None) }

    fn pass_on(&mut self, post: &Post, from: Option<u32>) {
        let frame = Frame::of(&Tell::Post(post.clone()));
        for guest in self.guests.iter().filter(|guest| Some(guest.number) != from) { guest.out.put(frame.clone()) }
        match self.posts.iter_mut().find(|old| old.robot == post.robot) {
            Some(old) => old.merge(post.clone()),
            None => { let mut post = post.clone(); post.tiles.sort_by_key(|tile| tile.at); self.posts.push(post) }
        }
    }


    /// Sends a session away, once it has been told what is still waiting for it.
    pub fn dismiss(&mut self, session: u32) -> bool {
        let place = self.guests.iter().position(|guest| guest.number == session);
        if let Some(place) = place { self.guests.remove(place).out.end() }
        place.is_some()
    }
}

/// Tells everyone that it is over, and gives them two seconds to hear it.
impl Drop for Host {
    fn drop(&mut self) {
        self.closing.store(true, Ordering::Relaxed);
        if let Some(address) = self.address {
            // Wakes the thread that listens.
            let ip = if address.ip().is_unspecified() { Ipv4Addr::LOCALHOST.into() } else { address.ip() };
            let _ = TcpStream::connect_timeout(&(ip, address.port()).into(), Wait::from_millis(200));
        }
        let over = Frame::of(&Tell::Over);
        for guest in &self.guests { guest.out.put(over.clone()); guest.out.end() }
        let until = Instant::now() + Wait::from_secs(2);
        for writer in self.guests.iter_mut().filter_map(|guest| guest.writer.take()) {
            while !writer.is_finished() && Instant::now() < until { thread::sleep(Wait::from_millis(1)) }
        }
    }
}

fn welcome_in(mut wire: Wire) -> Option<(Hello, Wire)> {
    let hello = wire::greet(&mut wire.read, &mut wire.write).and_then(|()| wire::read(&mut wire.read));
    let Ok(Ask::Hello(hello)) = hello else { (wire.close)(); return None };
    Some((hello, wire))
}

/// Passes on whatever a session says, until it leaves.
fn attend(number: u32, hello: Hello, wire: Wire, hear: &SyncSender<(u32, Event)>) {
    let Wire { mut read, write, close } = wire;
    if hear.send((number, Event::Joined(hello, write, close.into()))).is_err() { return }
    while let Ok(ask) = wire::read(&mut read) { if hear.send((number, Event::Asked(ask))).is_err() { return } }
    let _ = hear.send((number, Event::Left));
}

/// A message as it is sent, the same bytes for every session.
pub(crate) struct Frame { bytes: Vec<u8>, may_drop: bool }

impl Frame {
    pub fn of(tell: &Tell) -> Arc<Self> {
        Arc::new(Self { bytes: wire::frame(tell), may_drop: matches!(tell, Tell::Reading(..) | Tell::Telemetry(_) | Tell::Truth(_)) })
    }
}

/// What waits to be sent to one session.
struct Outbox { waiting: Mutex<Waiting>, news: Condvar, most: usize }

#[derive(Default)]
struct Waiting { frames: VecDeque<Arc<Frame>>, bytes: usize, left_out: u32, ended: bool }

impl Outbox {
    fn new(most: usize) -> Self { Self { waiting: Mutex::default(), news: Condvar::new(), most } }
    fn lock(&self) -> MutexGuard<'_, Waiting> { self.waiting.lock().unwrap_or_else(PoisonError::into_inner) }

    fn put(&self, frame: Arc<Frame>) {
        let mut waiting = self.lock();
        if waiting.ended { return }
        waiting.bytes += frame.bytes.len();
        waiting.frames.push_back(frame);
        while waiting.bytes > self.most && let Some(place) = waiting.frames.iter().position(|frame| frame.may_drop) {
            waiting.bytes -= waiting.frames.remove(place).map_or(0, |frame| frame.bytes.len());
            waiting.left_out += 1;
        }
        // Not even the answers are read.
        if waiting.bytes > 2 * self.most { *waiting = Waiting { ended: true, ..Waiting::default() } }
        self.news.notify_one();
    }

    fn end(&self) { self.lock().ended = true; self.news.notify_one() }

    /// On a thread of its own, so that a slow session holds nobody up.
    fn write_to(&self, mut write: Out, close: Close) {
        loop {
            let mut waiting = self.lock();
            while waiting.frames.is_empty() && !waiting.ended { waiting = self.news.wait(waiting).unwrap_or_else(PoisonError::into_inner) }
            let left_out = std::mem::take(&mut waiting.left_out);
            let Some(frame) = waiting.frames.pop_front() else { break };
            waiting.bytes -= frame.bytes.len();
            drop(waiting);
            let first = if left_out > 0 { wire::frame(&Tell::LeftOut(left_out)) } else { vec![] };
            if [&first, &frame.bytes].into_iter().try_for_each(|bytes| write.write_all(bytes)).and_then(|()| write.flush()).is_err() { self.lock().ended = true; break }
        }
        drop(write);
        close();
    }
}
