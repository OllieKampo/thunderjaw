use crate::message::sound;
use crate::{Ask, Error, Hello, Result, Tell, Wants, Welcome, Wire, wire};
use std::collections::VecDeque;
use std::io::Write;
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::mpsc::{Receiver, RecvTimeoutError, sync_channel};
use std::thread;
use thunderjaw_core::{Action, ClockCommand, Command, Duration, Post, RobotId, Time};

/// One program's connection to the one that has the robots.
pub struct Session {
    welcome: Welcome,
    holds: bool,
    time: Time,    // the newest that was told
    allowed: Time, // how far the clock may run
    write: Box<dyn Write + Send>,
    close: Box<dyn Fn() + Send + Sync>,
    told: Receiver<Result<Tell>>,
    kept: VecDeque<Tell>,
    ended: bool,
}

impl Session {
    pub fn connect(to: impl ToSocketAddrs, name: &str, wants: Wants) -> Result<Self> {
        let stream = TcpStream::connect(to)?;
        let same = stream.try_clone()?;
        // The welcome comes from the program that steps the robots, and that one may not do so yet.
        same.set_read_timeout(Some(std::time::Duration::from_secs(10)))?;
        let (wire, welcome) = Self::greet(Wire::tcp(stream)?, name, &wants)?;
        same.set_read_timeout(None)?;
        Ok(Self::begin(wire, welcome, wants.clock))
    }

    /// The same over any other wire.
    pub fn over(wire: Wire, name: &str, wants: Wants) -> Result<Self> {
        let (wire, welcome) = Self::greet(wire, name, &wants)?;
        Ok(Self::begin(wire, welcome, wants.clock))
    }

    fn greet(mut wire: Wire, name: &str, wants: &Wants) -> Result<(Wire, Welcome)> {
        wire::greet(&mut wire.read, &mut wire.write)?;
        wire.write.write_all(&wire::frame(&Ask::Hello(Hello { name: name.to_owned(), wants: wants.clone() })))?;
        wire.write.flush()?;
        match wire::read(&mut wire.read)? {
            Tell::Welcome(welcome) => Ok((wire, welcome)),
            Tell::Refused(why) => Err(Error::Refused(why)),
            _ => Err(Error::NotALink),
        }
    }

    fn begin(wire: Wire, welcome: Welcome, holds: bool) -> Self {
        let Wire { mut read, write, close } = wire;
        // When nobody asks for a while, this thread waits, the wire fills up, and the other end
        // leaves out old readings.
        let (tell, told) = sync_channel(1024);
        thread::spawn(move || loop {
            let next = wire::read(&mut read);
            let last = next.is_err();
            if tell.send(next).is_err() || last { return }
        });
        Self { time: welcome.time, allowed: welcome.time, welcome, holds, write, close, told, kept: VecDeque::new(), ended: false }
    }

    /// What there is: the robots and the sensors.
    pub fn welcome(&self) -> &Welcome { &self.welcome }
    pub fn time(&self) -> Time { self.time }

    pub fn robot(&self, name: &str) -> Result<RobotId> {
        let place = self.welcome.robots.iter().position(|known| known == name);
        place.map(|i| RobotId(i as u16)).ok_or_else(|| Error::NoSuchName(name.to_owned()))
    }

    /// An order for a robot. One that it cannot carry out comes back as `Tell::Refused`. A speed
    /// counts for half a second and has to be said again, unless this session holds the clock.
    pub fn send(&mut self, robot: RobotId, action: Action) -> Result<()> {
        if usize::from(robot.0) >= self.welcome.robots.len() { return Err(Error::NoSuchRobot(robot.0)) }
        self.ask(&Ask::Command(Command::Robot { robot, action }))
    }

    /// Pauses the simulation, lets it go on, or sets its speed, for everyone.
    pub fn clock(&mut self, command: ClockCommand) -> Result<()> { self.ask(&Ask::Command(Command::Clock(command))) }

    pub fn post(&mut self, post: Post) -> Result<()> { self.ask(&Ask::Post(post)) }

    /// Lets the simulation run for `time`, and says up to when that is. `Tell::Reached` comes when
    /// it is there. Only for a session that holds the clock.
    pub fn allow(&mut self, time: Duration) -> Result<Time> {
        if !self.holds { return Err(Error::NotHoldingTheClock) }
        // Counted from the last call and not from the step that the clock stopped on, so that calls
        // of 33.3 ms add up.
        let until = self.allowed + time;
        self.ask(&Ask::Allow(until))?;
        self.allowed = until;
        Ok(until)
    }

    /// Lets the simulation run for `time`, and waits for it, and gives all that was told
    /// meanwhile.
    pub fn advance(&mut self, time: Duration) -> Result<Vec<Tell>> {
        let until = self.allow(time)?;
        let mut told = Vec::from(std::mem::take(&mut self.kept));
        loop {
            match self.hear(None)?.expect("without a limit it waits") {
                Tell::Reached(at) if at >= until => return Ok(told),
                tell => told.push(tell),
            }
        }
    }

    /// The next thing that is told, or `None` if nothing is within `wait`.
    pub fn next(&mut self, wait: Duration) -> Result<Option<Tell>> {
        if let Some(tell) = self.kept.pop_front() { return Ok(Some(tell)) }
        self.hear(Some(wait))
    }

    /// Everything told so far, without waiting.
    pub fn news(&mut self) -> Result<Vec<Tell>> {
        let mut told = Vec::from(std::mem::take(&mut self.kept));
        while let Some(tell) = match self.hear(Some(Duration::ZERO)) { Err(_) if !told.is_empty() => None, other => other? } { told.push(tell) }
        Ok(told)
    }

    fn ask(&mut self, ask: &Ask) -> Result<()> {
        sound(ask)?;
        // What the other end said before it closed tells more than that the wire is cut.
        if self.write.write_all(&wire::frame(ask)).and_then(|()| self.write.flush()).is_err() {
            loop { let tell = self.hear(None)?; self.kept.extend(tell) }
        }
        Ok(())
    }

    fn hear(&mut self, wait: Option<Duration>) -> Result<Option<Tell>> {
        if self.ended { return Err(Error::Over) }
        let next = match wait {
            None => self.told.recv().map_err(|_| RecvTimeoutError::Disconnected),
            Some(wait) => self.told.recv_timeout(std::time::Duration::from_nanos(wait.as_nanos().max(0) as u64)),
        };
        let tell = match next {
            Ok(tell) => tell?,
            Err(RecvTimeoutError::Timeout) => return Ok(None),
            Err(RecvTimeoutError::Disconnected) => return Err(Error::Lost(std::io::ErrorKind::ConnectionAborted.into())),
        };
        match &tell {
            Tell::Over => { self.ended = true; return Err(Error::Over) }
            Tell::Reached(time) | Tell::Bump(time, ..) => self.time = self.time.max(*time),
            Tell::Telemetry(telemetry) => self.time = self.time.max(telemetry.time),
            Tell::Reading(_, reading) => self.time = self.time.max(reading.time),
            Tell::Truth(truth) => self.time = self.time.max(truth.time),
            _ => {}
        }
        Ok(Some(tell))
    }
}

impl Drop for Session {
    fn drop(&mut self) { (self.close)() }
}
