use core::fmt;
use thunderjaw_core::RobotId;

pub type Result<T, E = Error> = core::result::Result<T, E>;

#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    Core(thunderjaw_core::Error),
    NoSuchRobot(RobotId),
    /// An order holds NaN or infinity.
    NotFinite,
    /// The robot has no way to obey, such as joint targets sent to a wheeled robot.
    CannotObey { robot: &'static str, action: &'static str },
    /// Waypoints, goals and exploring need a planner. Hand these to a `Navigator`.
    NeedsNavigator,
    /// A robot on legs walks at a speed only when its control loop makes it. See `Lockstep`.
    NeedsLoop,
    /// A log of a robot with another number of joints.
    OtherRobot { joints: usize, log: usize },
    /// The sensor has nothing to read on this robot, such as joint encoders on wheels.
    NothingToSense(&'static str),
    /// A sensor cannot read this often on this step. The nearest rates that fit are given.
    RateDoesNotFit { hz: f64, fits: [f64; 2] },
    NoSuchName(String),
    /// The sensor is there, and its readings are of another type.
    GivesSomethingElse(String),
    /// Robots and sensors are fixed once a log has begun.
    Recording,
    /// A scenario that cannot be read, in the words of the TOML reader, with the line.
    Scenario(String),
    /// Written by a later Thunderjaw than this one.
    TooNew { found: u32, known: u32 },
    NotALog,
    /// A block of the log does not match its checksum.
    Damaged { block: usize },
    /// The log was written by a run in the other number type.
    OtherNumber { found: String },
    /// The log says what happened and not what it started from, so it cannot be run again.
    NoScenario,
    File(std::io::Error),
    /// A robot of links could not make its step, and is where it was.
    #[cfg(feature = "dynamics")]
    Dynamics(thunderjaw_dynamics::Error),
    /// This seed's world has no way through. Pick another seed.
    NoWayThrough { seed: u64 },
    /// Raised by code from outside the crate, such as a robot written in Python.
    Outside(Box<dyn core::error::Error + Send + Sync>),
}

impl From<thunderjaw_core::Error> for Error {
    fn from(error: thunderjaw_core::Error) -> Self { Self::Core(error) }
}

#[cfg(feature = "dynamics")]
impl From<thunderjaw_dynamics::Error> for Error {
    fn from(error: thunderjaw_dynamics::Error) -> Self { Self::Dynamics(error) }
}

impl From<std::io::Error> for Error {
    fn from(error: std::io::Error) -> Self { Self::File(error) }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoWayThrough { seed } => write!(f, "the world from seed {seed} has no way through"),
            Self::NotFinite => write!(f, "an order holds NaN or infinity"),
            Self::CannotObey { robot, action } => write!(f, "a {robot} cannot obey a {action} command"),
            Self::RateDoesNotFit { hz, fits: [below, above] } => {
                write!(f, "{hz} Hz does not fit the step: {below:.1} Hz and {above:.1} Hz do")
            }
            Self::NoSuchName(name) => write!(f, "nothing here is called \"{name}\""),
            Self::Scenario(message) => write!(f, "{message}"),
            Self::File(error) => write!(f, "{error}"),
            #[cfg(feature = "dynamics")]
            Self::Dynamics(error) => write!(f, "{error}"),
            Self::NeedsNavigator => write!(f, "waypoints, goals and exploring need a navigator, and nothing here has one"),
            Self::NeedsLoop => write!(f, "a robot on legs needs its control loop to walk at a speed: run it in a Lockstep"),
            Self::NothingToSense(what) => write!(f, "there are no {what} here to read"),
            Self::OtherRobot { joints, log } => write!(f, "this robot has {joints} joints, and the one in the log has {log}"),
            Self::Outside(error) => write!(f, "{error}"),
            // ...one plain sentence per variant
            other => write!(f, "{other:?}"),
        }
    }
}

impl core::error::Error for Error {}
