use core::fmt;

pub type Result<T, E = Error> = core::result::Result<T, E>;

/// Whatever goes wrong in a step, the state is left as it was.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum Error {
    /// A torque, a push or a state is NaN or infinite, or the step was too long for this body.
    NotFinite,
    /// As many numbers as there are joints are wanted.
    WrongSize { what: &'static str, given: usize, wanted: usize },
    NoSuchName(String),
    NameTaken(String),
    /// No body can be made with this inertia.
    Impossible { link: String, why: &'static str },
    /// This joint moves no mass, so no torque says how fast it turns.
    MovesNothing(String),
    /// A target for this joint, whose motor has no gains to hold it with.
    NoGains(String),
    /// A file that cannot be read, or that does not describe one robot.
    Model(String),
    /// What the file asks for and Thunderjaw cannot do. All of it, and not only the first.
    Unsupported(Vec<Unsupported>),
}

/// Something in a model file that would change how the robot moves, and that is not read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Unsupported {
    /// The element, and the attribute if it is only that: `joint frictionloss`.
    pub what: String,
    /// Where it is asked for: `go2.xml:31`.
    pub at: Vec<String>,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotFinite => write!(f, "a torque, a push or the state is not finite, or the step is too long for this body"),
            Self::WrongSize { what, given, wanted } => write!(f, "{given} {what} given, and the body has {wanted}"),
            Self::NoSuchName(name) => write!(f, "nothing on this body is called \"{name}\""),
            Self::NameTaken(name) => write!(f, "two parts of this body are called \"{name}\""),
            Self::Impossible { link, why } => write!(f, "\"{link}\" cannot exist: {why}"),
            Self::MovesNothing(joint) => write!(f, "the joint \"{joint}\" moves no mass"),
            Self::NoGains(joint) => write!(f, "the motor of \"{joint}\" only takes torques: it has no gains"),
            Self::Model(message) => write!(f, "{message}"),
            Self::Unsupported(list) => {
                write!(f, "the model uses what Thunderjaw cannot do:")?;
                for (i, Unsupported { what, at }) in list.iter().enumerate() {
                    write!(f, "{} {what} ({}", if i > 0 { "," } else { "" }, at[0])?;
                    if at.len() > 1 { write!(f, " and {} more", at.len() - 1)? }
                    write!(f, ")")?;
                }
                write!(f, ". Name what may be left out to load it without")
            }
        }
    }
}

impl core::error::Error for Error {}
