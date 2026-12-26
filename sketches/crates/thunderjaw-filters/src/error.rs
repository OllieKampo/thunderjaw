use core::fmt;

pub type Result<T, E = Error> = core::result::Result<T, E>;

/// Whatever goes wrong, the belief is left as it was.
#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// The covariance is no longer one, so nothing can be worked out from it.
    NotPositiveDefinite,
    /// A reading or a model gave NaN or infinity.
    NotFinite,
    /// The step goes back in time.
    Backwards,
    /// A Kalman filter was given a model that bends. `Ekf` and `Ukf` take it.
    NotLinear,
    /// There are no particles, or not one of them can explain the reading.
    Lost,
    /// A model sized at run time gave the wrong number of numbers.
    WrongSize { what: &'static str, expected: usize, found: usize },
    /// Raised by code from outside the crate, such as a model written in Python.
    #[cfg(feature = "alloc")]
    Outside(alloc::boxed::Box<dyn core::error::Error + Send + Sync>),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotPositiveDefinite => write!(f, "the covariance is not positive definite"),
            Self::NotFinite => write!(f, "a reading or a model gave NaN or infinity"),
            Self::Backwards => write!(f, "cannot predict backwards in time"),
            Self::NotLinear => write!(f, "a Kalman filter needs a linear model: use Ekf or Ukf"),
            Self::Lost => write!(f, "no particle can explain the reading"),
            Self::WrongSize { what, expected, found } => write!(f, "{what} has {found} numbers and {expected} were expected"),
            #[cfg(feature = "alloc")]
            Self::Outside(error) => write!(f, "{error}"),
        }
    }
}

impl core::error::Error for Error {}
