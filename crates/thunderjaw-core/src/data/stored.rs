//! The shared data as it is read from a file or a message, before anything
//! can use it.

use crate::{Error, Float, Matrix, Result, Transform3, Twist3};
#[cfg(feature = "alloc")]
use alloc::vec::Vec;
use serde::Deserialize;

/// Gives each type a twin that is read in its place. What was read becomes
/// the type only if `validate` finds nothing wrong with it. The compiler
/// refuses a twin whose fields are not those of the type.
macro_rules! checked_when_read {
    ($(
        $(#[$rule:meta])*
        $name:ident { $($(#[$field_rule:meta])* $field:ident: $kind:ty,)* }
    )*) => {$(
        #[derive(Deserialize)]
        #[serde(bound = "")]
        $(#[$rule])*
        pub struct $name<T: Float> { $($(#[$field_rule])* $field: $kind,)* }

        impl<T: Float> TryFrom<$name<T>> for super::$name<T> {
            type Error = Error;

            fn try_from(stored: $name<T>) -> Result<Self> {
                let read = Self { $($field: stored.$field,)* };
                read.validate()?;
                Ok(read)
            }
        }
    )*};
}

// Where something may be left out, a name that is not known is refused. A
// misspelt one would otherwise count as left out.
checked_when_read! {
    Odometry {
        pose: Transform3<T>,
        twist: Twist3<T>,
        twist_covariance: Matrix<T, 6, 6>,
    }

    #[serde(deny_unknown_fields)]
    VelocityCommand {
        #[serde(default)]
        forward: T,
        #[serde(default)]
        sideways: T,
        #[serde(default)]
        up: T,
        #[serde(default)]
        turn: T,
    }
}

#[cfg(feature = "alloc")]
checked_when_read! {
    #[serde(deny_unknown_fields)]
    Path {
        poses: Vec<Transform3<T>>,
        speeds: Option<Vec<T>>,
    }
}
