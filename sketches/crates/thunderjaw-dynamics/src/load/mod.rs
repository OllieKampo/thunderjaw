//! Robots from files. Both kinds are read strictly: what would change how the robot moves and is
//! not read is an error that lists all of it, and can be left out by name.
#[cfg(feature = "mjcf")]
mod mjcf;
#[cfg(feature = "urdf")]
mod urdf;

#[cfg(feature = "mjcf")]
pub use mjcf::{mjcf, mjcf_text};
#[cfg(feature = "urdf")]
pub use urdf::{urdf, urdf_text};

use crate::{ArticulatedBody, Error, Machine, Motor, Result, State, Unsupported};
use roxmltree::Node;
use std::path::Path;

/// A robot from a file, and the states that the file has for it.
#[derive(Clone, Debug)]
pub struct Loaded {
    pub body: ArticulatedBody,
    /// One for each joint. All of them give whatever is asked if the file has none.
    pub motors: Vec<Motor>,
    /// Where the file puts it, at rest and with every joint at zero.
    pub start: State,
    /// The ones that the file names, such as `home`.
    pub postures: Vec<(String, State)>,
}

impl Loaded {
    /// The robot with its motors, on hard ground.
    pub fn machine(self) -> Machine {
        let mut machine = Machine::new(self.body);
        machine.motors = self.motors;
        machine
    }
}

fn read(path: &Path) -> Result<String> {
    std::fs::read_to_string(path).map_err(|e| Error::Model(format!("{}: {e}", path.display())))
}

/// What a file asks for in vain.
struct Notes<'a> { leave_out: &'a [&'a str], found: Vec<Unsupported> }

impl Notes<'_> {
    fn note(&mut self, what: &str, at: String) {
        if self.leave_out.contains(&what) { return }
        match self.found.iter_mut().find(|known| known.what == what) {
            Some(known) => known.at.push(at),
            None => self.found.push(Unsupported { what: what.to_owned(), at: vec![at] }),
        }
    }

    fn done(self) -> Result<()> { if self.found.is_empty() { Ok(()) } else { Err(Error::Unsupported(self.found)) } }
}

fn line(node: Node, file: Option<&Path>) -> String {
    let line = node.document().text_pos_at(node.range().start).row;
    match file.and_then(Path::file_name) {
        Some(file) => format!("{}:{line}", file.to_string_lossy()),
        None => format!("line {line}"),
    }
}

fn is_zero(value: &str) -> bool { value.split_whitespace().all(|v| v.parse() == Ok(0.0)) }
