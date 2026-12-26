use crate::{Error, Result, SCHEMA};
use serde::{Serialize, de::DeserializeOwned};
use std::io::{self, Read, Write};
use std::net::{Shutdown, TcpStream};

/// The longest message, in bytes. A cloud of half a million points fits.
pub const LARGEST: usize = 16 << 20;
/// How each end begins, with the schema's number after it. This part never changes, so that two
/// ends of different releases can say so.
const MAGIC: [u8; 4] = *b"TJLK";

/// Bytes to and from one other program, in order and without loss. Anything that reads and writes
/// will do: TCP, a Unix socket, a serial line, or the two ends of a pipe.
pub struct Wire {
    pub read: Box<dyn Read + Send>,
    pub write: Box<dyn Write + Send>,
    /// Ends the reading and the writing, on whichever threads they are.
    pub close: Box<dyn Fn() + Send + Sync>,
}

impl Wire {
    pub fn tcp(stream: TcpStream) -> io::Result<Self> {
        stream.set_nodelay(true)?; // an order must not wait for the next one
        let (read, write) = (stream.try_clone()?, stream.try_clone()?);
        Ok(Self { read: Box::new(read), write: Box::new(write), close: Box::new(move || { let _ = stream.shutdown(Shutdown::Both); }) })
    }

    /// Two ends in one program, for a test or a notebook.
    pub fn pair() -> io::Result<[Self; 2]> {
        let ((here, there), (back, forth)) = (io::pipe()?, io::pipe()?);
        let end = |read, write| Self { read: Box::new(read), write: Box::new(write), close: Box::new(|| {}) };
        Ok([end(here, forth), end(back, there)])
    }
}

/// A message as a frame: its length in four bytes, the lowest first, and then the message as
/// `postcard` writes it.
pub(crate) fn frame(message: &impl Serialize) -> Vec<u8> {
    let mut frame = postcard::to_extend(message, vec![0; 4]).expect("these messages can all be written");
    let size = (frame.len() - 4) as u32;
    frame[..4].copy_from_slice(&size.to_le_bytes());
    frame
}

pub(crate) fn read<M: DeserializeOwned>(from: &mut dyn Read) -> Result<M> {
    postcard::from_bytes(&bytes(from)?).map_err(|_| Error::NotALink)
}

fn bytes(from: &mut dyn Read) -> Result<Vec<u8>> {
    let mut size = [0; 4];
    from.read_exact(&mut size)?;
    let size = u32::from_le_bytes(size) as usize;
    if size > LARGEST { return Err(Error::TooLong(size)) }
    // Memory grows with what really comes, and not with what was announced.
    let mut bytes = Vec::with_capacity(size.min(64 << 10));
    if from.take(size as u64).read_to_end(&mut bytes)? < size { return Err(io::Error::from(io::ErrorKind::UnexpectedEof).into()) }
    Ok(bytes)
}

/// Says who we are, and hears whether the other end is one of us.
pub(crate) fn greet(from: &mut dyn Read, to: &mut dyn Write) -> Result<()> {
    let [low, high] = SCHEMA.to_le_bytes();
    let [a, b, c, d] = MAGIC;
    to.write_all(&[a, b, c, d, low, high])?;
    to.flush()?;
    let mut greeting = [0; 6];
    from.read_exact(&mut greeting)?;
    if greeting[..4] != MAGIC { return Err(Error::NotALink) }
    let theirs = u16::from_le_bytes([greeting[4], greeting[5]]);
    if theirs == SCHEMA { Ok(()) } else { Err(Error::OtherSchema { ours: SCHEMA, theirs }) }
}
