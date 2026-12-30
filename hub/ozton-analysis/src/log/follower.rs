//! Consume only published native bytes. A slow viewer can skip checkpoints,
//! while both the inspector and recorder still see every committed packet.
use std::{
    fs::File,
    io::{self, Read},
};

use ozton_log::{Decoder, Packet, FILE_HEADER};

use super::RecordingReader;

pub struct Follower {
    reader: RecordingReader<File>,
    decoded: u64,
    decoder: Decoder,
}

impl Follower {
    pub fn open(input: File) -> io::Result<Self> {
        Ok(Self {
            reader: RecordingReader::new(input)?,
            decoded: FILE_HEADER.len() as u64,
            decoder: Decoder::default(),
        })
    }

    /// The offset includes the native header, before compression. None drains a closed file.
    pub fn through<E: From<io::Error>>(
        &mut self,
        end: Option<u64>,
        mut consume: impl FnMut(&Packet) -> Result<(), E>,
    ) -> Result<(), E> {
        let mut buf = [0; 16 * 1024];
        loop {
            let remaining = match end {
                Some(end) => end.checked_sub(self.decoded).ok_or_else(|| {
                    io::Error::new(
                        io::ErrorKind::InvalidData,
                        "OZLOG checkpoint moved backwards",
                    )
                })?,
                None => u64::MAX,
            };
            if remaining == 0 {
                break;
            }
            let len = remaining.min(buf.len() as u64) as usize;
            let n = self.reader.read(&mut buf[..len])?;
            if n == 0 {
                if end.is_some() {
                    return Err(io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "OZLOG checkpoint missing",
                    )
                    .into());
                }
                break;
            }
            self.decoded += n as u64;
            self.decoder.push(&buf[..n]);
            for packet in self.decoder.by_ref() {
                consume(&packet)?;
            }
        }
        if self.decoder.discarded_bytes() != 0
            || self.decoder.trailing()
            || self.reader.discarded != 0
            || self.reader.trailing != 0
        {
            return Err(
                io::Error::new(io::ErrorKind::InvalidData, "Invalid OZLOG checkpoint").into(),
            );
        }
        Ok(())
    }
}
