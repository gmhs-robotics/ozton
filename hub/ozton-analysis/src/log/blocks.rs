//! OZLOG 6 is a file envelope. The bytes inside are unchanged v5 telemetry.
//! Each little-endian length precedes one independent checksummed Zstd frame.
use std::io::{self, Read};

use zstd::bulk::{Compressor, Decompressor};

pub(super) const HEADER: &[u8; 7] = b"OZLOG\x06\xfb";
pub(super) const BLOCK: usize = 256 * 1024;

pub(super) struct Encoder {
    codec: Compressor<'static>,
    output: Vec<u8>,
}

impl Encoder {
    pub fn new() -> io::Result<Self> {
        let mut codec = Compressor::new(3)?;
        codec.include_checksum(true)?;
        Ok(Self {
            codec,
            output: Vec::new(),
        })
    }

    pub fn encode(&mut self, frames: &[u8]) -> io::Result<&[u8]> {
        self.output.clear();
        for bytes in frames.chunks(BLOCK) {
            let start = self.output.len();
            let capacity = zstd::zstd_safe::compress_bound(bytes.len());
            self.output.resize(start + 4 + capacity, 0);
            let n = self
                .codec
                .compress_to_buffer(bytes, &mut self.output[start + 4..])?;
            self.output[start..start + 4].copy_from_slice(&(n as u32).to_le_bytes());
            self.output.truncate(start + 4 + n);
        }
        Ok(&self.output)
    }
}

/// Yields only the native frame stream, after consuming either file header.
/// Reports incomplete or corrupt blocks separately from native packet damage.
pub struct RecordingReader<R> {
    input: R,
    compact: Option<Blocks>,
    pub(super) discarded: u64,
    pub(super) trailing: usize,
}

struct Blocks {
    codec: Decompressor<'static>,
    compressed: Vec<u8>,
    decoded: io::Cursor<Vec<u8>>,
}

impl<R: Read> RecordingReader<R> {
    pub fn new(mut input: R) -> io::Result<Self> {
        let mut header = [0; HEADER.len()];
        input.read_exact(&mut header)?;
        let compact = match &header {
            ozton_log::FILE_HEADER => None,
            HEADER => Some(Blocks {
                codec: Decompressor::new()?,
                compressed: Vec::new(),
                decoded: io::Cursor::new(Vec::with_capacity(BLOCK)),
            }),
            _ => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "Expected an OZLOG 5 or 6 recording",
                ))
            }
        };
        Ok(Self {
            input,
            compact,
            discarded: 0,
            trailing: 0,
        })
    }
}

impl<R: Read> Read for RecordingReader<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let Some(blocks) = &mut self.compact else {
            return self.input.read(buf);
        };
        if buf.is_empty() || self.trailing != 0 {
            return Ok(0);
        }
        loop {
            let count = blocks.decoded.read(buf)?;
            if count != 0 {
                return Ok(count);
            }
            let mut prefix = [0; 4];
            let read = read_up_to(&mut self.input, &mut prefix)?;
            if read != 4 {
                self.trailing = read;
                return Ok(0);
            }
            let len = u32::from_le_bytes(prefix) as usize;
            if len == 0 || len > zstd::zstd_safe::compress_bound(BLOCK) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "Invalid OZLOG block length",
                ));
            }
            blocks.compressed.resize(len, 0);
            let read = read_up_to(&mut self.input, &mut blocks.compressed)?;
            if read < len {
                self.trailing = 4 + read;
                return Ok(0);
            }
            let bytes = blocks.decoded.get_mut();
            bytes.resize(BLOCK, 0);
            match blocks
                .codec
                .decompress_to_buffer(&blocks.compressed, bytes.as_mut_slice())
            {
                Ok(n) if n > 0 => bytes.truncate(n),
                _ => {
                    self.discarded += (4 + len) as u64;
                    bytes.clear();
                }
            }
            blocks.decoded.set_position(0);
        }
    }
}

fn read_up_to(reader: &mut impl Read, buf: &mut [u8]) -> io::Result<usize> {
    let mut used = 0;
    while used < buf.len() {
        match reader.read(&mut buf[used..]) {
            Ok(0) => break,
            Ok(n) => used += n,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    Ok(used)
}
