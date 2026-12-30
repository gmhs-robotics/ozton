//! Optional storage compression. Concatenated standard Zstandard frames
//! decompress to the complete native file, including its single OZLOG header.
use std::io::{self, Read};

use zstd::{
    bulk::{Compressor, Decompressor},
    zstd_safe::{compress_bound, find_frame_compressed_size},
};

pub(super) const BLOCK: usize = 256 * 1024;
const MAGIC: [u8; 4] = 0xfd2fb528u32.to_le_bytes();

pub(crate) fn has_recording_header(prefix: &[u8]) -> bool {
    prefix.starts_with(b"OZLOG") || prefix.starts_with(&MAGIC)
}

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
            self.output.resize(start + compress_bound(bytes.len()), 0);
            let n = self
                .codec
                .compress_to_buffer(bytes, &mut self.output[start..])?;
            self.output.truncate(start + n);
        }
        Ok(&self.output)
    }
}

/// Native packet stream after validating the file header. A damaged compressed
/// frame can be skipped when its boundary is still known.
pub struct RecordingReader<R> {
    input: R,
    compact: Option<Blocks>,
    pub(super) discarded: u64,
    pub(super) trailing: usize,
}

struct Blocks {
    codec: Decompressor<'static>,
    compressed: Vec<u8>,
    start: usize,
    decoded: io::Cursor<Vec<u8>>,
}

impl<R: Read> RecordingReader<R> {
    pub fn new(mut input: R) -> io::Result<Self> {
        let mut header = [0; ozton_log::FILE_HEADER.len()];
        input.read_exact(&mut header)?;
        let mut reader = Self {
            input,
            compact: None,
            discarded: 0,
            trailing: 0,
        };
        if header.starts_with(&MAGIC) {
            reader.compact = Some(Blocks {
                codec: Decompressor::new()?,
                compressed: header.to_vec(),
                start: 0,
                decoded: io::Cursor::new(Vec::with_capacity(BLOCK)),
            });
            reader.read_exact(&mut header)?;
        }
        if &header != ozton_log::FILE_HEADER || reader.discarded != 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "Expected an OZLOG 5 recording",
            ));
        }
        Ok(reader)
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
            let Some(len) = blocks.next_frame(&mut self.input)? else {
                self.trailing = blocks.compressed.len() - blocks.start;
                return Ok(0);
            };
            let frame = &blocks.compressed[blocks.start..blocks.start + len];
            blocks.start += len;
            let bytes = blocks.decoded.get_mut();
            bytes.resize(BLOCK, 0);
            match blocks
                .codec
                .decompress_to_buffer(frame, bytes.as_mut_slice())
            {
                Ok(n) => bytes.truncate(n),
                Err(_) => {
                    self.discarded += len as u64;
                    bytes.clear();
                }
            }
            blocks.decoded.set_position(0);
        }
    }
}

impl Blocks {
    fn next_frame(&mut self, input: &mut impl Read) -> io::Result<Option<usize>> {
        loop {
            let source = &self.compressed[self.start..];
            if let Ok(n) = find_frame_compressed_size(source) {
                return Ok(Some(n));
            }
            if source.len() >= compress_bound(BLOCK) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "Invalid compressed recording block",
                ));
            }
            self.compressed.drain(..self.start);
            self.start = 0;
            let mut buffer = [0; 32 * 1024];
            match input.read(&mut buffer) {
                Ok(0) => return Ok(None),
                Ok(n) => self.compressed.extend_from_slice(&buffer[..n]),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e),
            }
        }
    }
}
