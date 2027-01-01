use std::{
    cell::Cell,
    io::{self, Read},
    path::Path,
    rc::Rc,
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

use ozton_log::{self as wire, Packet};

use super::{Session, SessionBuilder};

const INITIAL_SNAPSHOT_ROWS: usize = 512;
const INITIAL_SNAPSHOT_INTERVAL: Duration = Duration::from_millis(40);
const SNAPSHOT_INTERVAL: Duration = Duration::from_millis(250);

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, serde::Deserialize, serde::Serialize)]
pub struct RecordingIntegrity {
    pub rejected_frame_candidates: usize,
    pub discarded_bytes: u64,
    pub trailing_bytes: usize,
}

impl RecordingIntegrity {
    pub fn is_damaged(self) -> bool {
        self.rejected_frame_candidates != 0 || self.discarded_bytes != 0 || self.trailing_bytes != 0
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct StreamProgress {
    pub bytes_read: u64,
    pub total_bytes: u64,
    pub complete: bool,
}

pub fn read(path: &Path) -> io::Result<Vec<Session>> {
    parse(io::BufReader::new(std::fs::File::open(path)?))
}

/// Scan only route events so the library can label large recordings without indexing telemetry.
pub fn recorded_routes(path: &Path) -> io::Result<String> {
    let mut original = wire::mixed::OriginalFrame::default();
    let mut names = Vec::new();
    scan(io::BufReader::new(std::fs::File::open(path)?), |packet| {
        let packet = if packet.kind() == wire::mixed::ORIGINAL {
            let Some(restored) = original.push(&packet)? else {
                return Ok(());
            };
            restored
        } else {
            packet
        };
        if matches!(packet.kind(), "EVENT" | "ROUTE_START") {
            crate::route::collect_name(&super::Row::from_packet(&packet, 0), &mut names);
        }
        Ok(())
    })?;
    Ok(names.join(", "))
}

pub fn read_streaming(
    path: &Path,
    cancel: &AtomicBool,
    on_snapshot: impl FnMut(Vec<Session>, StreamProgress),
) -> io::Result<()> {
    if cancel.load(Ordering::Relaxed) {
        return Ok(());
    }
    let file = std::fs::File::open(path)?;
    let total_bytes = file.metadata()?.len();
    let bytes_read = Rc::new(Cell::new(0_u64));
    let reader = io::BufReader::new(CountingReader {
        inner: file,
        bytes: Rc::clone(&bytes_read),
    });
    parse_streaming(reader, total_bytes, &bytes_read, cancel, on_snapshot)
}

pub fn parse(reader: impl Read) -> io::Result<Vec<Session>> {
    let mut reader = super::RecordingReader::new(reader)?;
    let mut builder = SessionBuilder::default();
    while read_batch(&mut reader, &mut builder)? {}
    builder.finish_file(reader.discarded, reader.trailing)
}

fn read_batch(reader: &mut impl Read, builder: &mut SessionBuilder) -> io::Result<bool> {
    let mut bytes = [0; 8192];
    loop {
        match reader.read(&mut bytes) {
            Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
            Ok(0) => return Ok(false),
            result => {
                builder.push_bytes(&bytes[..result?])?;
                return Ok(true);
            }
        }
    }
}

struct CountingReader<R> {
    inner: R,
    bytes: Rc<Cell<u64>>,
}

impl<R: Read> Read for CountingReader<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let count = self.inner.read(buf)?;
        self.bytes
            .set(self.bytes.get().saturating_add(count as u64));
        Ok(count)
    }
}

fn parse_streaming(
    reader: impl Read,
    total_bytes: u64,
    bytes_read: &Cell<u64>,
    cancel: &AtomicBool,
    mut on_snapshot: impl FnMut(Vec<Session>, StreamProgress),
) -> io::Result<()> {
    let mut reader = super::RecordingReader::new(reader)?;
    let mut builder = SessionBuilder::default();
    let mut emitted_initial = false;
    let mut last_emit = Instant::now();
    let mut last_emit_rows = 0_usize;

    loop {
        if cancel.load(Ordering::Relaxed) {
            return Ok(());
        }
        if !read_batch(&mut reader, &mut builder)? {
            break;
        }
        if builder.row_count() == 0 {
            continue;
        }
        let read_so_far = bytes_read.get().min(total_bytes);
        let should_emit = if !emitted_initial {
            builder.row_count() >= INITIAL_SNAPSHOT_ROWS
                || last_emit.elapsed() >= INITIAL_SNAPSHOT_INTERVAL
        } else {
            // Publishing clones the loaded prefix. Grow each published prefix
            // geometrically so total snapshot work stays linear in the recording.
            last_emit.elapsed() >= SNAPSHOT_INTERVAL
                && builder.row_count() >= last_emit_rows.saturating_mul(2)
        };
        if should_emit {
            if cancel.load(Ordering::Relaxed) {
                return Ok(());
            }
            let sessions = builder.snapshot_with_discarded(reader.discarded);
            emitted_initial = true;
            last_emit = Instant::now();
            last_emit_rows = builder.row_count();
            on_snapshot(
                sessions,
                StreamProgress {
                    bytes_read: read_so_far,
                    total_bytes,
                    complete: false,
                },
            );
        }
    }
    if cancel.load(Ordering::Relaxed) {
        return Ok(());
    }
    let sessions = builder.finish_file(reader.discarded, reader.trailing)?;
    on_snapshot(
        sessions,
        StreamProgress {
            bytes_read: total_bytes,
            total_bytes,
            complete: true,
        },
    );
    Ok(())
}

pub(super) fn scan(
    reader: impl Read,
    mut record: impl FnMut(Packet) -> io::Result<()>,
) -> io::Result<RecordingIntegrity> {
    let mut reader = super::RecordingReader::new(reader)?;
    let mut decoder = wire::Decoder::default();
    let mut bytes = [0; 8192];
    loop {
        let count = match reader.read(&mut bytes) {
            Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
            result => result?,
        };
        if count == 0 {
            break;
        }
        decoder.push(&bytes[..count]);
        for packet in decoder.by_ref() {
            record(packet)?;
        }
    }
    decoder.end_input();
    for packet in decoder.by_ref() {
        record(packet)?;
    }
    Ok(RecordingIntegrity {
        rejected_frame_candidates: decoder.corrupt(),
        discarded_bytes: decoder.discarded_bytes() + reader.discarded,
        trailing_bytes: decoder.trailing_bytes() + reader.trailing,
    })
}
