use std::{
    io::{self, Read},
    path::Path,
};

use ozton_log::{self as wire, Packet};

use super::{Row, Session};

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, serde::Serialize)]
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

pub fn read(path: &Path) -> io::Result<Vec<Session>> {
    parse(io::BufReader::new(std::fs::File::open(path)?))
}

pub fn parse(reader: impl Read) -> io::Result<Vec<Session>> {
    let mut session = Session::default();
    let integrity = scan(reader, |packet| {
        let ordinal = session.rows.len() + 1;
        session.rows.push(Row::from_packet(&packet, ordinal));
        Ok(())
    })?;
    session.skipped = integrity
        .rejected_frame_candidates
        .saturating_add(usize::from(integrity.trailing_bytes != 0));
    session.recording_integrity = Some(integrity);
    session.finish();
    Ok(vec![session])
}

pub(super) fn scan(
    mut reader: impl Read,
    mut record: impl FnMut(Packet) -> io::Result<()>,
) -> io::Result<RecordingIntegrity> {
    let mut header = [0; wire::FILE_HEADER.len()];
    reader.read_exact(&mut header)?;
    if &header != wire::FILE_HEADER {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("Expected an Ozton schema {} recording", wire::SCHEMA),
        ));
    }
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
        discarded_bytes: decoder.discarded_bytes(),
        trailing_bytes: decoder.trailing_bytes(),
    })
}
