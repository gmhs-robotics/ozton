//! The same native frame consumer serves live producers and (decompressed) files.
use std::io;

use ozton_log::{Decoder, Packet, MAX_FRAME_LEN};

use super::{incremental::IncrementalSession, RecordingIntegrity, Session};

#[derive(Default)]
pub struct SessionBuilder {
    decoder: Decoder,
    input: IncrementalSession,
}

impl SessionBuilder {
    /// Supply native frames without a file header. A frame may span any number of calls.
    pub fn push_bytes(&mut self, bytes: &[u8]) -> io::Result<()> {
        for chunk in bytes.chunks(MAX_FRAME_LEN) {
            self.decoder.push(chunk);
            self.drain()?;
        }
        Ok(())
    }

    /// Supply a packet that a transport has already validated.
    pub fn push_packet(&mut self, packet: &Packet) -> io::Result<()> {
        self.input.push_packet(packet);
        Ok(())
    }

    fn drain(&mut self) -> io::Result<()> {
        while let Some(packet) = self.decoder.next() {
            self.push_packet(&packet)?;
        }
        Ok(())
    }

    pub fn row_count(&self) -> usize {
        self.input.row_count()
    }

    fn integrity(&self) -> RecordingIntegrity {
        RecordingIntegrity {
            rejected_frame_candidates: self.decoder.corrupt(),
            discarded_bytes: self.decoder.discarded_bytes(),
            trailing_bytes: 0,
        }
    }

    /// Publish a prefix. Buffered bytes are only classified as trailing damage at EOF.
    pub fn snapshot(&mut self) -> Vec<Session> {
        self.snapshot_with_discarded(0)
    }

    pub(super) fn snapshot_with_discarded(&mut self, discarded: u64) -> Vec<Session> {
        let mut integrity = self.integrity();
        integrity.discarded_bytes += discarded;
        vec![self.input.snapshot(integrity)]
    }

    pub fn finish(self) -> io::Result<Vec<Session>> {
        self.finish_file(0, 0)
    }

    pub(super) fn finish_file(
        mut self,
        discarded: u64,
        trailing: usize,
    ) -> io::Result<Vec<Session>> {
        self.decoder.end_input();
        self.drain()?;
        let mut integrity = self.integrity();
        integrity.discarded_bytes += discarded;
        integrity.trailing_bytes = self.decoder.trailing_bytes() + trailing;
        Ok(vec![self.input.finish(integrity)])
    }
}
