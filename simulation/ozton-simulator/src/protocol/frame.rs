const HEADER_LEN: usize = 5;

pub fn encode_frame(kind: u8, payload: &[u8]) -> Vec<u8> {
    let mut frame = Vec::new();
    encode_frame_in(&mut frame, kind, payload);
    frame
}

/// Replace a reusable buffer with one frame in the simulator IPC format.
pub fn encode_frame_in(frame: &mut Vec<u8>, kind: u8, payload: &[u8]) {
    let len = u32::try_from(payload.len()).expect("simulator IPC frame exceeds the wire length");
    frame.clear();
    frame.reserve(HEADER_LEN + payload.len());
    frame.push(kind);
    frame.extend_from_slice(&len.to_le_bytes());
    frame.extend_from_slice(payload);
}

/// Parse frames across socket reads, retaining any incomplete frame between reads.
pub struct FrameDecoder {
    bytes: Vec<u8>,
    consumed: usize,
}

impl FrameDecoder {
    pub fn with_capacity(capacity: usize) -> Self {
        Self {
            bytes: Vec::with_capacity(capacity),
            consumed: 0,
        }
    }

    pub fn push(&mut self, bytes: &[u8]) {
        if self.consumed != 0 {
            let remaining = self.bytes.len() - self.consumed;
            if remaining != 0 {
                self.bytes.copy_within(self.consumed.., 0);
            }
            self.bytes.truncate(remaining);
            self.consumed = 0;
        }
        self.bytes.extend_from_slice(bytes);
    }

    /// Read only on the observation side. Launch commands can include much larger CAD.
    pub fn next_telemetry(&mut self) -> std::io::Result<Option<(u8, &[u8])>> {
        const MAX_GROUP: u32 = 48 * 1024 * 1024;
        if let Some(header) = self.bytes[self.consumed..].get(..HEADER_LEN)
            && u32::from_le_bytes(header[1..].try_into().unwrap()) > MAX_GROUP
        {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "oversized simulator telemetry frame",
            ));
        }
        Ok(self.next_frame())
    }

    pub fn next_frame(&mut self) -> Option<(u8, &[u8])> {
        let remaining = &self.bytes[self.consumed..];
        let header = remaining.get(..HEADER_LEN)?;
        let len = u32::from_le_bytes(header[1..].try_into().ok()?) as usize;
        let end = HEADER_LEN.checked_add(len)?;
        let payload = remaining.get(HEADER_LEN..end)?;
        self.consumed += end;
        Some((header[0], payload))
    }

    /// Validate a drained stream at EOF, after processing all complete frames.
    pub fn finish(self) -> std::io::Result<()> {
        if self.consumed == self.bytes.len() {
            return Ok(());
        }
        Err(std::io::Error::new(
            std::io::ErrorKind::UnexpectedEof,
            "Simulator disconnected during a telemetry frame",
        ))
    }
}

#[test]
fn oversized_telemetry_fails_before_reassembly() {
    let mut frames = FrameDecoder::with_capacity(5);
    frames.push(&[super::MSG_OBSERVATIONS, 255, 255, 255]);
    assert!(frames.next_telemetry().unwrap().is_none());
    frames.push(&[255]);
    assert!(frames.next_telemetry().is_err());
}
