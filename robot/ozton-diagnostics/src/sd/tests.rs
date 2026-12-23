use std::{fs, time::SystemTime};

use ozton_log::{Decoder, Source};

use super::*;

#[test]
fn numbered_recording_stores_native_frames_across_partial_writes() -> io::Result<()> {
    let nonce = SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .map_err(io::Error::other)?
        .as_nanos();
    let directory = std::env::temp_dir().join(format!("ozton-sd-{}-{nonce}", std::process::id()));
    fs::create_dir(&directory)?;
    let result = (|| {
        let (name, mut file, index_error) = index::open_log(&directory)?;
        assert!(index_error.is_none());
        let mut frame = Vec::new();
        encode(
            &mut frame,
            "BATTERY",
            None,
            [("voltage_v", Value::Number(12.0))],
        )?;
        let mut pending = Pending {
            bytes: frame.iter().copied().collect(),
            dropped_rows: 0,
            gap: Vec::new(),
            file: None,
            probed: true,
            prepared: true,
        };
        while pending.queued_bytes() != 0 {
            pending.write_chunk(&mut file, 3)?;
        }
        file.sync_all()?;
        let mut source = Vec::new();
        Source::PhysicalHardware.encode(&mut source, 0)?;
        let recorded = fs::read(directory.join(name))?;
        assert_eq!(recorded, [FILE_HEADER.as_slice(), &source, &frame].concat());
        let mut decoder = Decoder::default();
        decoder.push(&recorded[FILE_HEADER.len()..]);
        let kinds: Vec<_> = decoder.map(|packet| packet.kind().to_owned()).collect();
        assert_eq!(kinds, ["STREAM_SOURCE", "BATTERY"]);
        Ok(())
    })();
    let cleanup = fs::remove_dir_all(directory);
    result.and(cleanup)
}
