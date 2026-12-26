use std::{
    fs::File,
    io::{self, Read},
    sync::{Arc, Mutex},
};

use ozton_log::{self as wire, Decoder};

use super::{window::Window, Checkpoint, Publication, View};

pub(super) fn follow(
    reader: File,
    publication: Publication,
    view: Arc<Mutex<Arc<View>>>,
) -> io::Result<()> {
    let mut history = Window::default();
    let mut reader = ozton_analysis::log::RecordingReader::new(reader)?;
    let mut published = Checkpoint::default();
    let mut offset = wire::FILE_HEADER.len() as u64;
    let mut decoder = Decoder::default();
    let mut buffer = [0; 16 * 1024];
    let (progress, changed) = &*publication;
    loop {
        let state = changed
            .wait_while(progress.lock().unwrap(), |p| {
                !p.closed && p.latest == published
            })
            .unwrap();
        let (checkpoint, closed) = (state.latest, state.closed);
        drop(state);

        if checkpoint != published {
            while offset < checkpoint.bytes {
                let len = (checkpoint.bytes - offset).min(buffer.len() as u64) as usize;
                reader.read_exact(&mut buffer[..len])?;
                offset += len as u64;
                decoder.push(&buffer[..len]);
                for packet in decoder.by_ref() {
                    history.push(&packet);
                }
            }
            if decoder.discarded_bytes() != 0 || decoder.trailing() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid OZLOG frame",
                ));
            }
            let mut next = history.snapshot(checkpoint);
            let mut current = view.lock().unwrap();
            next.live_scene.clone_from(&current.live_scene);
            let old = std::mem::replace(&mut *current, Arc::new(next));
            drop(current);
            drop(old);
            published = checkpoint;
        }
        if closed {
            return Ok(());
        }
    }
}
