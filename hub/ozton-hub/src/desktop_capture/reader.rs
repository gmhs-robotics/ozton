use std::{
    fs::File,
    io::{self, Read},
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use ozton_log::{self as wire, Decoder};

use super::{live_scene::LiveScene, window::Window, Checkpoint, Publication, View};

pub(super) fn follow(
    reader: File,
    publication: Publication,
    view: Arc<Mutex<Arc<View>>>,
    interval: Duration,
) -> io::Result<()> {
    read_checkpoints(
        reader,
        publication,
        interval,
        Window::default(),
        |history, packet, _| history.push(packet),
        |history, checkpoint| {
            let mut next = history.snapshot(checkpoint);
            replace_view(&view, |previous| {
                next.live_scene.clone_from(&previous.live_scene);
                next
            });
        },
    )
}

pub(super) fn follow_scene(
    reader: File,
    publication: Publication,
    view: Arc<Mutex<Arc<View>>>,
) -> io::Result<()> {
    read_checkpoints(
        reader,
        publication,
        Duration::ZERO,
        LiveScene::default(),
        LiveScene::push,
        |scene, _| {
            let session = Arc::new(scene.session());
            replace_view(&view, |previous| View {
                live_scene: Some(session),
                ..previous.clone()
            });
        },
    )
}

fn replace_view(view: &Mutex<Arc<View>>, update: impl FnOnce(&View) -> View) {
    let mut published = view.lock().unwrap();
    let next = Arc::new(update(&published));
    let old = std::mem::replace(&mut *published, next);
    drop(published);
    drop(old);
}

fn read_checkpoints<T>(
    mut reader: File,
    publication: Publication,
    interval: Duration,
    mut index: T,
    mut push: impl FnMut(&mut T, &wire::Packet, usize),
    mut publish: impl FnMut(&T, Checkpoint),
) -> io::Result<()> {
    let mut header = [0; wire::FILE_HEADER.len()];
    reader.read_exact(&mut header)?;
    if header != *wire::FILE_HEADER {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid OZLOG header",
        ));
    }
    let mut published = Checkpoint::default();
    let mut offset = header.len() as u64;
    let mut decoder = Decoder::default();
    let mut line = 0;
    let mut next_publish = Instant::now();
    let mut buffer = [0; 16 * 1024];
    let (progress, changed) = &*publication;
    loop {
        let mut state = changed
            .wait_while(progress.lock().unwrap(), |p| {
                !p.closed && p.latest == published
            })
            .unwrap();
        let delay = next_publish.saturating_duration_since(Instant::now());
        if !state.closed && !delay.is_zero() {
            (state, _) = changed
                .wait_timeout_while(state, delay, |p| !p.closed)
                .unwrap();
        }
        let (checkpoint, closed) = (state.latest, state.closed);
        drop(state);

        if checkpoint != published {
            while offset < checkpoint.bytes {
                let len = (checkpoint.bytes - offset).min(buffer.len() as u64) as usize;
                reader.read_exact(&mut buffer[..len])?;
                offset += len as u64;
                decoder.push(&buffer[..len]);
                for packet in decoder.by_ref() {
                    line += 1;
                    push(&mut index, &packet, line);
                }
            }
            if decoder.discarded_bytes() != 0 || decoder.trailing() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid OZLOG frame",
                ));
            }
            publish(&index, checkpoint);
            published = checkpoint;
            next_publish = Instant::now() + interval;
        }
        if closed {
            return Ok(());
        }
    }
}
