use std::{
    fs::File,
    io,
    sync::{Arc, Mutex},
};

use super::{window::Window, Checkpoint, Publication, View};

pub(super) fn follow(
    reader: File,
    publication: Publication,
    view: Arc<Mutex<Arc<View>>>,
) -> io::Result<()> {
    let mut history = Window::default();
    let mut reader = ozton_analysis::log::Follower::open(reader)?;
    let mut published = Checkpoint::default();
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
            reader.through::<io::Error>(Some(checkpoint.bytes), |packet| {
                history.push(packet);
                Ok(())
            })?;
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
