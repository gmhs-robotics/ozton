use std::{
    fs, io,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
};

use ozton_log::{self as wire, Value};

use crate::replay::capture::{Recording as Capture, View};

pub(super) struct Recording {
    pub path: PathBuf,
    file: Mutex<Capture>,
    view: Arc<Mutex<Arc<View>>>,
}

impl Recording {
    pub(super) fn create(dir: &Path, publisher: &str) -> io::Result<Self> {
        fs::create_dir_all(dir)?;
        let path = dir.join(crate::workspaces::field::capture_name("camera"));
        let mut metadata = Vec::new();
        wire::encode(
            &mut metadata,
            "STREAM_CONTEXT",
            None,
            [
                ("publisher", Value::Text(publisher)),
                ("clock", Value::Text("unix_microseconds")),
            ],
        )?;
        let view = Arc::new(Mutex::new(Arc::new(View::default())));
        let file = Mutex::new(Capture::open(
            &path,
            Arc::clone(&view),
            "camera",
            &metadata,
        )?);
        Ok(Self { path, file, view })
    }

    pub(super) fn native_bytes(&self) -> Option<u64> {
        Some(self.view.lock().ok()?.native_bytes)
    }

    pub(super) fn session(&self) -> Option<Arc<ozton_analysis::log::Session>> {
        Some(Arc::clone(&self.view.lock().ok()?.session))
    }

    pub(super) fn finish(&self) -> io::Result<()> {
        self.file
            .lock()
            .map_err(|_| io::Error::other("camera recording writer failed"))?
            .finish()
    }

    pub(super) fn append(&self, frames: &[u8]) -> io::Result<()> {
        let mut file = self
            .file
            .lock()
            .map_err(|_| io::Error::other("camera recording writer failed"))?;
        file.append_now(frames)
    }
}
