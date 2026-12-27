use std::{path::PathBuf, sync::mpsc};

#[derive(Default)]
pub(in crate::workspaces::field) enum Capture {
    #[default]
    Setup,
    Recording,
    Saving(mpsc::Receiver<Result<Option<PathBuf>, crate::HubError>>),
}

impl Capture {
    pub fn started(&self) -> bool {
        !matches!(self, Self::Setup)
    }

    pub fn poll(&self) -> Option<Result<Option<PathBuf>, crate::HubError>> {
        let Self::Saving(receive) = self else {
            return None;
        };
        match receive.try_recv() {
            Ok(result) => Some(result),
            Err(mpsc::TryRecvError::Empty) => None,
            Err(mpsc::TryRecvError::Disconnected) => {
                Some(Err("Camera recording stopped before saving".into()))
            }
        }
    }
}
