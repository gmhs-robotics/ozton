//! Coordinate the robot process and recorder without blocking the UI on a live worker.
use std::{path::PathBuf, time::Instant};

use ozton_simulator::{local_socket::STOP_GRACE, protocol::ControllerInput};

use super::{ipc, Sim};

impl Drop for Sim {
    fn drop(&mut self) {
        self.terminate_child();
    }
}

impl Sim {
    pub fn running(&self) -> bool {
        self.child.is_some() && self.stopping_since.is_none()
    }

    /// Keep setup fixed from the start of a build through the final recording flush.
    pub fn locked(&self) -> bool {
        self.building() || self.bridge.is_some()
    }

    pub fn stop(&mut self) {
        self.ui_controller = ControllerInput::default();
        self.last_sent_controllers = [ControllerInput::idle(0), ControllerInput::idle(1)];
        if let Some(bridge) = &self.bridge {
            if self.stopping_since.is_none() {
                bridge.send(ipc::SimCommand::Quit);
                self.stopping_since = Some(Instant::now());
            }
        }
    }

    fn terminate_child(&mut self) {
        if let Some(mut child) = self.child.take() {
            let _ = child.kill();
            let _ = child.wait();
            self.active_binary = None;
            self.worker = None;
        }
    }

    pub fn finishing(&self) -> bool {
        self.bridge.is_some() && !self.running()
    }

    pub(super) fn poll_child(&mut self) {
        let Some(child) = &mut self.child else {
            return;
        };
        match child.try_wait() {
            Ok(Some(status)) => {
                if !status.success() {
                    self.exit_error = Some(format!(
                        "Robot program stopped unexpectedly ({status}). The recording may be incomplete."
                    ));
                }
                self.child = None;
                self.active_binary = None;
                self.worker = None;
                self.stop();
            }
            Err(error) => {
                self.exit_error = Some(format!("Could not check the robot program: {error}"));
                self.terminate_child();
            }
            Ok(None)
                if self
                    .stopping_since
                    .is_some_and(|start| start.elapsed() >= STOP_GRACE) =>
            {
                self.exit_error = Some(
                    "Robot program stopped responding. The recording may be incomplete.".into(),
                );
                self.terminate_child();
            }
            Ok(None)
                if self
                    .bridge
                    .as_ref()
                    .is_some_and(|bridge| bridge.worker.is_finished()) =>
            {
                self.stop();
            }
            Ok(None) => {}
        }
    }

    pub fn take_finished_capture(&mut self) -> Option<Result<PathBuf, crate::HubError>> {
        if self.child.is_some() || !self.bridge.as_ref()?.worker.is_finished() {
            return None;
        }
        let start_failure = self
            .socket_dir
            .take()
            .and_then(|dir| ozton_simulator::launch::start_failure(dir.path()));
        self.stopping_since = None;
        let bridge = self.bridge.take()?;
        let result = bridge
            .worker
            .join()
            .unwrap_or_else(|_| Err("Simulator recording worker stopped unexpectedly".into()));
        let exit_error = self.exit_error.take();
        if let Some(error) = start_failure {
            self.last_error = Some(error.clone());
            return Some(Err(error.into()));
        }
        Some(match (result, exit_error) {
            (Err(error), _) => Err(error),
            (Ok(()), Some(error)) => Err(error.into()),
            (Ok(()), None) => Ok(bridge.capture_path),
        })
    }
}
