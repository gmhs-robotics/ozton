use std::{
    io::{self, ErrorKind},
    sync::mpsc::{Receiver, RecvTimeoutError, TryRecvError},
    time::{Duration, Instant},
};

use ozton_simulation_runner::batch::jobs::{select_and_start, Route};
use ozton_simulator::{
    competition::RunMode,
    local_socket::{UnixListener, UnixStream},
    protocol::{encode_frame, SimSpeed, CMD_SAMPLE_SCENE},
};

use super::{commands::flush_frame, LiveViewport, SimCommand};

pub(super) struct Connection {
    pub stream: UnixStream,
    pub sample_pending: bool,
    commands: Receiver<SimCommand>,
    pending: Vec<u8>,
    quit: bool,
}

impl Connection {
    pub fn accept(
        listener: UnixListener,
        commands: Receiver<SimCommand>,
    ) -> Result<Self, crate::HubError> {
        let start = Instant::now();
        let mut pending = Vec::new();
        let mut quit = false;
        loop {
            match listener.accept() {
                Ok((stream, _)) => {
                    stream.set_nonblocking(true).map_err(|error| {
                        format!("Could not configure simulator telemetry: {error}")
                    })?;
                    return Ok(Self {
                        stream,
                        sample_pending: false,
                        commands,
                        pending,
                        quit,
                    });
                }
                Err(error) if error.kind() == ErrorKind::Interrupted => continue,
                Err(error) if error.kind() == ErrorKind::WouldBlock => {}
                Err(error) => {
                    return Err(format!("Could not open simulator telemetry: {error}").into())
                }
            }
            if quit || start.elapsed() >= Duration::from_secs(8) {
                return Err("Simulator ended before recording telemetry".into());
            }

            // A mode change or field action can arrive while the child is loading.
            // Keep the bytes in order and recheck accept even when Stop wins the race.
            let command = match commands.recv_timeout(Duration::from_millis(10)) {
                Ok(command) => command,
                Err(RecvTimeoutError::Timeout) => continue,
                Err(RecvTimeoutError::Disconnected) => SimCommand::Quit,
            };
            quit = matches!(command, SimCommand::Quit);
            if let Some(frame) = command.frame() {
                pending.extend(frame);
            }
        }
    }

    pub fn start_route(
        &mut self,
        route: &Route,
        mode: RunMode,
        speed: SimSpeed,
    ) -> Result<Vec<u8>, crate::HubError> {
        if self.quit {
            return Ok(Vec::new());
        }
        self.stream.set_nonblocking(false)?;
        self.stream
            .set_read_timeout(Some(Duration::from_millis(25)))?;
        self.stream
            .set_write_timeout(Some(Duration::from_secs(1)))?;
        let result = select_and_start(&mut self.stream, route, mode, speed, || loop {
            let command = match self.commands.try_recv() {
                Ok(command) => command,
                Err(TryRecvError::Disconnected) => SimCommand::Quit,
                Err(TryRecvError::Empty) => return false,
            };
            self.quit = matches!(command, SimCommand::Quit);
            if let Some(frame) = command.frame() {
                self.pending.extend(frame);
            }
            if self.quit {
                return true;
            }
        });
        self.stream.set_nonblocking(true)?;
        if self.quit {
            return Ok(Vec::new());
        }
        Ok(result?)
    }

    pub fn send_commands(&mut self, viewport: &LiveViewport) -> io::Result<()> {
        loop {
            flush_frame(&mut self.stream, &mut self.pending)?;
            if !self.pending.is_empty() || self.quit {
                return Ok(());
            }
            let command = match self.commands.try_recv() {
                Ok(command) => command,
                Err(TryRecvError::Disconnected) => SimCommand::Quit,
                Err(TryRecvError::Empty) => {
                    if !self.sample_pending && viewport.take_request() {
                        self.sample_pending = true;
                        self.pending = encode_frame(CMD_SAMPLE_SCENE, &[]);
                        continue;
                    }
                    return Ok(());
                }
            };
            self.quit = matches!(command, SimCommand::Quit);
            if let Some(frame) = command.frame() {
                self.pending = frame;
            }
        }
    }
}
