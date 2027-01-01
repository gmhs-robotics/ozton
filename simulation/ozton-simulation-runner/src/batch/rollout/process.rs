use ozton_simulator::local_socket::{STOP_GRACE, UnixListener, UnixStream};

use super::*;

/// Reap on every exit, including telemetry or setup errors.
pub(in crate::batch) struct Robot(std::process::Child);
impl Drop for Robot {
    fn drop(&mut self) {
        if !matches!(self.0.try_wait(), Ok(Some(_))) {
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }
}
impl Robot {
    pub fn connect(
        cmd: &mut Command,
        listener: UnixListener,
        directory: &Path,
        seed: u64,
        cancelled: impl Fn() -> bool,
    ) -> Result<(Self, UnixStream), RunError> {
        let mut robot =
            Self(cmd.spawn().map_err(|e| {
                RunError::Sim(format!("Could not start simulated robot binary: {e}"))
            })?);
        let start = Instant::now();
        loop {
            if cancelled() {
                return Err(RunError::Sim("Simulation cancelled".into()));
            }
            match listener.accept() {
                Ok((s, _)) => {
                    let timeout = Some(Duration::from_millis(25));
                    s.set_nonblocking(false)?;
                    s.set_read_timeout(timeout)?;
                    s.set_write_timeout(timeout)?;
                    return Ok((robot, s));
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => {
                    if let Some(status) = robot.0.try_wait()? {
                        let reason=ozton_simulator::launch::start_failure(directory).unwrap_or_else(||format!("Simulated robot exited ({status}) before connecting to IPC socket"));
                        return Err(RunError::Sim(format!("Seed {seed}: {reason}")));
                    }
                    if start.elapsed() > Duration::from_secs(10) {
                        return Err(RunError::Sim(
                            "Timed out waiting for simulated robot to connect".into(),
                        ));
                    }
                    std::thread::sleep(Duration::from_millis(4));
                }
                Err(e) => return Err(RunError::Sim(format!("Sim socket accept failed: {e}"))),
            }
        }
    }

    pub fn finish(mut self, cancelled: bool) {
        if cancelled {
            let wait = Instant::now();
            while wait.elapsed() < STOP_GRACE && matches!(self.0.try_wait(), Ok(None)) {
                std::thread::sleep(Duration::from_millis(10));
            }
        }
    }
}
