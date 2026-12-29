//! Linux ppoll can wait for IPC with a sub-millisecond wall-clock timeout.

use std::{os::unix::net::UnixStream, time::Duration};

use ozton_simulator::physics::PHYSICS_TICK;
use rustix::event::{PollFd, PollFlags, Timespec, poll};

use crate::sim::{
    SimWorld,
    clock::{self, SimSpeed},
};

pub(super) struct Wait {
    socket: Option<UnixStream>,
    timeout: Timespec,
}

fn timeout(now: u64, deadline: u64, speed: SimSpeed) -> Option<Duration> {
    let remaining = Duration::from_nanos(deadline.checked_sub(now)?);
    let wall = match speed {
        SimSpeed::Sprint => return None,
        SimSpeed::Realtime => remaining,
        SimSpeed::Scaled(scale) => remaining.div_f64(scale),
    };
    // Even in slow motion give other runnable firmware tasks a turn.
    (!wall.is_zero()).then_some(wall.min(PHYSICS_TICK))
}

impl Wait {
    pub(super) fn new(sim: &SimWorld) -> Option<Self> {
        let wall = timeout(clock::now_ns(), sim.next_step_ns, clock::speed_mode())?;
        Some(Self {
            socket: sim.ipc.command_socket().ok()?,
            timeout: wall.try_into().ok()?,
        })
    }

    pub(super) fn run(&self) -> rustix::io::Result<usize> {
        let mut fd = self.socket.as_ref().map(|s| PollFd::new(s, PollFlags::IN));
        poll(fd.as_mut_slice(), Some(&self.timeout))
    }
}
