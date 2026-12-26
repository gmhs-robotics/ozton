//! Linux ppoll can wait for IPC with a sub-millisecond wall-clock timeout.

use std::{os::unix::net::UnixStream, time::Duration};

use ozton_sim_core::physics::PHYSICS_TICK;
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

#[cfg(test)]
mod tests {
    use std::io::{Read, Write};

    use ozton_sim_core::protocol::{CMD_CONTROLLER, ControllerInput, encode_frame};

    use super::*;

    #[test]
    fn waits_only_for_unspent_wall_time() {
        let tick = PHYSICS_TICK.as_nanos() as u64;
        assert_eq!(timeout(0, tick, SimSpeed::Sprint), None);
        assert_eq!(timeout(tick, tick, SimSpeed::Realtime), None);
        assert_eq!(timeout(tick + 1, tick, SimSpeed::Realtime), None);
        assert_eq!(
            timeout(tick / 2, tick, SimSpeed::Realtime),
            Some(PHYSICS_TICK / 2)
        );
        assert_eq!(
            timeout(tick / 2, tick, SimSpeed::Scaled(2.)),
            Some(PHYSICS_TICK / 4)
        );
        assert_eq!(timeout(0, tick, SimSpeed::Scaled(0.05)), Some(PHYSICS_TICK));
    }

    #[test]
    fn controller_input_wakes_poll_without_consuming_the_frame() {
        let (mut hub, mut robot) = UnixStream::pair().unwrap();
        robot.set_nonblocking(true).unwrap();
        let wait = Wait {
            socket: Some(robot.try_clone().unwrap()),
            timeout: PHYSICS_TICK.try_into().unwrap(),
        };
        let frame = encode_frame(CMD_CONTROLLER, &ControllerInput::idle(0).encode());
        hub.write_all(&frame).unwrap();
        assert_eq!(wait.run().unwrap(), 1);
        let mut received = vec![0; frame.len()];
        robot.read_exact(&mut received).unwrap();
        assert_eq!(received, frame);
        assert_eq!(wait.run().unwrap(), 0);
    }
}
