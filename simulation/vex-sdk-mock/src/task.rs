//! VEXos Task Scheduler Functions -> advances the 1000 Hz physics simulator.

use core::ffi::{c_char, c_int, c_void};

use crate::sim::{clock, world};

#[cfg(target_os = "linux")]
mod idle {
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
}

#[unsafe(no_mangle)]
pub extern "C" fn vexTaskAdd(
    _callback: unsafe extern "C" fn() -> c_int,
    _interval: c_int,
    _label: *const c_char,
) {
}

#[unsafe(no_mangle)]
pub extern "C" fn vexTaskGetCallbackAndId(_index: u32, _callback_id: *mut c_int) -> *mut c_void {
    core::ptr::null_mut()
}

#[unsafe(no_mangle)]
pub extern "C" fn vexTaskSleep(time: u32) {
    if time == 0 {
        return vexTasksRun();
    }
    // A sleeping task still needs physics, controller input and scene updates.
    let simulator = world();
    let wake = clock::now_ns() + u64::from(time) * 1_000_000;
    loop {
        let Ok(mut sim) = simulator.lock() else {
            return;
        };
        let now = clock::now_ns();
        if now >= wake && (sim.next_step_ns > wake || clock::is_sprint()) {
            return;
        }
        if !clock::is_sprint() && now < sim.next_step_ns {
            let wait_ns = sim.next_step_ns.min(wake) - now;
            drop(sim);
            clock::sleep_us(wait_ns.div_ceil(1_000));
        } else {
            sim.step_to_now();
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexTaskHardwareConcurrency() -> i32 {
    1
}

#[unsafe(no_mangle)]
pub extern "C" fn vexBackgroundProcessing() {
    vexTasksRun();
}

#[unsafe(no_mangle)]
pub extern "C" fn vexTasksRun() {
    let Ok(mut sim) = world().lock() else {
        return;
    };
    // Return immediately after a step or command, and allow the executor a
    // nonblocking pass before parking on a repeated empty poll.
    #[cfg(target_os = "linux")]
    if sim.idle
        && let Some(wait) = idle::Wait::new(&sim)
    {
        drop(sim);
        // An interrupted wait or socket error just resumes SDK service.
        let _ = wait.run();
        let Ok(reacquired) = world().lock() else {
            return;
        };
        sim = reacquired;
    }
    sim.step_to_now();
}
