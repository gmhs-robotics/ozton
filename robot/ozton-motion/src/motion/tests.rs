use super::*;

#[derive(Default)]
struct TestDrive {
    brakes: usize,
    fail_stop: bool,
    active: bool,
}

impl MotionDrive for TestDrive {
    type Fault = &'static str;

    fn brake_drive(&mut self, _: BrakeMode) -> Result<(), Self::Fault> {
        self.brakes += 1;
        if self.fail_stop { Err("brake") } else { Ok(()) }
    }
    fn motion_active(&self) -> bool {
        self.active
    }
    fn traveled_meters(&self) -> Option<f64> {
        Some(0.0)
    }
}

fn run<F: Future>(future: F) -> F::Output {
    let mut future = std::pin::pin!(future);
    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
    loop {
        if let std::task::Poll::Ready(result) = future.as_mut().poll(&mut cx) {
            return result;
        }
        std::thread::yield_now();
    }
}

struct Probe(Handoff);
impl MotionOps for Probe {}
impl Motion<TestDrive> for Probe {
    type Error = MotionError<&'static str>;
    async fn execute<'c, 'a>(
        self,
        ctx: &'a mut MotionContext<'c, TestDrive>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        assert_eq!(ctx.handoff, self.0);
        ctx.check_hooks()
    }
}

#[test]
fn compatible_chain_has_only_final_brake() {
    let mut drive = TestDrive {
        active: true,
        ..Default::default()
    };
    run(Probe(Handoff::Continuous)
        .then(Probe(Handoff::Stop))
        .run(&mut drive))
    .unwrap();
    assert_eq!(drive.brakes, 1);
}

#[test]
fn final_brake_failure_is_reported() {
    let mut drive = TestDrive {
        active: true,
        fail_stop: true,
        ..Default::default()
    };
    assert!(matches!(
        run(Probe(Handoff::Stop).run(&mut drive)),
        Err(MotionError::StopFailed("brake"))
    ));
}

#[test]
fn pending_action_respects_timeout() {
    let mut drive = TestDrive {
        active: true,
        ..Default::default()
    };
    let action = Probe(Handoff::Stop)
        .then_async(std::future::pending::<Result<(), std::io::Error>>)
        .with_timeout(Duration::from_millis(20));
    assert!(matches!(
        run(action.run_with(&mut drive, Duration::from_millis(1))),
        Err(MotionError::StageTimeout)
    ));
}
