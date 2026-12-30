//! Competition lifecycle and cancellation built on vexide's Compete runtime.

use std::{
    convert::Infallible,
    fmt::Display,
    future::{Future, pending, poll_fn},
    ops::ControlFlow,
    pin::{Pin, pin},
    task::Poll,
    time::Duration,
};

use ozton_ui::RouteSelector;
use vexide::{
    competition::{self, CompetitionMode, CompetitionRuntime},
    time::sleep,
};

use super::Runtime;
use crate::clock::CONTROL_PERIOD;

pub(crate) async fn compete<R: 'static, E: Display + 'static>(robot: Runtime<R, E>) -> ! {
    let _startup = crate::startup::Startup::begin();
    #[cfg(feature = "logging")]
    let _diagnostics = crate::diagnostics::start_diagnostics();
    crate::log_event!(Info, "autonomous", "Autonomous route required");
    crate::log_event!(
        Info,
        "competition",
        "Ready with {:.1} ms control period",
        robot.control_period.as_secs_f64() * 1000.0
    );
    match CompetitionRuntime::<Runtime<R, E>, Infallible, _, _, _, _, _>::builder(robot)
        .on_connect(connection_changed)
        .on_disconnect(connection_changed)
        .while_disabled(|robot| mode_future(robot, CompetitionMode::Disabled))
        .while_autonomous(|robot| mode_future(robot, CompetitionMode::Autonomous))
        .while_driving(|robot| mode_future(robot, CompetitionMode::Driver))
        .finish()
        .await {}
}

fn connection_changed<R: 'static, E: Display + 'static>(
    robot: &mut Runtime<R, E>,
) -> Pin<Box<dyn Future<Output = ControlFlow<Infallible>> + '_>> {
    Box::pin(async {
        super::activation::advance();
        robot.stop_robot();
        ControlFlow::Continue(())
    })
}

async fn hold_mode(work: impl Future<Output = ()>, mut active: impl FnMut() -> bool) {
    let mut work = pin!(Some(work));
    poll_fn(|cx| {
        if !active()
            || work
                .as_mut()
                .as_pin_mut()
                .is_some_and(|future| future.poll(cx).is_ready())
        {
            work.set(None);
        }
        Poll::<()>::Pending
    })
    .await;
}

async fn run_mode<R: 'static, E: Display + 'static>(
    robot: &mut Runtime<R, E>,
    mode: CompetitionMode,
    connected: bool,
) {
    let work = async {
        let mut session = CompetitionSession(robot);
        match mode {
            CompetitionMode::Disabled => session.disabled().await,
            CompetitionMode::Autonomous => session.autonomous().await,
            CompetitionMode::Driver => session.driver().await,
        }
    };
    hold_mode(work, || {
        let status = competition::status();
        status.mode() == mode && status.is_connected() == connected
    })
    .await;
}

fn mode_future<R: 'static, E: Display + 'static>(
    robot: &mut Runtime<R, E>,
    mode: CompetitionMode,
) -> Pin<Box<dyn Future<Output = ControlFlow<Infallible>> + '_>> {
    let connected = competition::is_connected();
    Box::pin(async move {
        run_mode(robot, mode, connected).await;
        ControlFlow::Continue(())
    })
}

pub(super) struct CompetitionSession<'a, R, E>(pub(super) &'a mut Runtime<R, E>);

impl<R: 'static, E: Display + 'static> CompetitionSession<'_, R, E> {
    fn enter(&mut self, mode: CompetitionMode) {
        if mode == CompetitionMode::Disabled {
            self.0.stop_robot();
        }
        crate::log_event!(Info, "competition", "Entered {mode:?} mode");
        self.0.selector.poll(mode == CompetitionMode::Disabled);
        self.0.mode_changed(mode);
    }

    pub(super) async fn disabled(&mut self) {
        let _activation = super::activation::Activation::enter();
        self.enter(CompetitionMode::Disabled);
        while_in_mode(
            pending::<()>(),
            CompetitionMode::Disabled,
            self.0.control_period,
        )
        .await;
    }

    pub(super) async fn driver(&mut self) {
        let mut activation = super::activation::Activation::enter();
        self.enter(CompetitionMode::Driver);
        if !self.0.stop_chassis(ozton_drivetrain::BrakeMode::Brake) {
            self.0.fault_stop_robot();
            return;
        }
        self.0.selector.status("Driver control");
        let period = self.0.control_period;
        let ctx = self.0.driver_context();
        let Some(driver_op) = self.0.driver_op.clone() else {
            while_in_mode(pending::<()>(), CompetitionMode::Driver, period).await;
            return;
        };
        let Some(result) = while_in_mode(
            driver_op(&mut self.0.robot, ctx),
            CompetitionMode::Driver,
            period,
        )
        .await
        else {
            return;
        };
        activation.renew();
        match result {
            Ok(()) => {
                if !self.0.stop_robot() {
                    self.0.fault_stop_robot();
                }
            }
            Err(error) => {
                self.0.fault_stop_robot();
                let _ = &error;
                crate::log_event!(Error, "driver", "Control fault ({error})");
                self.0.selector.status(&error.to_string());
            }
        }
    }

    pub(super) async fn autonomous(&mut self) {
        let mut activation = super::activation::Activation::enter();
        let mode = CompetitionMode::Autonomous;
        self.enter(mode);
        let period = self.0.control_period;
        if let Some(route) = self.0.selected_route() {
            #[cfg(all(feature = "logging", target_os = "vexos"))]
            let _route_scope = super::activation::RouteScope::enter();
            self.0
                .selector
                .status(&format!("Autonomous: {}", route.label));
            crate::log_event!(
                Info,
                "autonomous",
                "Starting route {:?}, alliance={:?}, side={:?}",
                route.label,
                route.context.alliance,
                route.context.side
            );
            let result = while_in_mode(route.run(&mut self.0.robot), mode, period).await;
            let Some(result) = result.filter(|_| competition::mode() == mode) else {
                crate::log_event!(Info, "autonomous", "Aborted route {:?}", route.label);
                return;
            };
            activation.renew();
            let completed = match result {
                Ok(()) => {
                    if !self.0.stop_robot() {
                        self.0.fault_stop_robot();
                        return;
                    }
                    crate::log_event!(Info, "autonomous", "Completed route {:?}", route.label);
                    true
                }
                Err(error) => {
                    self.0.fault_stop_robot();
                    self.0.route_failed(route.label, error);
                    false
                }
            };
            #[cfg(feature = "logging")]
            let saved = crate::diagnostics::flush_sd_logging();
            #[cfg(not(feature = "logging"))]
            let saved = true;
            if completed {
                self.0.selector.status(if saved {
                    "Autonomous complete"
                } else {
                    "Autonomous complete (SD error)"
                });
            }
        } else {
            self.0.selector.status("Autonomous disabled");
        }
        while_in_mode(pending::<()>(), mode, period).await;
    }
}

pub(crate) async fn while_in_mode<T>(
    route: impl Future<Output = T>,
    mode: CompetitionMode,
    period: Duration,
) -> Option<T> {
    let token = super::activation::Token::capture(mode);
    let mut route = pin!(route);
    let interval = period.clamp(Duration::from_millis(1), CONTROL_PERIOD);
    let mut mode_check = sleep(interval);
    poll_fn(|cx| {
        if !token.active() {
            return Poll::Ready(None);
        }
        if let Poll::Ready(result) = route.as_mut().poll(cx) {
            return Poll::Ready(token.active().then_some(result));
        }
        if Pin::new(&mut mode_check).poll(cx).is_ready() {
            mode_check = sleep(interval);
            let _ = Pin::new(&mut mode_check).poll(cx);
        }
        Poll::Pending
    })
    .await
}
