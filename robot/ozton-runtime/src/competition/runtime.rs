//! Explicit builder-driven competition runtime.

mod drivetrain {
    //! Register chassis cleanup separately from application-owned mechanism hooks.
    use ozton_drivetrain::{BrakeMode, Drivetrain};
    use ozton_motion::MotionDrive;

    use super::*;

    /// A configured estimator starts one worker. A bare drivetrain needs none.
    pub trait StartLocalization<T> {
        fn starter(&self, tracking: &T) -> Option<LocStarter>;
    }

    impl<T> StartLocalization<T> for () {
        fn starter(&self, _: &T) -> Option<LocStarter> {
            None
        }
    }

    impl<S: TrackingSources + 'static, B: Boundary + 'static> StartLocalization<Tracking<S>>
        for Localization<B>
    where
        Tracking<S>: TrackingSystem + ProvidesDriveEncoders,
    {
        fn starter(&self, tracking: &Tracking<S>) -> Option<LocStarter> {
            let tracking = tracking.clone();
            let localization = self.clone();
            Some(Box::new(move |period| {
                LocalizationWorker::start(tracking, localization, period)
            }))
        }
    }

    type SelectDrive<R, M, T, L> = fn(&mut R) -> &mut Drivetrain<M, T, L>;
    impl<R: 'static, E: Display + 'static> Runtime<R, E> {
        /// Register lifecycle stops and start localization when present.
        #[must_use]
        pub fn with_drivetrain<M: 'static, T: 'static, L: StartLocalization<T> + 'static>(
            mut self,
            select: SelectDrive<R, M, T, L>,
        ) -> Self
        where
            Drivetrain<M, T, L>: MotionDrive,
            <Drivetrain<M, T, L> as MotionDrive>::Fault: std::fmt::Debug,
        {
            let drive = select(&mut self.robot);
            self.localization_starter = drive.localization.starter(&drive.tracking);
            self.chassis_stop = Some(Box::new(move |robot, mode| {
                select(robot)
                    .brake_drive(mode)
                    .map_err(|e| format!("Chassis stop failed: {e:?}"))
            }));
            self
        }

        /// Choose the normal stop policy. Faults and driver handoff always brake.
        #[must_use]
        pub fn with_stop_mode(mut self, mode: BrakeMode) -> Self {
            self.stop_mode = mode;
            self
        }

        pub(in crate::competition) fn stop_chassis(&mut self, mode: BrakeMode) -> bool {
            let failed = ozton_motion::activation::take_stop_failure();
            if failed {
                self.selector
                    .status("Emergency stop failed during cancellation");
            }
            let mode = if failed { BrakeMode::Brake } else { mode };
            if let Some(stop) = &self.chassis_stop
                && let Err(error) = stop(&mut self.robot, mode)
            {
                crate::log_event!(Error, "competition", "{error}");
                self.selector.status(&error);
                return false;
            }
            !failed
        }

        pub(in crate::competition) fn stop_robot(&mut self) -> bool {
            let stopped = self.stop_chassis(self.stop_mode);
            if let Some(hook) = &mut self.stop_hook {
                hook(&mut self.robot);
            }
            stopped
        }

        pub(in crate::competition) fn fault_stop_robot(&mut self) {
            self.stop_chassis(ozton_drivetrain::BrakeMode::Brake);
            if let Some(hook) = self.fault_stop_hook.as_mut().or(self.stop_hook.as_mut()) {
                hook(&mut self.robot);
            }
        }
    }
}
use std::{fmt::Display, time::Duration};

use drivetrain::StartLocalization;
use ozton_game::{Alliance, Setup, Side};
use ozton_localization::{Localization, field::Boundary};
use ozton_tracking::{ProvidesDriveEncoders, Tracking, TrackingSources, TrackingSystem};
use ozton_ui::{RouteChoice, RouteSelector, RouteUi, menu::ExpectedPort};
use vexide::competition::CompetitionMode;

use super::{
    BoundRoute, Route, RunContext,
    routes::{AsyncRobotCall, OpFn},
    selector_task::TaskSelector,
    session,
};
use crate::{clock::CONTROL_PERIOD, localization::LocalizationWorker};

type UiFactory =
    Box<dyn FnOnce(Vec<RouteChoice<Option<usize>>>) -> Box<dyn RouteSelector<Option<usize>>>>;

type LocStarter = Box<dyn FnOnce(Duration) -> LocalizationWorker>;
type ChassisStop<R> = Box<dyn Fn(&mut R, ozton_drivetrain::BrakeMode) -> Result<(), String>>;
type StopHook<R> = Box<dyn FnMut(&mut R)>;
type ModeHook<R> = Box<dyn FnMut(&mut R, CompetitionMode)>;

/// Runs competition lifecycle, UI route selection, lazy localization, and automatic telemetry.
pub struct Runtime<R, E = crate::control_error::ControlError> {
    pub(super) robot: R,
    #[cfg(not(target_os = "vexos"))]
    usb_selector: super::usb::Selector<R, E>,
    routes: Vec<Route<R, E>>,
    bound_routes: Vec<BoundRoute<R, E>>,
    ui_factory: Option<UiFactory>,
    pub(super) selector: TaskSelector<Option<usize>>,
    pub(super) control_period: Duration,
    localization_period: Duration,
    localization_starter: Option<LocStarter>,
    localization: Option<LocalizationWorker>,
    ports: Option<&'static [ExpectedPort]>,
    pub(super) driver_op: Option<OpFn<R, E>>,
    chassis_stop: Option<ChassisStop<R>>,
    stop_mode: ozton_drivetrain::BrakeMode,
    stop_hook: Option<StopHook<R>>,
    pub(super) fault_stop_hook: Option<StopHook<R>>,
    pub(super) mode_hook: Option<ModeHook<R>>,
}

impl<R: 'static, E: Display + 'static> Runtime<R, E> {
    pub fn new(robot: R) -> Self {
        Self {
            robot,
            #[cfg(not(target_os = "vexos"))]
            usb_selector: super::usb::Selector::new(),
            routes: Vec::new(),
            bound_routes: Vec::new(),
            ui_factory: None,
            selector: TaskSelector::new(Box::new(DisabledSelector)),
            control_period: CONTROL_PERIOD,
            localization_period: CONTROL_PERIOD,
            localization_starter: None,
            localization: None,
            ports: None,
            driver_op: None,
            chassis_stop: None,
            stop_mode: ozton_drivetrain::BrakeMode::Coast,
            stop_hook: None,
            fault_stop_hook: None,
            mode_hook: None,
        }
    }

    #[must_use]
    pub fn with_ui<U: RouteUi<Option<usize>> + 'static>(mut self, ui: U) -> Self {
        self.ui_factory = Some(Box::new(move |choices| {
            Box::new(ui.into_selector(choices.into_iter(), None))
        }));
        self
    }

    /// Supply the expected smart port manifest (used for automatic device telemetry labels).
    #[must_use]
    pub fn with_ports(mut self, ports: &'static [ExpectedPort]) -> Self {
        self.ports = Some(ports);
        self
    }

    /// Start tracking with the configured estimator when the runtime starts.
    /// A surveyed pose can be registered before or after startup. Explicit
    /// pauses suspend sampling until the next registration.
    #[must_use]
    pub fn with_localization<S: TrackingSources + 'static, B: Boundary + 'static>(
        mut self,
        select: impl FnOnce(&R) -> (&Tracking<S>, &Localization<B>),
    ) -> Self
    where
        Tracking<S>: TrackingSystem + ProvidesDriveEncoders,
    {
        let (tracking, localization) = select(&self.robot);
        self.localization_starter = localization.starter(tracking);
        self
    }

    #[must_use]
    pub const fn with_localization_period(mut self, period: Duration) -> Self {
        self.localization_period = period;
        self
    }

    #[must_use]
    pub const fn with_control_period(mut self, period: Duration) -> Self {
        self.control_period = period;
        self
    }

    #[must_use]
    pub fn on_stop(mut self, stop: impl FnMut(&mut R) + 'static) -> Self {
        self.stop_hook = Some(Box::new(stop));
        self
    }

    #[must_use]
    pub fn on_fault_stop(mut self, stop: impl FnMut(&mut R) + 'static) -> Self {
        self.fault_stop_hook = Some(Box::new(stop));
        self
    }

    #[must_use]
    pub fn on_mode_change(mut self, hook: impl FnMut(&mut R, CompetitionMode) + 'static) -> Self {
        self.mode_hook = Some(Box::new(hook));
        self
    }

    #[must_use]
    pub fn driver<F>(mut self, op: F) -> Self
    where
        F: Copy + 'static + for<'a> AsyncRobotCall<'a, R, E>,
    {
        self.driver_op = Some(std::rc::Rc::new(move |robot, ctx| {
            Box::pin(op.call(robot, ctx))
        }));
        self
    }

    #[must_use]
    pub fn routes(mut self, routes: impl IntoIterator<Item = Route<R, E>>) -> Self {
        self.routes.extend(routes);
        self
    }

    pub async fn compete(mut self) -> ! {
        #[cfg(feature = "logging")]
        if let Some(ports) = self.ports {
            ozton_tracking::hardware::set_port_labels(
                ports.iter().map(|entry| (entry.port, entry.label)),
            );
        }

        if let Some(starter) = self.localization_starter.take() {
            self.localization = Some(starter(self.localization_period));
        }

        if let Some(factory) = self.ui_factory.take() {
            let mut bound = Vec::new();
            let mut choices = Vec::with_capacity(self.routes.len());
            for route in &self.routes {
                let mut default_id = None;
                let variants = [Setup::Match, Setup::Skills].map(|setup| {
                    [Alliance::Red, Alliance::Blue].map(|alliance| {
                        [Side::Left, Side::Right].map(|side| {
                            route.select(setup, alliance, side).map(|b| {
                                let id = bound.len();
                                bound.push(b);
                                default_id.get_or_insert(id);
                                Some(id)
                            })
                        })
                    })
                });
                choices.push(RouteChoice {
                    label: route.label,
                    action: default_id,
                    variants,
                });
            }
            self.bound_routes = bound;
            self.selector = TaskSelector::new(factory(choices));
        }

        let _selector_task = self.selector.start();
        session::compete(self).await
    }

    pub(super) fn selected_route(&self) -> Option<BoundRoute<R, E>> {
        #[cfg(not(target_os = "vexos"))]
        {
            self.usb_selector.selected.clone()
        }
        #[cfg(target_os = "vexos")]
        {
            self.selector
                .action()
                .and_then(|id| self.bound_routes.get(id))
                .cloned()
        }
    }

    #[cfg(not(target_os = "vexos"))]
    pub(super) async fn poll_usb(&mut self) {
        loop {
            self.usb_selector.poll(&self.routes);
            vexide::time::sleep(CONTROL_PERIOD).await;
        }
    }

    pub(super) fn mode_changed(&mut self, mode: CompetitionMode) {
        if mode == CompetitionMode::Disabled {
            self.selector.status("Select autonomous route");
        }
        #[cfg(not(target_os = "vexos"))]
        if mode != CompetitionMode::Disabled {
            self.usb_selector.clear_input();
        }
        if let Some(localization) = &self.localization {
            localization.mode_changed(mode);
        }
        if let Some(hook) = &mut self.mode_hook {
            hook(&mut self.robot, mode);
        }
    }

    pub(super) fn driver_context(&self) -> RunContext {
        if let Some(route) = self.selected_route() {
            RunContext {
                mode: CompetitionMode::Driver,
                mirror: ozton_game::FieldTransform::Identity,
                ..route.context
            }
        } else {
            RunContext {
                mode: CompetitionMode::Driver,
                ..RunContext::default()
            }
        }
    }
}

struct DisabledSelector;

impl<A> RouteSelector<Option<A>> for DisabledSelector {
    fn action(&self) -> Option<A> {
        None
    }

    fn poll(&mut self, _: bool) -> Option<Option<A>> {
        None
    }

    fn status(&mut self, _: &str) {}
}
