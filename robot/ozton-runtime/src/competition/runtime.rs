//! Explicit builder-driven competition runtime.

use std::{fmt::Display, time::Duration};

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
type StopHook<R> = Box<dyn FnMut(&mut R)>;
type ModeHook<R> = Box<dyn FnMut(&mut R, CompetitionMode)>;

/// Runs competition lifecycle, UI route selection, lazy localization, and automatic telemetry.
pub struct Runtime<R, E = crate::control_error::ControlError> {
    pub(super) robot: R,
    #[cfg(not(target_os = "vexos"))]
    host_route: Option<BoundRoute<R, E>>,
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
    pub(super) stop_hook: Option<StopHook<R>>,
    pub(super) fault_stop_hook: Option<StopHook<R>>,
    pub(super) mode_hook: Option<ModeHook<R>>,
}

impl<R: 'static, E: Display + 'static> Runtime<R, E> {
    pub fn new(robot: R) -> Self {
        Self {
            robot,
            #[cfg(not(target_os = "vexos"))]
            host_route: None,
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
        let tracking = tracking.clone();
        let localization = localization.clone();
        self.localization_starter = Some(Box::new(move |period| {
            LocalizationWorker::start(tracking, localization, period)
        }));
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

        #[cfg(not(target_os = "vexos"))]
        {
            self.host_route = super::host::launch(&self.routes);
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
        if let Some(route) = &self.host_route {
            return Some(route.clone());
        }
        self.selector
            .action()
            .and_then(|id| self.bound_routes.get(id))
            .cloned()
    }

    pub(super) fn stop_robot(&mut self) {
        if let Some(hook) = &mut self.stop_hook {
            hook(&mut self.robot);
        }
    }

    pub(super) fn fault_stop_robot(&mut self) {
        if let Some(hook) = &mut self.fault_stop_hook {
            hook(&mut self.robot);
        } else {
            self.stop_robot();
        }
    }

    pub(super) fn mode_changed(&mut self, mode: CompetitionMode) {
        if mode == CompetitionMode::Disabled {
            self.selector.status("Select autonomous route");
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

    pub(super) fn route_failed(&mut self, label: &str, error: E) {
        let _ = (label, &error);
        crate::log_event!(Error, "autonomous", "Route {label:?} stopped ({error})");
        self.selector.status("Autonomous stopped");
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
