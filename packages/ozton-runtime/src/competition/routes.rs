use std::{future::Future, pin::Pin};

use super::{Alliance, OztonCompete};

type RouteHandler<R> =
    for<'a> fn(
        &'a mut R,
    ) -> Pin<Box<dyn Future<Output = Result<(), <R as OztonCompete>::Error>> + 'a>>;

/// Competition layout category, independent of the physical perimeter or game.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RouteField {
    Match,
    Skills,
}

/// Robots with field-bound routes must install the selected layout before
/// executing the route. An error prevents the route callback from running.
pub trait FieldRoutes: OztonCompete {
    fn prepare_route_field(&mut self, field: RouteField) -> Result<(), Self::Error>;
}

/// A named async routine registered with `route!` and run by Ozton.
pub struct RobotRoute<R: OztonCompete> {
    pub label: &'static str,
    pub field: Option<RouteField>,
    pub alliance: Option<Alliance>,
    handler: RouteHandler<R>,
    pub(super) timeout: Option<std::time::Duration>,
}

impl<R: OztonCompete> RobotRoute<R> {
    #[doc(hidden)]
    pub const fn new(label: &'static str, handler: RouteHandler<R>) -> Self {
        Self {
            label,
            field: None,
            alliance: None,
            handler,
            timeout: None,
        }
    }

    #[doc(hidden)]
    pub const fn for_field(
        label: &'static str,
        field: RouteField,
        handler: RouteHandler<R>,
    ) -> Self {
        Self {
            label,
            field: Some(field),
            alliance: None,
            handler,
            timeout: None,
        }
    }

    #[doc(hidden)]
    pub const fn for_alliance(
        label: &'static str,
        alliance: Alliance,
        handler: RouteHandler<R>,
    ) -> Self {
        Self {
            label,
            field: None,
            alliance: Some(alliance),
            handler,
            timeout: None,
        }
    }

    /// Hard deadline for the entire selected route, including preparation.
    pub const fn with_timeout(mut self, timeout: std::time::Duration) -> Self {
        self.timeout = Some(timeout);
        self
    }

    pub(super) async fn run(self, robot: &mut R) -> Result<(), R::Error> {
        (self.handler)(robot).await
    }
}

impl<R: OztonCompete> Copy for RobotRoute<R> {}

impl<R: OztonCompete> Clone for RobotRoute<R> {
    fn clone(&self) -> Self {
        *self
    }
}

/// Register an async function, method, or closure, such as `route!("Skills", Self::skills)`.
/// The handler takes `&mut R` and returns `Result<(), R::Error>`.
/// An optional `alliance = Alliance::Red` passes that alliance to the handler
/// immediately after the robot argument, before any additional arguments.
#[macro_export]
macro_rules! route {
    ($label:expr, alliance = $alliance:expr, $handler:expr $(, $argument:expr)* $(,)?) => {
        $crate::competition::RobotRoute::for_alliance($label, $alliance, |robot| {
            ::std::boxed::Box::pin(($handler)(robot, $alliance $(, $argument)*))
        })
    };
    ($label:expr, field = $field:expr, $handler:expr $(,)?) => {
        $crate::competition::RobotRoute::for_field($label, $field, |robot| {
            ::std::boxed::Box::pin(async move {
                $crate::competition::FieldRoutes::prepare_route_field(robot, $field)?;
                ($handler)(robot).await
            })
        })
    };
    ($label:expr, $handler:expr, $argument:expr $(,)?) => {
        $crate::competition::RobotRoute::new($label, |robot| {
            ::std::boxed::Box::pin(($handler)(robot, $argument))
        })
    };
    ($label:expr, $handler:expr $(,)?) => {
        $crate::competition::RobotRoute::new($label, |robot| {
            ::std::boxed::Box::pin(($handler)(robot))
        })
    };
}
