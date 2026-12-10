use std::{future::Future, pin::Pin};

use super::{Alliance, OztonCompete};

type RouteHandler<R> =
    for<'a> fn(
        &'a mut R,
        RouteContext,
    ) -> Pin<Box<dyn Future<Output = Result<(), <R as OztonCompete>::Error>> + 'a>>;

/// Competition layout category, independent of the physical perimeter or game.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RouteField {
    Match,
    Skills,
}

/// Selected competition context; skills deliberately has no alliance.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RouteContext {
    pub alliance: Option<Alliance>,
    pub field: RouteField,
}

impl RouteContext {
    /// The stock selector assumes the portable perimeter.
    pub const fn override_field(self) -> ozton_localization::field::OverrideField {
        use ozton_localization::field::OverrideField;
        match self.field {
            RouteField::Match => OverrideField::MATCH_PORTABLE,
            RouteField::Skills => OverrideField::SKILLS_PORTABLE,
        }
    }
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

    #[doc(hidden)]
    pub const fn contextual(
        label: &'static str,
        field: RouteField,
        alliance: Option<Alliance>,
        handler: RouteHandler<R>,
    ) -> Self {
        Self {
            label,
            field: Some(field),
            alliance,
            handler,
            timeout: None,
        }
    }

    /// Bind a registered route to a compatible selector choice.
    pub fn selected(mut self, field: RouteField, alliance: Alliance) -> Option<Self> {
        if self.field.is_some_and(|configured| configured != field)
            || self
                .alliance
                .is_some_and(|configured| field == RouteField::Skills || configured != alliance)
        {
            return None;
        }
        self.field = Some(field);
        self.alliance = (field == RouteField::Match).then_some(alliance);
        Some(self)
    }

    pub fn context(self) -> RouteContext {
        RouteContext {
            field: self.field.unwrap_or(RouteField::Match),
            alliance: if self.field == Some(RouteField::Skills) {
                None
            } else {
                self.alliance
            },
        }
    }

    /// Hard deadline for the entire selected route, including preparation.
    pub const fn with_timeout(mut self, timeout: std::time::Duration) -> Self {
        self.timeout = Some(timeout);
        self
    }

    pub(super) async fn run(self, robot: &mut R) -> Result<(), R::Error> {
        (self.handler)(robot, self.context()).await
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
/// Use `field = RouteField::Match, alliance = any` for a shared contextual route;
/// its handler receives the selected `RouteContext`.
#[macro_export]
macro_rules! route {
    ($label:expr, field = $field:expr, alliance = any, $handler:expr $(, $argument:expr)* $(,)?) => {
        $crate::competition::RobotRoute::contextual($label, $field, None, |robot, context| {
            ::std::boxed::Box::pin(($handler)(robot, context $(, $argument)*))
        })
    };
    ($label:expr, field = $field:expr, alliance = $alliance:expr, $handler:expr $(, $argument:expr)* $(,)?) => {
        $crate::competition::RobotRoute::contextual($label, $field, Some($alliance), |robot, context| {
            ::std::boxed::Box::pin(($handler)(robot, context $(, $argument)*))
        })
    };
    ($label:expr, alliance = $alliance:expr, $handler:expr $(, $argument:expr)* $(,)?) => {
        $crate::competition::RobotRoute::for_alliance($label, $alliance, |robot, _context| {
            ::std::boxed::Box::pin(($handler)(robot, $alliance $(, $argument)*))
        })
    };
    ($label:expr, field = $field:expr, $handler:expr $(,)?) => {
        $crate::competition::RobotRoute::for_field($label, $field, |robot, _context| {
            ::std::boxed::Box::pin(async move {
                $crate::competition::FieldRoutes::prepare_route_field(robot, $field)?;
                ($handler)(robot).await
            })
        })
    };
    ($label:expr, $handler:expr, $argument:expr $(,)?) => {
        $crate::competition::RobotRoute::new($label, |robot, _context| {
            ::std::boxed::Box::pin(($handler)(robot, $argument))
        })
    };
    ($label:expr, $handler:expr $(,)?) => {
        $crate::competition::RobotRoute::new($label, |robot, _context| {
            ::std::boxed::Box::pin(($handler)(robot))
        })
    };
}
