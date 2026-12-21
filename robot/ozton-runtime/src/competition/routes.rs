//! Uniform robot operations (`Route` and `driver`) and `RunContext`.
use std::{future::Future, pin::Pin, rc::Rc};

use ozton_field::{Alliance, FieldTransform, Perimeter, Setup, Side};
use vexide::competition::CompetitionMode;

/// Competition context passed uniformly to both autonomous routes and driver control.
#[derive(Clone, Copy, Debug)]
pub struct RunContext {
    pub alliance: Alliance,
    pub side: Side,
    pub setup: Setup,
    pub perimeter: Perimeter,
    pub mirror: FieldTransform,
    pub mode: CompetitionMode,
}

impl Default for RunContext {
    fn default() -> Self {
        Self {
            alliance: Alliance::Blue,
            side: Side::Right,
            setup: Setup::Match,
            perimeter: Perimeter::Portable,
            mirror: FieldTransform::Identity,
            mode: CompetitionMode::Disabled,
        }
    }
}

impl RunContext {
    #[cfg(feature = "override")]
    pub const fn override_field(self) -> ozton_field::override_game::OverrideField {
        ozton_field::override_game::OverrideField::new(self.perimeter, self.setup)
    }
}

/// Async robot operation signature shared by `driver` and autonomous `Route`s:
/// `async fn(&mut Robot, RunContext) -> Result<(), E>`.
pub trait AsyncRobotCall<'a, R, E> {
    type Fut: Future<Output = Result<(), E>> + 'a;
    fn call(self, robot: &'a mut R, ctx: RunContext) -> Self::Fut;
}

impl<'a, R: 'a, E, F, Fut> AsyncRobotCall<'a, R, E> for F
where
    F: FnOnce(&'a mut R, RunContext) -> Fut,
    Fut: Future<Output = Result<(), E>> + 'a,
{
    type Fut = Fut;
    fn call(self, robot: &'a mut R, ctx: RunContext) -> Fut {
        self(robot, ctx)
    }
}

pub(crate) type OpFn<R, E> =
    Rc<dyn for<'a> Fn(&'a mut R, RunContext) -> Pin<Box<dyn Future<Output = Result<(), E>> + 'a>>>;

pub(crate) type MirrorFn = fn(Alliance, Side, Alliance, Side) -> FieldTransform;

/// Named autonomous routine registered inline on [`crate::Runtime`].
pub struct Route<R, E = crate::control_error::ControlError> {
    pub label: &'static str,
    setup: Option<Setup>,
    perimeter: Perimeter,
    only_alliance: Option<Alliance>,
    only_side: Option<Side>,
    starts: Option<&'static [(Alliance, Side)]>,
    base_alliance: Alliance,
    base_side: Side,
    mirror: Option<MirrorFn>,
    op: OpFn<R, E>,
}

impl<R: 'static, E: 'static> Route<R, E> {
    /// Register an autonomous method (`Route::new("Match Opening", Self::route_match)`).
    pub fn new<F>(label: &'static str, op: F) -> Self
    where
        F: Copy + 'static + for<'a> AsyncRobotCall<'a, R, E>,
    {
        Self {
            label,
            setup: None,
            perimeter: Perimeter::Portable,
            only_alliance: None,
            only_side: None,
            starts: None,
            base_alliance: Alliance::Blue,
            base_side: Side::Right,
            mirror: None,
            op: Rc::new(move |robot, ctx| Box::pin(op.call(robot, ctx))),
        }
    }

    #[must_use]
    pub const fn setup(mut self, setup: Setup) -> Self {
        self.setup = Some(setup);
        self
    }

    #[must_use]
    pub const fn perimeter(mut self, perimeter: Perimeter) -> Self {
        self.perimeter = perimeter;
        self
    }

    /// Restrict this route to a single alliance (disables mirroring across alliances).
    #[must_use]
    pub const fn alliance(mut self, alliance: Alliance) -> Self {
        self.only_alliance = Some(alliance);
        self.base_alliance = alliance;
        self
    }

    /// Restrict this route to a single side (disables mirroring across sides).
    #[must_use]
    pub const fn side(mut self, side: Side) -> Self {
        self.only_side = Some(side);
        self.base_side = side;
        self
    }

    /// Restrict the route to the specified alliance/side combinations.
    #[must_use]
    pub const fn starts(mut self, starts: &'static [(Alliance, Side)]) -> Self {
        self.starts = Some(starts);
        self
    }

    /// Declare the `(alliance, side)` this route was authored for so mirroring can
    /// transform it onto any other alliance or side selected on the Brain UI.
    #[must_use]
    pub const fn base(mut self, alliance: Alliance, side: Side) -> Self {
        self.base_alliance = alliance;
        self.base_side = side;
        self
    }

    /// Mirror this route using a custom `(base_alliance, base_side, target_alliance, target_side)` transform.
    #[must_use]
    pub const fn mirror_with(mut self, f: MirrorFn) -> Self {
        self.mirror = Some(f);
        self
    }

    /// Mirror this route using the canonical 2026-2027 Override field symmetry
    /// (`Rotate180` across Red/Blue, `ReflectDiagonal` across Left/Right).
    #[cfg(feature = "override")]
    #[must_use]
    pub const fn mirror_override(mut self) -> Self {
        self.mirror = Some(ozton_field::override_game::OverrideField::transform);
        self
    }

    pub(crate) fn select(
        &self,
        setup: Setup,
        alliance: Alliance,
        side: Side,
    ) -> Option<BoundRoute<R, E>> {
        if self.setup.is_some_and(|s| s != setup) {
            return None;
        }
        if setup == Setup::Match && self.only_alliance.is_some_and(|a| a != alliance) {
            return None;
        }
        if self.only_side.is_some_and(|s| s != side) {
            return None;
        }
        if self
            .starts
            .is_some_and(|starts| !starts.contains(&(alliance, side)))
        {
            return None;
        }
        let mirror = self.mirror.map_or(FieldTransform::Identity, |f| {
            f(self.base_alliance, self.base_side, alliance, side)
        });
        Some(BoundRoute {
            label: self.label,
            op: Rc::clone(&self.op),
            context: RunContext {
                alliance,
                side,
                setup,
                perimeter: self.perimeter,
                mirror,
                mode: CompetitionMode::Autonomous,
            },
        })
    }
}

pub struct BoundRoute<R, E> {
    pub label: &'static str,
    pub context: RunContext,
    op: OpFn<R, E>,
}

impl<R, E> Clone for BoundRoute<R, E> {
    fn clone(&self) -> Self {
        Self {
            label: self.label,
            context: self.context,
            op: Rc::clone(&self.op),
        }
    }
}

impl<R, E> BoundRoute<R, E> {
    pub(crate) async fn run(&self, robot: &mut R) -> Result<(), E> {
        (self.op)(robot, self.context).await
    }
}
