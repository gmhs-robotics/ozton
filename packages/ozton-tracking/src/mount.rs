//! Installation coordinates measured from the chassis center of rotation.
pub use ozton_math::units::Vec3;
#[doc(hidden)]
pub use ozton_math::uom;
use ozton_math::{geometry::DVec2, path::clearance::Footprint};
use uom::si::f64::{Angle, Length};

/// A hardware device paired with its surveyed `(position, yaw)` mount in robot coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mounted<D> {
    pub device: D,
    pub mount: (Vec3<Length>, Angle),
}

impl<D> Mounted<D> {
    pub const fn new(device: D, mount: (Vec3<Length>, Angle)) -> Self {
        Self { device, mount }
    }

    pub fn into_parts(self) -> (D, (Vec3<Length>, Angle)) {
        (self.device, self.mount)
    }
}

impl<D> core::ops::Deref for Mounted<D> {
    type Target = D;

    fn deref(&self) -> &Self::Target {
        &self.device
    }
}

impl<D> core::ops::DerefMut for Mounted<D> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.device
    }
}
/// A chassis direction used to label a horizontal measurement axis.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MountDirection {
    Right,
    Forward,
    Left,
    Backward,
}

impl MountDirection {
    const fn right_forward(self) -> (f64, f64) {
        match self {
            Self::Right => (1.0, 0.0),
            Self::Forward => (0.0, 1.0),
            Self::Left => (-1.0, 0.0),
            Self::Backward => (0.0, -1.0),
        }
    }
}

/// The positive X and Y directions of an installation survey.
///
/// Both axes start at The Origin. Z always points up. Use this to enter mount
/// measurements in the survey's axes and convert them to robot coordinates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct MountAxes {
    x: MountDirection,
    y: MountDirection,
}

impl MountAxes {
    /// Survey convention with X right and Y forward.
    pub const RIGHT_FORWARD: Self = Self::new(MountDirection::Right, MountDirection::Forward);

    /// Sets the positive measurement directions.
    ///
    /// # Panics
    ///
    /// Panics unless X and Y are perpendicular.
    pub const fn new(x: MountDirection, y: MountDirection) -> Self {
        let (x_right, x_forward) = x.right_forward();
        let (y_right, y_forward) = y.right_forward();
        assert!(x_right * y_right + x_forward * y_forward == 0.0);
        Self { x, y }
    }

    /// Converts survey lengths from The Origin to right/forward/up robot coordinates.
    pub const fn point(self, survey: Vec3<Length>) -> Vec3<Length> {
        let (x_right, x_forward) = self.x.right_forward();
        let (y_right, y_forward) = self.y.right_forward();
        Vec3 {
            right: ozton_math::qty!((survey.right.value * x_right + survey.forward.value * y_right) m),
            forward: ozton_math::qty!((survey.right.value * x_forward + survey.forward.value * y_forward) m),
            up: survey.up,
        }
    }
}

/// A fixed translation from surveyed right/forward/up CAD coordinates to
/// the robot's local origin. Configure once, before building tracking or
/// localization. A differential drivetrain's origin should lie on its
/// effective axle, midway between the left and right rolling centerlines.
///
/// Mount bearings and field coordinates are unchanged by this translation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MountFrame {
    origin: Vec3<Length>,
}

impl Default for MountFrame {
    fn default() -> Self {
        Self::new()
    }
}

impl MountFrame {
    pub const fn new() -> Self {
        Self {
            origin: ozton_math::position_xyz!(0 m, 0 m, 0 m),
        }
    }

    /// The position of the new origin in the original survey.
    #[must_use]
    pub const fn with_origin(mut self, origin: Vec3<Length>) -> Self {
        self.origin = origin;
        self
    }

    pub const fn origin(self) -> Vec3<Length> {
        self.origin
    }

    /// Convert a surveyed point (sensor, center of mass, etc.) to local coordinates.
    pub const fn point(self, position: Vec3<Length>) -> Vec3<Length> {
        Vec3::new(
            ozton_math::qty!((position.right.value - self.origin.right.value) m),
            ozton_math::qty!((position.forward.value - self.origin.forward.value) m),
            ozton_math::qty!((position.up.value - self.origin.up.value) m),
        )
    }

    /// Convert a surveyed sensor mount without changing its bearing.
    pub const fn mount(self, (position, bearing): (Vec3<Length>, Angle)) -> (Vec3<Length>, Angle) {
        (self.point(position), bearing)
    }

    /// Rebase the physical footprint from the same survey. Field-bounded
    /// motion requires the local origin to remain on the floor.
    pub fn footprint(self, footprint: Footprint) -> Option<Footprint> {
        if !self.origin.is_finite() || self.origin.up.value != 0.0 {
            return None;
        }
        footprint.with_reference_offset(DVec2::new(
            self.origin.right.value,
            self.origin.forward.value,
        ))
    }
}

/// Estimate the longitudinal effective pivot in the same coordinate frame
/// as a sideways tracker, using signed rightward travel and unwrapped CCW yaw.
/// Use a substantial isolated turn in both directions; this estimates an
/// effective kinematic parameter, not the physical wheel mounting point.
pub fn estimate_forward_pivot(
    tracker_forward: Length,
    travel: Length,
    yaw: Angle,
) -> Option<Length> {
    if !tracker_forward.value.is_finite()
        || !travel.value.is_finite()
        || !yaw.value.is_finite()
        || yaw.value.abs() < 1e-6
    {
        return None;
    }
    let pivot = tracker_forward.value + travel.value / yaw.value;
    pivot.is_finite().then(|| ozton_math::qty!((pivot) m))
}
