//! Named source roles provide capabilities without exposing numeric indices.
use ozton_math::uom::si::f64::Angle;

use super::{Capture, SourceLayout, TrackingBuildError, TrackingSources, sources::Startup};
use crate::TrackingSource;

/// Named source groups. Each concrete source describes its own measurements.
#[must_use]
pub struct Sources<D = (), H = (), R = (), E = ()> {
    pub(super) drive: D,
    orientation: H,
    ranges: R,
    extra: E,
}

impl Default for Sources {
    fn default() -> Self {
        Self::new()
    }
}

impl Sources {
    pub const fn new() -> Self {
        Self {
            drive: (),
            orientation: (),
            ranges: (),
            extra: (),
        }
    }
}

impl<D, H, R, E> Sources<D, H, R, E> {
    #[cfg(feature = "vex")]
    pub fn with_drive(
        self,
        drive: crate::odometric::DifferentialTracking,
    ) -> Sources<(crate::odometric::DifferentialTracking,), H, R, E> {
        Sources {
            drive: (drive,),
            orientation: self.orientation,
            ranges: self.ranges,
            extra: self.extra,
        }
    }

    pub fn with_orientation<T: TrackingSource>(self, orientation: T) -> Sources<D, (T,), R, E> {
        Sources {
            drive: self.drive,
            orientation: (orientation,),
            ranges: self.ranges,
            extra: self.extra,
        }
    }

    pub fn with_ranges<T: TrackingSources>(self, ranges: T) -> Sources<D, H, T, E> {
        Sources {
            drive: self.drive,
            orientation: self.orientation,
            ranges,
            extra: self.extra,
        }
    }

    pub fn with_extra<T: TrackingSources>(self, extra: T) -> Sources<D, H, R, T> {
        Sources {
            drive: self.drive,
            orientation: self.orientation,
            ranges: self.ranges,
            extra,
        }
    }
}

impl<D, H, R, E> Sources<D, H, R, E>
where
    Self: TrackingSources,
{
    /// Validate the source layout and initialize the installed devices.
    pub async fn build(self) -> Result<super::Tracking<Self>, TrackingBuildError> {
        super::Tracking::new(self).await
    }
}

impl<D: TrackingSources, H: TrackingSources, R: TrackingSources, E: TrackingSources> TrackingSources
    for Sources<D, H, R, E>
{
    const SOURCE_COUNT: usize =
        D::SOURCE_COUNT + E::SOURCE_COUNT + H::SOURCE_COUNT + R::SOURCE_COUNT;
    const DIFFERENTIAL_COUNT: usize = D::DIFFERENTIAL_COUNT
        + E::DIFFERENTIAL_COUNT
        + H::DIFFERENTIAL_COUNT
        + R::DIFFERENTIAL_COUNT;
    const HAS_SELECTED_DRIVE: bool = D::HAS_SELECTED_DRIVE;

    fn heading(&self) -> Option<Angle> {
        self.orientation
            .heading()
            .or_else(|| self.extra.heading())
            .or_else(|| self.ranges.heading())
    }

    fn tilt(&self) -> Option<[Angle; 2]> {
        self.orientation
            .tilt()
            .or_else(|| self.extra.tilt())
            .or_else(|| self.ranges.tilt())
    }

    #[cfg(feature = "vex")]
    fn selected_drive(&self) -> Option<&crate::odometric::DifferentialTracking> {
        self.drive.selected_drive()
    }

    fn describe(&self, layout: &mut SourceLayout) -> Result<(), TrackingBuildError> {
        self.drive.describe(layout)?;
        self.extra.describe(layout)?;
        self.orientation.describe(layout)?;
        self.ranges.describe(layout)
    }

    #[cfg(feature = "vex")]
    fn diagnostic_imu(&self) -> Option<&crate::inertial::InertialSensorTracking> {
        self.orientation
            .diagnostic_imu()
            .or_else(|| self.extra.diagnostic_imu())
            .or_else(|| self.ranges.diagnostic_imu())
    }

    fn initialization(&mut self) -> Vec<Startup<'_>> {
        let mut all = self.drive.initialization();
        all.extend(self.extra.initialization());
        all.extend(self.orientation.initialization());
        all.extend(self.ranges.initialization());
        all
    }

    fn capture(&mut self, capture: &mut Capture<'_>) {
        self.drive.capture(capture);
        self.extra.capture(capture);
        self.orientation.capture(capture);
        self.ranges.capture(capture);
    }
}
