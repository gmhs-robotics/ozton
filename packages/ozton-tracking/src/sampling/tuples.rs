//! Inline heterogeneous tuple sampling in any element order.
use ozton_math::uom::si::f64::Angle;

use super::{Capture, SourceLayout, TrackingSources, sources::Startup};
use crate::TrackingSource;

macro_rules! tracking_tuples {
    ($first:ident:0 $(, $name:ident:$index:tt)*) => {
        impl<$first: TrackingSource, $($name: TrackingSource),*> TrackingSources for ($first, $($name,)*) {
            const SOURCE_COUNT: usize = [stringify!($first), $(stringify!($name)),*].len();
            const DIFFERENTIAL_COUNT: usize = $first::DIFFERENTIAL_ENCODERS as usize $(+ $name::DIFFERENTIAL_ENCODERS as usize)*;
            const HAS_SELECTED_DRIVE: bool = Self::DIFFERENTIAL_COUNT == 1;

            #[cfg(feature = "vex")]
            fn selected_drive(&self) -> Option<&crate::odometric::DifferentialTracking> {
                self.0.drive_source()$(.or_else(|| self.$index.drive_source()))*
            }

            #[cfg(feature = "vex")]
            fn selected_drive_mut(&mut self) -> Option<&mut crate::odometric::DifferentialTracking> {
                if let Some(drive) = self.0.drive_source_mut() {
                    return Some(drive);
                }
                $(
                    if let Some(drive) = self.$index.drive_source_mut() {
                        return Some(drive);
                    }
                )*
                None
            }

            fn heading(&self) -> Option<Angle> {
                TrackingSource::heading(&self.0)$(.or_else(|| TrackingSource::heading(&self.$index)))*
            }

            fn tilt(&self) -> Option<[Angle; 2]> {
                TrackingSource::tilt(&self.0)$(.or_else(|| TrackingSource::tilt(&self.$index)))*
            }

            fn describe(&self, layout: &mut SourceLayout) -> Result<(), super::TrackingError> {
                layout.register(&self.0)?;
                $(layout.register(&self.$index)?;)*
                Ok(())
            }

            #[cfg(feature = "vex")]
            fn diagnostic_imu(&self) -> Option<&crate::inertial::InertialSensorTracking> {
                self.0.inertial()$(.or_else(|| self.$index.inertial()))*
            }

            fn initialization(&mut self) -> Vec<Startup<'_>> {
                [self.0.initialize(), $(self.$index.initialize()),*].into_iter().flatten().collect()
            }

            fn capture(&mut self, capture: &mut Capture<'_>) {
                capture.sample(&mut self.0);
                $(capture.sample(&mut self.$index);)*
            }
        }
    };
}

tracking_tuples!(A:0);
tracking_tuples!(A:0, B:1);
tracking_tuples!(A:0, B:1, C:2);
tracking_tuples!(A:0, B:1, C:2, D:3);
tracking_tuples!(A:0, B:1, C:2, D:3, E:4);
tracking_tuples!(A:0, B:1, C:2, D:3, E:4, F:5);
tracking_tuples!(A:0, B:1, C:2, D:3, E:4, F:5, G:6);
tracking_tuples!(A:0, B:1, C:2, D:3, E:4, F:5, G:6, H:7);
tracking_tuples!(A:0, B:1, C:2, D:3, E:4, F:5, G:6, H:7, I:8);
tracking_tuples!(A:0, B:1, C:2, D:3, E:4, F:5, G:6, H:7, I:8, J:9);
tracking_tuples!(A:0, B:1, C:2, D:3, E:4, F:5, G:6, H:7, I:8, J:9, K:10);
tracking_tuples!(A:0, B:1, C:2, D:3, E:4, F:5, G:6, H:7, I:8, J:9, K:10, L:11);
