//! Inline heterogeneous sampling. A calibrated drive must be the first tuple element.
use ozton_math::uom::si::f64::Angle;

use super::{Capture, SourceLayout, TrackingSources, sources::Startup};
use crate::TrackingSource;

macro_rules! tracking_tuples {
    ($first:ident:0 $(, $name:ident:$index:tt)*) => {
        impl<$first: TrackingSource, $($name: TrackingSource),*> TrackingSources for ($first, $($name,)*) {
            const SOURCE_COUNT: usize = [stringify!($first), $(stringify!($name)),*].len();
            const HAS_SELECTED_DRIVE: bool = $first::DIFFERENTIAL_ENCODERS;
            const DIFFERENTIAL_COUNT: usize = $first::DIFFERENTIAL_ENCODERS as usize $(+ $name::DIFFERENTIAL_ENCODERS as usize)*;

            #[cfg(feature = "vex")]
            fn selected_drive(&self) -> Option<&crate::odometric::DifferentialTracking> {
                self.0.drive_source()
            }

            fn heading(&self) -> Option<Angle> {
                TrackingSource::heading(&self.0)$(.or_else(|| TrackingSource::heading(&self.$index)))*
            }

            fn tilt(&self) -> Option<[Angle; 2]> {
                TrackingSource::tilt(&self.0)$(.or_else(|| TrackingSource::tilt(&self.$index)))*
            }

            fn describe(&self, layout: &mut SourceLayout) -> Result<(), super::TrackingBuildError> {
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

macro_rules! drive_tuples {
    ($($name:ident),+) => {
        #[cfg(feature = "vex")]
        impl<$($name: TrackingSource),+> crate::HasDriveWheels
            for super::Tracking<(crate::odometric::DifferentialTracking, $($name,)+)>
        {
            fn calibrated_drive(&self) -> &crate::odometric::DifferentialTracking {
                &self.sources.0
            }

            fn calibrated_drive_mut(&mut self) -> &mut crate::odometric::DifferentialTracking {
                &mut self.sources.0
            }
        }
    };
}

#[cfg(feature = "vex")]
impl crate::HasDriveWheels for super::Tracking<(crate::odometric::DifferentialTracking,)> {
    fn calibrated_drive(&self) -> &crate::odometric::DifferentialTracking {
        &self.sources.0
    }

    fn calibrated_drive_mut(&mut self) -> &mut crate::odometric::DifferentialTracking {
        &mut self.sources.0
    }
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
drive_tuples!(B);
drive_tuples!(B, C);
drive_tuples!(B, C, D);
drive_tuples!(B, C, D, E);
drive_tuples!(B, C, D, E, F);
drive_tuples!(B, C, D, E, F, G);
drive_tuples!(B, C, D, E, F, G, H);
drive_tuples!(B, C, D, E, F, G, H, I);
drive_tuples!(B, C, D, E, F, G, H, I, J);
drive_tuples!(B, C, D, E, F, G, H, I, J, K);
drive_tuples!(B, C, D, E, F, G, H, I, J, K, L);
