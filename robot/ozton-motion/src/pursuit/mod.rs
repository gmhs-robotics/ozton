//! Profiled path tracking.

pub mod profiled;
mod unicycle {
    //! Prepare the selected guidance law once, before the chain starts.

    use std::time::Duration;

    use ozton_math::{
        following::{LqrSchedule, LtvLqr, Ramsete},
        path::Path,
        qty,
    };

    use crate::{PathConfig, PathGuidance};

    pub(crate) enum Guidance {
        PurePursuit,
        Ramsete(Ramsete),
        Lqr(LqrSchedule),
    }

    impl Guidance {
        pub(crate) fn prepare(
            path: &Path,
            config: PathConfig,
            period: Duration,
            reverse: bool,
        ) -> Option<Self> {
            let scale = config.reference_speed_scale;
            if !(0.1..=1.0).contains(&scale) || !config.lookahead.valid() {
                return None;
            }
            match config.guidance {
                PathGuidance::PurePursuit => Some(Self::PurePursuit),
                PathGuidance::Ramsete { b, zeta } => Ramsete::new(b, zeta).map(Self::Ramsete),
                PathGuidance::Lqr { state, input } => LtvLqr::new(state, input)?
                    .prepare(path.end().time / scale, period.as_secs_f64(), |t| {
                        let sample = path.at_time(qty!((t * scale) s));
                        let v = if reverse { -sample.speed } else { sample.speed };
                        [v * scale, sample.speed * sample.curvature * scale]
                    })
                    .map(Self::Lqr),
            }
        }
    }
}

pub(crate) use unicycle::Guidance;
