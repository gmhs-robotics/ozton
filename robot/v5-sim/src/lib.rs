//! Optional observations for a V5 simulator. No executor, control, or estimator dependencies.
//! All calls are inert on the Brain and in ordinary builds.
#![no_std]

/// Field coordinates in metres. Zero faces forward and positive turns left.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Pose {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
}

#[doc(hidden)]
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Observation {
    pub kind: u32,
    pub pose: Pose,
    pub path: u64,
    pub index: u64,
}
impl Observation {
    #[inline]
    fn emit(self) {
        #[cfg(v5_sim_host)]
        {
            unsafe extern "C" {
                fn v5_sim_report_v1(observation: Observation);
            }
            // SAFETY: the host SDK exports this versioned ABI with the same by-value C layout.
            unsafe { v5_sim_report_v1(self) }
        }
    }
}

/// Report the onboard estimate. Ground truth remains private to the simulator.
#[inline]
pub fn report_pose(pose: Pose) {
    Observation {
        kind: 1,
        pose,
        ..Default::default()
    }
    .emit();
}

/// Emit successive field-space points on an intended path. Give each path a fresh ID.
#[inline]
pub fn path_sample(path: u64, index: u64, pose: Pose) {
    Observation {
        kind: 2,
        path,
        index,
        pose,
    }
    .emit();
}

/// Require an explicit completion event for standalone autonomous runs.
#[inline]
pub fn expect_route() {
    Observation {
        kind: 3,
        ..Default::default()
    }
    .emit();
}

/// Mark a successful return from the autonomous routine. Physical goals are evaluated separately.
#[inline]
pub fn route_completed() {
    Observation {
        kind: 4,
        ..Default::default()
    }
    .emit();
}
