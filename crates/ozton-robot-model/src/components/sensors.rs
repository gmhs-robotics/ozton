pub mod distance;
pub mod imu;
pub mod rotation;

pub mod state;

pub struct Mount<'a> {
    pub spec: &'a crate::SensorSpec,
    pub joints: &'a [state::JointStateSnapshot],
    pub heading: f64,
    pub snapshot: &'a mut state::SensorSnapshot,
    pub rng: crate::SimRng,
    pub stagger: &'a mut u32,
}

fn nonnegative(value: f64) -> bool {
    value.is_finite() && value >= 0.
}
