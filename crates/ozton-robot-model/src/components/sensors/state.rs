use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, Default)]
pub struct DistanceSensorState {
    pub port: u8,
    pub distance_mm: u32,
    pub confidence: u32,
    pub object_size: i32,
    pub status: u32,
    pub timestamp_ms: u32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ImuSensorState {
    pub port: u8,
    pub heading_zero_rad: f64,
    pub sampled_heading_rad: f64,
    pub calib_until_ms: u32,
    pub ready_timestamp_ms: u32,
    pub pitch_rad: f64,
    pub roll_rad: f64,
    pub gyro_dps: [f64; 3],
    pub accel_g: [f64; 3],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RotationSensorState {
    pub port: u8,
    pub position_cdeg: i32,
    pub velocity_cdeg_s: i32,
    pub offset_cdeg: f64,
    pub reverse: bool,
    pub timestamp_ms: u32,
}

#[derive(Clone, Debug, Default)]
pub struct SensorSnapshot {
    pub encoders: BTreeMap<u8, crate::motor::encoder::EncoderSample>,
    pub imus: BTreeMap<u8, ImuSensorState>,
    pub distances: BTreeMap<u8, DistanceSensorState>,
    pub rotations: BTreeMap<u8, RotationSensorState>,
}
