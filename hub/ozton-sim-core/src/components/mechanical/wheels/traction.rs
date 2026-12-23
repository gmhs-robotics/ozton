//! A continuous tread resists lateral movement directly at the contact patch.
use super::WheelSize;
use crate::WheelSurfaceKind::Traction;

pub const SIZES: &[WheelSize] = &[
    WheelSize::new("276-8098", Traction, 2.75, 44.),
    WheelSize::new("276-7771", Traction, 3.25, 58.),
    WheelSize::new("276-8103", Traction, 4., 74.),
    WheelSize::new("276-1496", Traction, 2.75, 50.),
    WheelSize::new("276-1497", Traction, 4., 90.),
];
