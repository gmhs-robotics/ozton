//! Vexide angular sensor adapter.

use ozton_math::uom::si::{
    angular_velocity::degree_per_second,
    f64::{Angle, AngularVelocity},
};
use vex_sdk::{vexDeviceAbsEncVelocityGet, vexDeviceGetByIndex};
use vexide::{
    adi::encoder::AdiEncoder,
    math::{Angle as VexAngle, Direction},
    smart::{PortError, SmartDevice, motor::Motor, rotation::RotationSensor},
};

use super::{ReadPosition, SetPosition};

macro_rules! angular_position {
    ($device:ty) => {
        impl ReadPosition for $device {
            type Error = PortError;

            fn position(&self) -> Result<Angle, Self::Error> {
                <$device>::position(self)
                    .map(|position| ozton_math::qty!((position.as_radians()) rad))
            }
        }

        impl SetPosition for $device {
            fn set_position(&mut self, position: Angle) -> Result<(), Self::Error> {
                <$device>::set_position(self, VexAngle::from_radians(position.value))
            }
        }
    };
}

angular_position!(Motor);
angular_position!(RotationSensor);

impl<const TPR: u32> ReadPosition for AdiEncoder<TPR> {
    type Error = PortError;

    fn position(&self) -> Result<Angle, Self::Error> {
        AdiEncoder::position(self).map(|position| ozton_math::qty!((position.as_radians()) rad))
    }
}

/// Rotation shaft speed in the same direction as the configured position.
/// VEXos reports whole degrees/s, while vexide-devices 0.9.0-beta.1
/// divides this reading by 100 as if it were a position counter.
pub fn rotation_velocity(sensor: &RotationSensor) -> Result<AngularVelocity, PortError> {
    sensor.validate_port()?;
    let port = sensor.port_number();
    // SAFETY: the owned, validated Smart Port has a one-based V5 port number.
    let device = unsafe { vexDeviceGetByIndex(u32::from(port - 1)) };
    if device.is_null() {
        return Err(PortError::Disconnected { port });
    }
    // SAFETY: the handle is non-null and was validated as a rotation sensor.
    let raw = unsafe { vexDeviceAbsEncVelocityGet(device) };
    Ok(shaft_speed(raw, sensor.direction()))
}

fn shaft_speed(raw: i32, direction: Direction) -> AngularVelocity {
    let speed = AngularVelocity::new::<degree_per_second>(f64::from(raw));
    match direction {
        Direction::Forward => speed,
        Direction::Reverse => -speed,
    }
}

#[test]
fn reversed_speed_matches_signed_encoder_travel() {
    // A raw -900 deg/s sample on port 9 corresponds to +18° over 20 ms.
    let rate = shaft_speed(-900, Direction::Reverse);
    assert!((rate.value * 0.020 - 18_f64.to_radians()).abs() < 1e-12);
    assert_eq!(rate, shaft_speed(900, Direction::Forward));
}
