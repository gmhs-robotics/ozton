//! Two sides of motors driven by normalized voltage.
use std::{cell::RefCell, rc::Rc};

use glam::DVec2;
use ozton_math::uom::si::f64::{Length, Velocity};
use ozton_tracking::odometric::{
    DifferentialTracking, DriveConfigError, SharedMotors, WheelGearing, Wheels, positive,
    register_motor_group,
};
use vexide::{
    prelude::Motor,
    smart::{PortError, SmartDevice, motor::MotorType},
};

use super::{
    Balancing, ChassisCommand, ChassisFault, Drive, MotionGeometry, UnboundedMotion, arcade_mix,
    command::apply_effort,
};
use crate::{
    BrakeMode, BrakeMotors, Footprint, HasBraking, MotorAddress, MotorGroups, WheelActuation,
    WheelCommand, WheelSpeedError,
};

/// Motors on a side receive the same fraction of their rated voltage.
pub struct Differential<G = ()> {
    sides: [SharedMotors; 2],
    geometry: G,
    calibration: Option<(Length, Wheels)>,
    motor_balance: bool,
}

impl Differential {
    pub fn new<const LEFT: usize, const RIGHT: usize>(
        left: [Motor; LEFT],
        right: [Motor; RIGHT],
    ) -> Self {
        Self::from_shared(Rc::new(RefCell::new(left)), Rc::new(RefCell::new(right)))
    }

    pub fn from_shared<const LEFT: usize, const RIGHT: usize>(
        left: Rc<RefCell<[Motor; LEFT]>>,
        right: Rc<RefCell<[Motor; RIGHT]>>,
    ) -> Self {
        let sides: [SharedMotors; 2] = [left, right];
        for group in &sides {
            register_motor_group(group);
        }
        Self {
            sides,
            geometry: (),
            calibration: None,
            motor_balance: false,
        }
    }
}

impl<G> Differential<G> {
    /// Balance available motor capacity before applying normalized effort.
    pub fn with_motor_balance(mut self, enabled: bool) -> Self {
        self.motor_balance = enabled;
        self
    }

    /// Calibrate actuation once, independently of the chosen localization sources.
    pub fn with_wheel_calibration(
        mut self,
        track_width: Length,
        diameter: Length,
        gearing: [&[WheelGearing]; 2],
    ) -> Result<Self, DriveConfigError> {
        positive(track_width.value, DriveConfigError::TrackWidth)?;
        let wheels = Wheels::geared(diameter, &self.sides, &gearing)?;
        self.calibration = Some((track_width, wheels));
        Ok(self)
    }

    /// A tracking source observing these motors with the same physical calibration.
    /// Its encoder integration state is independent of actuation.
    pub fn encoder_source(&self) -> Result<DifferentialTracking, DriveConfigError> {
        let (width, wheels) = self
            .calibration
            .as_ref()
            .ok_or(DriveConfigError::TrackWidth)?;
        DifferentialTracking::with_wheels(self.sides.clone(), *width, wheels.fresh())
    }

    pub fn track_width(&self) -> Option<Length> {
        self.calibration.as_ref().map(|(width, _)| *width)
    }

    pub fn wheel_diameter(&self) -> Option<Length> {
        self.calibration
            .as_ref()
            .map(|(_, wheels)| wheels.diameter())
    }

    pub fn drive_wheel_speeds(&mut self, speeds: [Velocity; 2]) -> Result<(), WheelSpeedError> {
        self.drive_wheel_commands(speeds.map(WheelCommand::Velocity))
    }

    pub fn shared_motors(&self) -> &[SharedMotors; 2] {
        &self.sides
    }

    /// Configure the physical chassis footprint for field-bounded motion.
    pub fn with_footprint(self, footprint: Footprint) -> Differential<Footprint> {
        Differential {
            sides: self.sides,
            geometry: footprint,
            calibration: self.calibration,
            motor_balance: self.motor_balance,
        }
    }

    /// Explicitly opt into pose motion without a field clearance envelope.
    pub fn with_unbounded_motion(self) -> Differential<UnboundedMotion> {
        Differential {
            sides: self.sides,
            geometry: UnboundedMotion,
            calibration: self.calibration,
            motor_balance: self.motor_balance,
        }
    }
}

impl<G: MotionGeometry> MotionGeometry for Differential<G> {
    fn footprint(&self) -> Option<Footprint> {
        self.geometry.footprint()
    }
}

impl<G> MotorGroups for Differential<G> {
    type WheelSpeeds = [ozton_math::uom::si::f64::Velocity; 2];
    type WheelVoltages = [ozton_math::uom::si::f64::ElectricPotential; 2];

    fn motor_groups(&self) -> &[SharedMotors] {
        &self.sides
    }

    fn motor_groups_mut(&mut self) -> &mut [SharedMotors] {
        &mut self.sides
    }
}

impl<G> Drive for Differential<G> {
    type Error = PortError;

    fn drive_vector(&mut self, vector: DVec2, turn: f64) -> Result<(), PortError> {
        let mut outputs = arcade_mix(vector.y, turn);
        let balanced = if self.motor_balance {
            self.balance(&mut outputs)
        } else {
            Ok(())
        };
        crate::normalized_voltage(&mut self.sides, outputs).and(balanced)
    }

    fn apply_command(&mut self, command: ChassisCommand) -> Result<(), ChassisFault<PortError>> {
        let result = match command {
            ChassisCommand::Effort { translation, yaw } => {
                return apply_effort(self, translation, yaw);
            }
            ChassisCommand::Brake(mode) => {
                return self.apply_brake(mode).map_err(ChassisFault::Device);
            }
            ChassisCommand::Wheels(commands) => self.drive_wheel_commands(commands),
            ChassisCommand::Velocity {
                lateral,
                forward,
                yaw,
            } => {
                if !lateral.value.is_finite()
                    || !forward.value.is_finite()
                    || !yaw.value.is_finite()
                {
                    return Err(ChassisFault::InvalidCommand);
                }
                if lateral.value != 0.0 {
                    return Err(ChassisFault::Unsupported);
                }
                let width = self.track_width().ok_or(ChassisFault::InvalidCommand)?;
                self.drive_wheel_speeds(ozton_math::geometry::wheel_speeds(forward, yaw, width))
            }
        };
        result.map_err(|error| match error {
            WheelSpeedError::InvalidCommand => ChassisFault::InvalidCommand,
            WheelSpeedError::Port(error) => ChassisFault::Device(error),
        })
    }
}

impl<G> HasBraking for Differential<G> {
    type BrakeError = PortError;

    fn apply_brake(&mut self, mode: BrakeMode) -> Result<(), Self::BrakeError> {
        self.brake_motors(|_| Some(mode))
    }
}

impl<G> BrakeMotors for Differential<G> {
    fn brake_motors(
        &mut self,
        select: impl FnMut(MotorAddress) -> Option<BrakeMode>,
    ) -> Result<(), Self::BrakeError> {
        crate::model::actuation::brake_groups(&mut self.sides, select)
    }
}

impl<G> Balancing for Differential<G> {
    fn balance(&self, command: &mut [f64; 2]) -> Result<(), PortError> {
        if *command == [0.0; 2] {
            return Ok(());
        }
        let mut fault = None;
        let availability = self.sides.each_ref().map(|side| {
            let mut available = 0;
            let mut total = 0;
            for motor in side.borrow().iter() {
                // Units of 5.5 W, matching the rated EXP and V5 motor outputs.
                let capacity = match motor.motor_type() {
                    MotorType::Exp => 1,
                    MotorType::V5 => 2,
                };
                total += capacity;
                match motor.validate_port() {
                    Ok(()) => available += capacity,
                    Err(error) => {
                        fault.get_or_insert(error);
                    }
                }
            }
            (available, total)
        });
        *command = balance_motor_output(*command, availability);
        fault.map_or(Ok(()), Err)
    }
}

/// Reduce the healthier side in proportion to the available fraction of each side's rated power.
fn balance_motor_output(outputs: [f64; 2], availability: [(usize, usize); 2]) -> [f64; 2] {
    let [left, right] = availability.map(|(connected, total)| {
        if total == 0 {
            0.0
        } else {
            connected as f64 / total as f64
        }
    });
    if left == 0.0 || right == 0.0 {
        return [0.0; 2];
    }
    let common = left.min(right);
    [outputs[0] * (common / left), outputs[1] * (common / right)]
}

impl<G> WheelActuation for Differential<G> {
    type WheelError = WheelSpeedError;

    fn drive_wheel_commands(
        &mut self,
        commands: [WheelCommand; 2],
    ) -> Result<(), Self::WheelError> {
        let Some((_, wheels)) = self.calibration.as_ref() else {
            let _ = self.apply_brake(BrakeMode::Brake);
            return Err(WheelSpeedError::InvalidCommand);
        };
        let result = super::actuation::drive_commands(wheels, &mut self.sides, &commands);
        if result.is_err() {
            let _ = self.apply_brake(BrakeMode::Brake);
        }
        result
    }
}

/// Physical envelope at the tracking origin for surveyed starts and clearance.
pub fn chassis_footprint<T, L>(
    drive: &crate::Drivetrain<Differential<Footprint>, T, L>,
) -> Footprint {
    drive.model.geometry
}
