//! Measurements are attached to stable part IDs and survive Smart Port rewiring.
use std::collections::BTreeMap;

use ozton_robot::calibration::Calibration;
use rapier3d_f64::prelude::Rotation;
use serde::{Deserialize, Serialize};

use super::{
    electrical::{battery::BatteryComponent, motor::MotorProfile, smart_port::SmartPort},
    mechanical::{
        cable::{Cable, LinearSlide},
        chain::Chain,
        gears::Gear,
        polycarbonate::Polycarbonate,
        rubber_band::RubberBand,
        spring::Spring,
        wheels::{FlexWheel, Wheel},
    },
    sensors::{
        Mount,
        distance::Distance,
        imu::{Imu, InertialUnit},
        rotation::{Encoder, RotationSensor},
        state::{DistanceSensorState, ImuSensorState, RotationSensorState},
    },
};
use crate::{SensorKind, SimRng, SimRobotSpec};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FreeBodyPose {
    pub position_m: [f64; 3],
    pub rotation_xyzw: [f64; 4],
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
pub struct Perturbation {
    pub grip_scale: f64,
    pub battery_resistance_scale: f64,
    pub motor_friction_scale: f64,
    pub velocity_response_delta_s: f64,
    pub imu_scale_error: f64,
}

macro_rules! component_families {
    ($($field:ident: $profile:ident $(as $kind:ident($sample:ty, $($state:ty),+))? $(=> $fit:ident $(, $perturb:ident)?)?;)*) => {
        #[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
        #[serde(default, deny_unknown_fields)]
        pub struct ComponentProfiles {
            /// Paired CAD occurrences with intentional interference (e.g. a through-bolt
            /// and a perforated plate represented by a box).
            #[serde(skip_serializing_if = "Vec::is_empty")]
            pub mounting_fits: Vec<[Vec<String>; 2]>,
            #[serde(skip_serializing_if = "BTreeMap::is_empty")]
            pub start_joints_rad: BTreeMap<String, f64>,
            /// Installed viscous damping by CAD revolute mate, in N·m·s/rad.
            #[serde(skip_serializing_if = "BTreeMap::is_empty")]
            pub joint_damping_nm_s_rad: BTreeMap<String, f64>,
            #[serde(skip_serializing_if = "BTreeMap::is_empty")]
            pub start_slides_m: BTreeMap<String, f64>,
            /// Gravity-settled root links without a guide or hinge, in the chassis frame.
            #[serde(skip_serializing_if = "BTreeMap::is_empty")]
            pub start_free_bodies: BTreeMap<String, FreeBodyPose>,
            #[serde(skip_serializing_if = "Vec::is_empty")]
            pub finishes: Vec<(Vec<String>, String)>,
            $(
                #[serde(skip_serializing_if = "BTreeMap::is_empty")]
                pub $field: BTreeMap<String, $profile>,
            )*
        }
        impl ComponentProfiles {
            pub(crate) fn validate(&self, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
                self.validate_assembly(robot)?;
                $($profile::validate_all(&self.$field, robot)?;)*
                Ok(())
            }
        }
        impl SimRobotSpec {
            pub(crate) fn apply_fits(&mut self, calibration: &Calibration) {
                BatteryComponent::apply_fit(self, calibration);
                $($($profile::$fit(self, calibration);)?)*
            }
            pub fn perturb(&mut self, sample: Perturbation) {
                BatteryComponent::perturb(self, sample);
                $($($($profile::$perturb(self, sample);)?)?)*
            }
        }
        #[derive(Clone, Debug, Default)]
        pub struct SensorSnapshot {
            pub encoders: BTreeMap<u8, crate::motor::encoder::EncoderSample>,
            $($(pub $field: BTreeMap<u8, $sample>,)?)*
        }

        $($(impl $profile {
            fn validate_all(profiles: &BTreeMap<String, Self>, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
                for (id, profile) in profiles {
                    if !profile.valid() || !robot.sensors.iter().any(|device| device.id == *id && matches!(device.kind, SensorKind::$kind { .. })) {
                        return Err(format!("invalid {} profile {id}", stringify!($kind)).into());
                    }
                }
                Ok(())
            }
        })?)*

        #[derive(Debug)]
        pub enum Sensor {
            $($($kind($($state),+),)?)*
        }
        impl Sensor {
            pub fn install(profiles: &ComponentProfiles, mount: Mount<'_>) -> Option<(Self, u32)> {
                match &mount.spec.kind {
                    $($(SensorKind::$kind { .. } => {
                        let port = mount.spec.port;
                        mount.snapshot.$field.insert(port, $profile::initial(port, mount.heading));
                        profiles.$field.get(&mount.spec.id).copied().unwrap_or_default().install(mount)
                    })?)*
                    SensorKind::Radio => None,
                }
            }
        }
    };
}

component_families! {
    motors: MotorProfile => apply_fit, perturb;
    smart_ports: SmartPort => apply_fit;
    imus: Imu as Imu(ImuSensorState, InertialUnit, Rotation) => apply_fit, perturb;
    rotations: RotationSensor as Rotation(RotationSensorState, usize, Encoder);
    distances: Distance as Distance(DistanceSensorState, Distance, SimRng) => apply_fit;
    wheels: Wheel => apply_fit, perturb;
    flex_wheels: FlexWheel;
    cables: Cable;
    slides: LinearSlide;
    springs: Spring;
    rubber_bands: RubberBand;
    polycarbonates: Polycarbonate;
    chains: Chain;
    gears: Gear;
}

impl ComponentProfiles {
    pub fn is_empty(&self) -> bool {
        self == &Self::default()
    }

    fn validate_assembly(&self, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
        robot.starting_poses()?;
        for (id, damping) in &self.joint_damping_nm_s_rad {
            if !damping.is_finite() || *damping < 0. || !robot.joints.iter().any(|j| j.id == *id) {
                return Err(format!("invalid damping or unknown joint {id}").into());
            }
        }
        Ok(())
    }
}
