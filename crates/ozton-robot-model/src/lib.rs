//! Host-side robot CAD, compiled hardware specifications, and component models.

pub mod components;
mod error {
    #[derive(Debug, thiserror::Error)]
    #[error("{0}")]
    pub struct ModelError(String);

    impl From<String> for ModelError {
        fn from(message: String) -> Self {
            Self(message)
        }
    }

    impl From<&str> for ModelError {
        fn from(message: &str) -> Self {
            Self(message.into())
        }
    }
}
pub mod hardware;
mod inspection;
pub mod spec;
pub mod vex_specs;

pub use battery::{BatteryModelSpec, BatteryState};
pub use components::{
    BatteryComponent, BrainComponent,
    electrical::{battery, motor},
    polycarbonate::{Polycarbonate, PolycarbonateFinish},
};
pub use error::ModelError;
pub use materials::ContactMaterial;
pub use motor::{MotorBrakeMode, MotorControlMode, MotorGearset, MotorState};
pub use ozton_rigid_body::{materials, rng};
pub use rng::SimRng;
pub use spec::{
    Attachment, AutoConnectReport, BUNDLE_SCHEMA_VERSION, BatteryDeviceSpec, BodySpec,
    BrainDeviceSpec, BrainScreenSpec, BundleManifest, CadBatterySpec, CadBodySpec, CadBrainSpec,
    CadConnector, CadConstraints, CadGearMeta, CadGearRelation, CadHardware, CadModelSpec,
    CadMotorSpec, CadOverrides, CadRevoluteJoint, CadSensorKind, CadSensorSpec, CadWheelSpec,
    ColliderShape, ColliderSpec, ColliderSurface, DrivetrainOrigin, FootprintSpec,
    GearRelationOverride, GearSeries, HardwareComponent, JointKind, JointSpec, MotorOverride,
    MotorSpec, OnshapeAssemblyId, OnshapeSource, OztonConnectorKind, OztonConnectorTag,
    PhysicsParams, ROBOT_FILE, RobotCadBundle, RotationalDofChain, RotationalDofMember,
    SIM_SPEC_SCHEMA_VERSION, SensorKind, SensorOverride, SensorSpec, ShaftCoupling, SimFidelity,
    SimRobotSpec, SpecError, SpecSource, StartPoseSpec, WheelFrictionOverride, WheelSurfaceKind,
    add_wheel_assembly, fit_custom_mesh_colliders, load_project_description,
    project_description_path, quat_from_z_to, quat_mul,
};
pub use vex_specs::{MassBreakdown, MassMode, MaterialKind};

/// Engineering defaults compiled from the checked-in robot hardware catalog.
pub mod engineering {
    pub use ozton_rigid_body::imu;
    include!(concat!(env!("OUT_DIR"), "/parameters.rs"));
    include!(concat!(env!("OUT_DIR"), "/sensor_parameters.rs"));
}
