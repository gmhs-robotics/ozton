use std::path::Path;

use ozton_robot::calibration::Calibration;

use super::{RobotCadBundle, SpecError};
use crate::SimRobotSpec;

impl RobotCadBundle {
    /// Overlay measured values on the compiled spec only. CAD stays editable and
    /// a newly loaded profile cannot accumulate multipliers from earlier runs.
    pub fn compile_for_project(&self, root: &Path) -> Result<SimRobotSpec, SpecError> {
        let mut spec = self.compile()?;
        if let Some(profile) = Calibration::read(root)? {
            profile.check_hardware(&self.description())?;
            spec.apply_calibration(&profile)?;
        }
        Ok(spec)
    }
}

impl SimRobotSpec {
    pub fn apply_calibration(&mut self, calibration: &Calibration) -> Result<(), SpecError> {
        calibration.validate()?;
        for (id, &damping) in &calibration.joint_damping_nm_s_rad {
            let joint = self.joints.iter_mut().find(|joint| joint.id == *id)
                .ok_or_else(|| SpecError::Validation(format!("Calibration refers to missing joint {id}. Clear or refit the project calibration.")))?;
            joint.damping = damping;
            self.components
                .joint_damping_nm_s_rad
                .insert(id.clone(), damping);
        }
        self.apply_fits(calibration);
        self.validate()
    }
}
