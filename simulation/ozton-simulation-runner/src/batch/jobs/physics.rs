use ozton_simulator::components::chassis;

use super::*;

/// Resolve requested defaults on top of the calibrated model. The chassis
/// component owns the link subtraction and CAD inertia used by Rapier.
pub(super) fn resolve(
    plan: &Plan,
    spec: &SimRobotSpec,
    settings: &ozton_simulator::launch::Settings,
) -> Result<(PhysicsParams, Value), RunError> {
    let mut physics = json!(spec.physics);
    let mut sources = serde_json::Map::new();
    for key in physics.as_object().into_iter().flat_map(|p| p.keys()) {
        sources.insert(key.clone(), json!("project_model"));
    }
    if let Some(overrides) = &plan.physics_overrides {
        for (key, v) in overrides {
            if physics.get(key).is_none() {
                return Err(RunError::Sim(format!("Unknown physics parameter {key}")));
            }
            physics[key] = v.clone();
            sources.insert(key.clone(), json!("job_override"));
        }
    }
    let mut p: PhysicsParams = serde_json::from_value(physics)?;
    let fidelity = settings.fidelity(p.fidelity)?;
    if p.fidelity != fidelity {
        sources.insert("fidelity".into(), json!("environment"));
        p.fidelity = fidelity;
    }
    if let Some((fidelity, _)) = plan.draft {
        p.fidelity = fidelity;
        sources.insert("fidelity".into(), json!("session"));
    }
    if p.mass_kg <= 0.
        || p.inertia_diag_kg_m2.iter().any(|&x| x <= 0.)
        || !(0. < p.transmission_efficiency && p.transmission_efficiency <= 1.)
        || !(0. ..=1.).contains(&p.restitution)
        || [
            p.roller_resistance,
            p.roller_viscous_drag,
            p.rolling_resistance_coeff,
            p.viscous_lin_drag,
            p.viscous_yaw_drag,
            p.contact_scrub_radius_m,
            p.bearing_stiction_nm,
            p.shaft_inertia_kg_m2,
            p.imu_gyro_noise_dps,
            p.distance_noise_m,
        ]
        .iter()
        .any(|&n| n < 0.)
        || p.motor_torque_scale <= 0.
        || p.motor_speed_scale <= 0.
    {
        return Err(RunError::Sim("Invalid simulation physics parameter".into()));
    }
    let balance = chassis::balance(spec, p);
    let requested = |key: &str| {
        plan.physics_overrides
            .as_ref()
            .is_some_and(|m| m.contains_key(key))
    };
    if requested("mass_kg") && balance.mass_clamped {
        return Err(RunError::Sim(
            "mass_kg leaves too little chassis mass after subtracting moving links".into(),
        ));
    }
    if requested("inertia_diag_kg_m2") {
        if balance.inertia_from_cad {
            return Err(RunError::Sim("Articulated chassis inertia is derived from CAD and cannot be overridden by inertia_diag_kg_m2".into()));
        }
        let mut moments = p.inertia_diag_kg_m2;
        moments.sort_by(f64::total_cmp);
        if moments[2] > moments[0] + moments[1] {
            return Err(RunError::Sim(
                "Principal moments violate the inertia triangle inequality".into(),
            ));
        }
    }
    let props = balance.properties;
    if !props.local_com.is_finite() || !props.principal_inertia().is_finite() || props.mass() <= 0.
    {
        return Err(RunError::Sim(
            "Unrepresentable chassis mass properties".into(),
        ));
    }
    let mut effective = json!(p);
    if balance.inertia_from_cad {
        effective["inertia_diag_kg_m2"] = json!(props.principal_inertia().to_array());
        sources.insert(
            "inertia_diag_kg_m2".into(),
            json!("cad_chassis_scaled_by_mass"),
        );
    }
    Ok((
        p,
        json!({
            "requested":plan.physics_overrides,"effective":effective,"sources":sources,
            "chassis":{"mass_kg":props.mass(),"com_local_m":props.local_com.to_array(),
                "inertia_diag_kg_m2":props.principal_inertia().to_array()}
        }),
    ))
}
