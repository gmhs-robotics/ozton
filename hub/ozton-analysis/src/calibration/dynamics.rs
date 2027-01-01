use nalgebra::{DMatrix, DVector};
use ozton_robot::{
    calibration::{Calibration, Motor},
    MotorKind,
};
use ozton_simulator::{components::wheel, SimRobotSpec, WheelSurfaceKind};

use super::{replay::Replay, Data, FitContext, MethodResult};

pub(super) fn command_replay(context: &FitContext<'_>) -> MethodResult {
    let Some(bundle) = context.model else {
        return MethodResult::default();
    };
    let mut lines = Vec::new();
    let result = context
        .current
        .check_hardware(context.robot)
        .map_err(|e| e.to_string())
        .and_then(|()| bundle.compile().map_err(|e| e.to_string()))
        .and_then(|mut spec| {
            spec.apply_calibration(context.current)
                .map_err(|e| e.to_string())?;
            context.data.dynamics(&spec, &mut lines)
        });
    let update = match result {
        Ok(update) => update,
        Err(reason) => {
            lines.push(format!("Skipped command replay · {reason}"));
            Calibration::default()
        }
    };
    MethodResult {
        update,
        sections: vec![("Motor command replay".into(), lines)],
    }
}

#[derive(Clone)]
enum Target {
    Response(Vec<(u8, MotorKind, f64)>),
    Damping(Vec<(String, f64)>),
    Contact(Property, Vec<(String, f64)>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Property {
    Grip,
    Lateral,
    Rolling,
}

#[derive(Clone)]
struct Parameter {
    target: Target,
    name: String,
    baseline: f64,
    step: f64,
}

impl Parameter {
    fn set(&self, profile: &mut Calibration, value: f64) {
        match &self.target {
            Target::Response(motors) => {
                for &(port, gearset, offset) in motors {
                    profile
                        .motors
                        .entry(port)
                        .or_insert(Motor {
                            gearset,
                            electrical: None,
                            feedforward: None,
                            velocity_response_s: None,
                        })
                        .velocity_response_s = Some(value + offset);
                }
            }
            Target::Damping(joints) => {
                for (id, offset) in joints {
                    profile
                        .joint_damping_nm_s_rad
                        .insert(id.clone(), value + offset);
                }
            }
            Target::Contact(property, wheels) => {
                for (id, offset) in wheels {
                    let wheel = profile.wheels.entry(id.clone()).or_default();
                    let field = match property {
                        Property::Grip => &mut wheel.foam_grip_scale,
                        Property::Lateral => &mut wheel.roller_resistance_coeff,
                        Property::Rolling => &mut wheel.rolling_resistance_coeff,
                    };
                    *field = Some(value + offset);
                }
            }
        }
    }
}

fn parameters(
    spec: &SimRobotSpec,
    train: &Replay,
    test: &Replay,
    lines: &mut Vec<String>,
) -> Result<Vec<Parameter>, String> {
    let mut parameters = Vec::new();
    let groups = spec
        .transmission()
        .groups()
        .ok_or("Inconsistent CAD shaft ratios.")?;
    for group in groups {
        let joints: Vec<_> = group
            .iter()
            .filter_map(|member| spec.joints.get(member.index))
            .collect();
        let motors: Vec<_> = spec
            .motors
            .iter()
            .filter(|motor| {
                joints
                    .iter()
                    .any(|j| Some(&j.id) == motor.joint_id.as_ref())
            })
            .collect();
        if motors.is_empty() || joints.is_empty() {
            continue;
        };
        let ports: Vec<_> = motors.iter().map(|motor| motor.port).collect();
        let response = |id: &str| {
            spec.components
                .motors
                .get(id)
                .and_then(|m| m.velocity_response_s)
                .unwrap_or_default()
        };
        // A single correction per shaft keeps existing differences between
        // members. Use the smallest value as the coordinate so offsets stay nonnegative.
        let baseline = motors
            .iter()
            .map(|motor| response(&motor.id))
            .fold(f64::INFINITY, f64::min);
        let name = format!("Ports {ports:?} · velocity_response_s");
        if !train.excited(&ports, true) || !test.excited(&ports, true) {
            lines.push(format!("Skipped {name} · need velocity commands with ≤50 ms feedback in training and holdout."));
        } else {
            parameters.push(Parameter {
                name,
                baseline,
                step: (baseline * 0.2).max(0.04),
                target: Target::Response(
                    motors
                        .iter()
                        .map(|motor| {
                            (
                                motor.port,
                                motor.gearset.robot_kind(),
                                response(&motor.id) - baseline,
                            )
                        })
                        .collect(),
                ),
            });
        }
        let name = format!("Ports {ports:?} · joint_damping_nm_s_rad");
        if !train.excited(&ports, false) || !test.excited(&ports, false) {
            lines.push(format!(
                "Skipped {name} · need shaft travel in training and holdout."
            ));
        } else {
            let baseline = joints
                .iter()
                .map(|joint| joint.damping)
                .fold(f64::INFINITY, f64::min);
            parameters.push(Parameter {
                name,
                baseline,
                step: (baseline * 0.2).max(0.001),
                target: Target::Damping(
                    joints
                        .iter()
                        .map(|joint| (joint.id.clone(), joint.damping - baseline))
                        .collect(),
                ),
            });
        }
    }
    for motor in spec.motors.iter().filter(|m| m.joint_id.is_none()) {
        lines.push(format!(
            "Skipped port {} · no coupled CAD shaft.",
            motor.port
        ));
    }
    let mut groups = std::collections::BTreeMap::new();
    for (id, collider, kind, _) in spec.bodies.iter().flat_map(|body| body.wheel_contacts()) {
        let material = if spec
            .components
            .flex_wheels
            .contains_key(&wheel::FlexWheel::key(&collider.occurrence))
        {
            collider
                .material
                .unwrap_or(ozton_simulator::engineering::surfaces::FLEX)
        } else {
            collider.contact_material()
        };
        let wheel = spec.components.wheels.get(&id).copied().unwrap_or_default();
        groups
            .entry((material.id(), kind == WheelSurfaceKind::Omni))
            .or_insert_with(std::collections::BTreeMap::new)
            .insert(id, wheel);
    }
    for ((material, omni), wheels) in groups {
        for (property, available, reason) in [
            (
                Property::Grip,
                train.chassis_motion() && test.chassis_motion(),
                "independent chassis travel or measured turns",
            ),
            (
                Property::Lateral,
                train.turning() && test.turning(),
                "measured turns",
            ),
            (
                Property::Rolling,
                train.coasting() && test.coasting(),
                "moving coast-down samples",
            ),
        ] {
            if property == Property::Lateral && !omni {
                continue;
            }
            let name = format!("{material}/EVA · {property:?}");
            if !available {
                lines.push(format!(
                    "Skipped {name} · need {reason} in training and holdout."
                ));
                continue;
            }
            let mut members: Vec<_> = wheels
                .iter()
                .map(|(id, profile)| {
                    let value = match property {
                        Property::Grip => profile.foam_grip_scale.unwrap_or(1.),
                        Property::Lateral => profile
                            .roller_resistance_coeff
                            .unwrap_or(wheel::omni::DEFAULT_RESISTANCE),
                        Property::Rolling => profile
                            .rolling_resistance_coeff
                            .unwrap_or(wheel::DEFAULT_ROLLING_RESISTANCE),
                    };
                    (id.clone(), value)
                })
                .collect();
            let baseline = members
                .iter()
                .map(|(_, value)| *value)
                .fold(f64::INFINITY, f64::min);
            for (_, value) in &mut members {
                *value -= baseline;
            }
            let step = match property {
                Property::Grip => -0.2 * baseline.max(1.),
                Property::Lateral => 0.2 * baseline.max(wheel::omni::DEFAULT_RESISTANCE),
                Property::Rolling => 0.2 * baseline.max(wheel::DEFAULT_ROLLING_RESISTANCE),
            };
            parameters.push(Parameter {
                name,
                baseline,
                step,
                target: Target::Contact(property, members),
            });
        }
    }
    Ok(parameters)
}

fn evaluate(
    spec: &SimRobotSpec,
    replay: &Replay,
    parameters: &[Parameter],
    values: &[f64],
) -> Result<DVector<f64>, String> {
    let mut profile = Calibration::default();
    for (parameter, &value) in parameters.iter().zip(values) {
        if value != parameter.baseline {
            parameter.set(&mut profile, value);
        }
    }
    let mut trial = spec.clone();
    trial
        .apply_calibration(&profile)
        .map_err(|error| error.to_string())?;
    replay.residuals(&trial)
}

// A wall hit or brownout can be local to a probe. Reuse the same complete
// slices on both sides of the baseline so the residuals remain comparable.
fn probe(
    value: f64,
    step: f64,
    mut evaluate: impl FnMut(f64) -> Result<DVector<f64>, String>,
) -> Result<(DVector<f64>, f64), String> {
    let mut reason = String::from("no representable step");
    for fraction in [1., 0.5, 0.25] {
        for direction in [step, -step] {
            let trial = value + fraction * direction;
            if !trial.is_finite() || trial <= 0. || trial == value {
                continue;
            }
            match evaluate(trial) {
                Ok(errors) => return Ok((errors, trial - value)),
                Err(error) => reason = error,
            }
        }
    }
    Err(reason)
}

impl Data<'_> {
    pub(super) fn dynamics(
        &self,
        spec: &SimRobotSpec,
        lines: &mut Vec<String>,
    ) -> Result<Calibration, String> {
        if self.test.is_empty() {
            return Err("Add a second physical run for held-out validation.".into());
        }
        let field = self.field_id().unwrap_or("empty");
        if self.field_id().is_none() {
            lines.push("No recorded field · using the perimeter-only layout.".into());
        } else {
            lines.push(format!("Replay field · {field}"));
        }
        let train = Replay::collect(&self.train, spec, field);
        let test = Replay::collect(&self.test, spec, field);
        let missing = train.missing_poses + test.missing_poses;
        if missing > 0 {
            lines.push(format!(
                "Skipped {missing} takeoffs without a recorded field pose."
            ));
        }
        lines.push(format!(
            "{} training / {} held-out slices · up to 800 ms each",
            train.count(),
            test.count()
        ));
        if train.count() == 0 || test.count() == 0 {
            return Err("Need clean takeoffs from rest with at least five complete motor frames. Check requests, port directions, gaps, current limits and temperature.".into());
        }
        let mut parameters = parameters(spec, &train, &test, lines)?;
        if parameters.is_empty() {
            return Ok(Calibration::default());
        }
        let mut values: Vec<_> = parameters.iter().map(|p| p.baseline).collect();
        let mut errors = train.residuals(spec)?;
        let before = test.residuals(spec)?;
        let initial = errors.norm();
        // Limit expensive Rapier replays per fit, independently of the robot's size.
        'iterations: for iteration in 0..8 {
            let mut columns = Vec::new();
            let mut index = 0;
            while index < parameters.len() {
                let parameter = &parameters[index];
                let mut trial = values.clone();
                // Alternate sides of the current estimate. A one-sided derivative
                // can repeatedly sample the same quantized encoder plateau.
                let direction = if iteration % 2 == 0 { 1. } else { -1. };
                let step = direction * parameter.step / (1 << (iteration / 2)) as f64;
                let (probed, step) = match probe(values[index], step, |value| {
                    trial[index] = value;
                    evaluate(spec, &train, &parameters, &trial)
                }) {
                    Ok(result) => result,
                    Err(reason) if iteration == 0 => {
                        lines.push(format!(
                            "Skipped {} · all trial steps failed. {reason}",
                            parameter.name
                        ));
                        parameters.remove(index);
                        values.remove(index);
                        continue;
                    }
                    Err(reason) => {
                        lines.push(format!(
                            "Stopped refining {} · checking the last clean fit. {reason}",
                            parameter.name
                        ));
                        break 'iterations;
                    }
                };
                let difference = probed - &errors;
                if iteration == 0 && difference.amax() < 1e-4 {
                    lines.push(format!(
                        "Skipped {} · no measurable simulator response.",
                        parameter.name
                    ));
                    parameters.remove(index);
                    values.remove(index);
                    continue;
                }
                columns.push(difference / step);
                index += 1;
            }
            if parameters.is_empty() {
                return Ok(Calibration::default());
            }
            let Some(delta) =
                super::fit::solve_scaled(DMatrix::from_columns(&columns), &(-&errors))
            else {
                return Err(format!(
                    "Cannot separate {} with these commands (insufficient SVD rank).",
                    parameters
                        .iter()
                        .map(|p| p.name.as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                ));
            };
            let mut improved = false;
            let mut failure = None;
            for fraction in [1., 0.5, 0.25, 0.125] {
                let trial: Vec<_> = values
                    .iter()
                    .zip(delta.iter())
                    .map(|(value, change)| (value + fraction * change).max(0.))
                    .collect();
                let next = match evaluate(spec, &train, &parameters, &trial) {
                    Ok(next) => next,
                    Err(reason) => {
                        failure = Some(reason);
                        continue;
                    }
                };
                if next.norm() < errors.norm() {
                    values = trial;
                    errors = next;
                    improved = true;
                    break;
                }
            }
            if let Some(reason) = failure {
                lines.push(format!("Rejected a trial step during refinement. {reason}"));
            }
            if (!improved && iteration >= 6) || errors.norm() < 1e-8 {
                break;
            }
        }
        let mut profile = Calibration::default();
        let mut after = evaluate(spec, &test, &parameters, &values)?.norm();
        // Start with one correction per contact pair. Split only if independent
        // wheel responses predict the held-out manoeuvre better than pooling.
        for index in (0..parameters.len()).rev() {
            let parameter = &parameters[index];
            let Target::Contact(property, members) = &parameter.target else {
                continue;
            };
            if members.len() < 2 {
                continue;
            }
            let split: Vec<_> = members
                .iter()
                .map(|(id, offset)| {
                    let name = spec
                        .bodies
                        .iter()
                        .find(|body| body.wheel_contacts().any(|(key, ..)| &key == id))
                        .map_or(id.as_str(), |body| body.name.as_str());
                    Parameter {
                        name: format!("{} · {name}", parameter.name),
                        baseline: parameter.baseline + offset,
                        step: parameter.step,
                        target: Target::Contact(*property, vec![(id.clone(), 0.)]),
                    }
                })
                .collect();
            let mut trial_parameters = parameters.clone();
            trial_parameters.splice(index..=index, split);
            let mut trial_values = values.clone();
            trial_values.splice(
                index..=index,
                members.iter().map(|(_, offset)| values[index] + offset),
            );
            let range = index..index + members.len();
            let mut columns = Vec::new();
            for wheel in range.clone() {
                let mut trial = trial_values.clone();
                let Ok((probed, step)) = probe(trial_values[wheel], parameter.step / 2., |value| {
                    trial[wheel] = value;
                    evaluate(spec, &train, &trial_parameters, &trial)
                }) else {
                    break;
                };
                columns.push((probed - &errors) / step);
            }
            let Some(delta) = (columns.len() == members.len())
                .then(|| super::fit::solve_scaled(DMatrix::from_columns(&columns), &(-&errors)))
                .flatten()
            else {
                lines.push(format!(
                    "Pooled {} · individual wheel responses could not be separated.",
                    parameter.name
                ));
                continue;
            };
            // A common shift is already estimated by the pooled fit.
            for (wheel, change) in range.zip(delta.iter()) {
                trial_values[wheel] = (trial_values[wheel] + change - delta.mean()).max(0.);
            }
            let candidate =
                evaluate(spec, &train, &trial_parameters, &trial_values).and_then(|train| {
                    Ok((
                        train,
                        evaluate(spec, &test, &trial_parameters, &trial_values)?.norm(),
                    ))
                });
            match candidate {
                Ok((residual, held)) if residual.norm() < errors.norm() && held < after && before.len() >= 4 * trial_parameters.len() => {
                    parameters = trial_parameters;
                    values = trial_values;
                    errors = residual;
                    after = held;
                }
                Ok(_) => lines.push(format!("Pooled {} · separate wheels did not improve both runs with sufficient observations.", parameter.name)),
                Err(reason) => lines.push(format!("Pooled {} · {reason}", parameter.name)),
            }
        }
        if errors.norm() >= initial || after >= before.norm() || before.len() < 4 * parameters.len()
        {
            return Err("No independent improvement on both training and holdout.".into());
        }
        // An aggregate improvement can mask an unsupported change on one shaft.
        // Test each fitted value against the identical model with just that value removed.
        for (index, parameter) in parameters.iter().enumerate() {
            let mut omitted = values.clone();
            omitted[index] = parameter.baseline;
            let without = evaluate(spec, &test, &parameters, &omitted)?.norm();
            if without <= after {
                lines.push(format!(
                    "Skipped {} · no individual held-out improvement.",
                    parameter.name
                ));
                values[index] = parameter.baseline;
                after = without;
            }
        }
        if evaluate(spec, &train, &parameters, &values)?.norm() >= initial {
            return Err("Supported changes together did not improve both runs.".into());
        }
        lines.push(format!(
            "Normalized held-out RMS {:.5} → {:.5}",
            before.norm() / (before.len() as f64).sqrt(),
            after / (before.len() as f64).sqrt()
        ));
        for (parameter, value) in parameters.iter().zip(values) {
            if value != parameter.baseline {
                parameter.set(&mut profile, value);
                lines.push(format!(
                    "{} · {:.6} → {value:.6}",
                    parameter.name, parameter.baseline
                ));
            }
        }
        Ok(profile)
    }
}

#[test]
fn coupled_responses_must_be_independent() {
    let response = DVector::from_iterator(12, (0..12).map(f64::from));
    assert!(super::fit::solve_scaled(
        DMatrix::from_columns(&[response.clone(), &response * 0.1]),
        &response
    )
    .is_none());
}

#[test]
fn probes_retry_both_sides_without_losing_clean_slices() {
    let mut attempts = Vec::new();
    let (errors, step) = probe(1., -0.2, |value| {
        attempts.push(value);
        if value < 1. {
            Err("perimeter".into())
        } else if value > 1.15 {
            Err("brownout".into())
        } else {
            Ok(DVector::from_vec(vec![value]))
        }
    })
    .unwrap();
    assert_eq!(attempts, [0.8, 1.2, 0.9, 1.1]);
    assert_eq!(errors[0], 1. + step);
    assert_eq!(
        probe(0., 0.1, |_| Err("brownout".into())).unwrap_err(),
        "brownout"
    );
}

#[test]
fn shared_damping_preserves_offsets_above_previous_lift_limit() {
    let parameter = Parameter {
        name: "lift".into(),
        target: Target::Damping(vec![("drive".into(), 0.), ("output".into(), 0.04)]),
        baseline: 0.08,
        step: 0.016,
    };
    let mut profile = Calibration::default();
    parameter.set(&mut profile, 0.09);
    assert_eq!(profile.joint_damping_nm_s_rad["drive"], 0.09);
    assert_eq!(profile.joint_damping_nm_s_rad["output"], 0.13);
    profile.validate().unwrap();
}
