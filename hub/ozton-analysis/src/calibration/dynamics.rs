use nalgebra::{DMatrix, DVector};
use ozton_robot::{
    calibration::{Calibration, Motor},
    MotorKind,
};
use ozton_simulator::SimRobotSpec;

use super::{replay::Replay, Data};

enum Target {
    Response(Vec<(u8, MotorKind, f64)>),
    Damping(Vec<(String, f64)>),
    Grip,
    Lateral,
}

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
            Target::Grip => profile.tire_grip_scale = Some(value),
            Target::Lateral => profile.omni_lateral_scale = Some(value),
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
        .0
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
    if train.chassis_motion() && test.chassis_motion() {
        parameters.push(Parameter {
            name: "tire_grip_scale".into(),
            baseline: spec.physics.tire_grip_scale,
            // Probe toward slip, since extra grip can leave a sticking tire unchanged.
            step: -0.2 * spec.physics.tire_grip_scale.max(1.),
            target: Target::Grip,
        });
    } else {
        lines.push("Skipped tire_grip_scale · need independent iPhone travel or IMU turns in training and holdout.".into());
    }
    if train.turning() && test.turning() {
        parameters.push(Parameter {
            name: "omni_lateral_scale".into(),
            baseline: spec.physics.omni_lateral_scale,
            step: 0.2 * spec.physics.omni_lateral_scale.max(1.),
            target: Target::Lateral,
        });
    } else {
        lines.push(
            "Skipped omni_lateral_scale · need measured turns in training and holdout.".into(),
        );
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
        let train = Replay::collect(&self.train, spec);
        let test = Replay::collect(&self.test, spec);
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
        'iterations: for iteration in 0..5 {
            let mut columns = Vec::new();
            let mut index = 0;
            while index < parameters.len() {
                let parameter = &parameters[index];
                let mut trial = values.clone();
                let step = parameter.step / (1 << iteration.min(2)) as f64;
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
            if !improved || errors.norm() < 1e-8 {
                break;
            }
        }
        let mut profile = Calibration::default();
        let mut after = evaluate(spec, &test, &parameters, &values)?.norm();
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
