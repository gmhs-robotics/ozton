use nalgebra::{DMatrix, DVector};
use ozton_robot::{
    calibration::{Calibration, Motor},
    MotorKind,
};
use ozton_simulator::SimRobotSpec;

use super::{replay::Replay, Data};

enum Target {
    Response(Vec<(u8, MotorKind)>),
    Damping(Vec<String>),
    Grip,
    Lateral,
}

struct Parameter {
    target: Target,
    name: String,
    baseline: f64,
    step: f64,
    bounds: [f64; 2],
}

impl Parameter {
    fn response_kind(&self) -> Option<MotorKind> {
        let Target::Response(motors) = &self.target else {
            return None;
        };
        let (_, gearset) = *motors.first()?;
        motors
            .iter()
            .all(|(_, kind)| *kind == gearset)
            .then_some(gearset)
    }

    fn set(&self, profile: &mut Calibration, value: f64) {
        match &self.target {
            Target::Response(motors) => {
                for &(port, gearset) in motors {
                    profile
                        .motors
                        .entry(port)
                        .or_insert(Motor {
                            gearset,
                            electrical: None,
                            feedforward: None,
                            velocity_response_s: None,
                        })
                        .velocity_response_s = Some(value);
                }
            }
            Target::Damping(joints) => {
                for id in joints {
                    profile.joint_damping_nm_s_rad.insert(id.clone(), value);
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
        let (Some(first), Some(joint)) = (motors.first(), joints.first()) else {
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
        let baseline = response(&first.id);
        let name = format!("Ports {ports:?} · velocity_response_s");
        if !train.excited(&ports, true) || !test.excited(&ports, true) {
            lines.push(format!("Skipped {name} · need velocity commands with ≤50 ms feedback in training and holdout."));
        } else if motors.iter().any(|m| response(&m.id) != baseline) {
            lines.push(format!(
                "Skipped {name} · different installed response times on one shaft."
            ));
        } else {
            parameters.push(Parameter {
                name,
                baseline,
                step: 0.04,
                bounds: [0.001, 0.5],
                target: Target::Response(
                    motors
                        .iter()
                        .map(|m| (m.port, m.gearset.robot_kind()))
                        .collect(),
                ),
            });
        }
        let name = format!("Ports {ports:?} · joint_damping_nm_s_rad");
        if !train.excited(&ports, false) || !test.excited(&ports, false) {
            lines.push(format!(
                "Skipped {name} · need shaft travel in training and holdout."
            ));
        } else if joints.iter().any(|j| j.damping != joint.damping) {
            lines.push(format!(
                "Skipped {name} · different installed damping values on one shaft."
            ));
        } else {
            parameters.push(Parameter {
                name,
                baseline: joint.damping,
                step: 0.001,
                bounds: [0., 0.05],
                target: Target::Damping(joints.iter().map(|j| j.id.clone()).collect()),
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
            step: -0.2,
            bounds: [0.25, 2.],
            target: Target::Grip,
        });
    } else {
        lines.push("Skipped tire_grip_scale · need independent iPhone travel or IMU turns in training and holdout.".into());
    }
    if train.turning() && test.turning() {
        parameters.push(Parameter {
            name: "omni_lateral_scale".into(),
            baseline: spec.physics.omni_lateral_scale,
            step: 0.2,
            bounds: [0.25, 2.],
            target: Target::Lateral,
        });
    } else {
        lines.push(
            "Skipped omni_lateral_scale · need measured turns in training and holdout.".into(),
        );
    }
    limit_parameters(parameters, lines)
}

fn limit_parameters(
    parameters: Vec<Parameter>,
    lines: &mut Vec<String>,
) -> Result<Vec<Parameter>, String> {
    const MAX_PARAMETERS: usize = 12;
    if parameters.len() <= MAX_PARAMETERS {
        return Ok(parameters);
    }
    // The same cartridge runs the same controller on separate shafts. Share
    // its response only when doing so preserves the installed baseline.
    let mut pooled: Vec<Parameter> = Vec::new();
    for parameter in parameters {
        let matching = parameter.response_kind().and_then(|gearset| {
            pooled.iter_mut().find(|other| {
                other.baseline == parameter.baseline && other.response_kind() == Some(gearset)
            })
        });
        let Some(existing) = matching else {
            pooled.push(parameter);
            continue;
        };
        if let (Target::Response(group), Target::Response(motors)) =
            (&mut existing.target, parameter.target)
        {
            group.extend(motors);
            let ports: Vec<_> = group.iter().map(|(port, _)| *port).collect();
            existing.name = format!("Ports {ports:?} · velocity_response_s");
        }
    }
    if pooled.len() > MAX_PARAMETERS {
        return Err(format!(
            "{} independent parameters exceed the {MAX_PARAMETERS}-value replay limit. Exercise fewer shafts per route.",
            pooled.len()
        ));
    }
    lines.push(
        "Shared matching cartridge response times to keep the replay fit within 12 values.".into(),
    );
    Ok(pooled)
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
        for iteration in 0..5 {
            let mut columns = Vec::new();
            let mut index = 0;
            while index < parameters.len() {
                let parameter = &parameters[index];
                let mut trial = values.clone();
                let step = parameter.step / (1 << iteration.min(2)) as f64;
                let [lower, upper] = parameter.bounds;
                let step = if (lower..=upper).contains(&(trial[index] + step)) {
                    step
                } else {
                    -step
                };
                trial[index] += step;
                let difference = evaluate(spec, &train, &parameters, &trial)? - &errors;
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
            for fraction in [1., 0.5, 0.25] {
                let trial: Vec<_> = parameters
                    .iter()
                    .zip(&values)
                    .zip(delta.iter())
                    .map(|((p, value), change)| {
                        (value + fraction * change).clamp(p.bounds[0], p.bounds[1])
                    })
                    .collect();
                let next = evaluate(spec, &train, &parameters, &trial)?;
                if next.norm() < errors.norm() {
                    values = trial;
                    errors = next;
                    improved = true;
                    break;
                }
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
fn large_drivetrains_share_response_but_preserve_independent_damping() {
    let drivetrain = |count: u8| {
        (1..=count)
            .flat_map(|port| {
                [
                    Target::Response(vec![(port, MotorKind::Blue)]),
                    Target::Damping(vec![port.to_string()]),
                ]
            })
            .map(|target| Parameter {
                target,
                name: String::new(),
                baseline: 0.,
                step: 0.01,
                bounds: [0., 1.],
            })
            .collect()
    };
    let parameters = limit_parameters(drivetrain(8), &mut Vec::new()).unwrap();
    assert_eq!(parameters.len(), 9);
    let mut profile = Calibration::default();
    for parameter in parameters {
        parameter.set(&mut profile, 0.035);
    }
    assert_eq!(profile.motors.len(), 8);
    assert_eq!(profile.joint_damping_nm_s_rad.len(), 8);
    assert!(limit_parameters(drivetrain(12), &mut Vec::new()).is_err());
}
