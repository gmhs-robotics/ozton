use std::sync::Weak;

use ozton_robot_model::{MotorBrakeMode, MotorControlMode};
use ozton_simulator::{PhysicsWorld, physics::PHYSICS_TICK};

use super::{
    super::{Origin, track::Drive},
    *,
};

pub(super) fn solve(
    model: &Model,
    inputs: &Mutex<Inputs>,
    start: f64,
    requests: mpsc::Receiver<usize>,
    output: &Weak<Output>,
) -> Result<(), String> {
    let mut world = PhysicsWorld::clamped(model.robot.clone()).map_err(|e| e.to_string())?;
    let interval = world
        .robot
        .physics
        .fidelity
        .resolution()
        .contacts
        .interval_ms() as f64
        * PHYSICS_TICK.as_secs_f64();
    let mut frame = 0usize;
    for end in requests {
        if end < frame {
            // A generalized coordinate snapshot cannot restore solver contacts.
            // Rebuild from the run origin for a seek outside the retained window.
            world = PhysicsWorld::clamped(model.robot.clone()).map_err(|e| e.to_string())?;
            frame = 0;
            let Some(out) = output.upgrade() else {
                return Ok(());
            };
            out.history.lock().map_err(|e| e.to_string())?.poses.clear();
        }
        while frame <= end {
            let elapsed = frame as f64 * PERIOD;
            while elapsed - world.sim_time_s > 1e-9 {
                let dt = (elapsed - world.sim_time_s).min(interval);
                let time = start + world.sim_time_s;
                let (shafts, slides) = {
                    let input = inputs.lock().map_err(|e| e.to_string())?;
                    let state = model.state(&input, time + dt);
                    for p in input.ports.iter().filter(|p| !p.sensor) {
                        let m = &mut world.motors[usize::from(p.number - 1)];
                        m.mode = MotorControlMode::Off;
                        m.brake_mode = MotorBrakeMode::Coast;
                        if state.axes[p.joint].is_some_and(|a| a.origin >= Origin::Derived) {
                            continue;
                        }
                        if let Some((drive, reverse)) = p.encoder.drive(time) {
                            m.reverse = reverse;
                            match drive {
                                Drive::Voltage(v) => {
                                    m.mode = MotorControlMode::Voltage;
                                    m.target_voltage_mv = (v * 1000.).round() as i32;
                                }
                                Drive::Velocity(rpm) => {
                                    m.mode = MotorControlMode::Velocity;
                                    m.target_velocity_rpm = rpm.round() as i32;
                                }
                                Drive::Position(rev, rpm) => {
                                    m.mode = MotorControlMode::Position;
                                    m.target_position_rev = rev;
                                    m.target_velocity_rpm = rpm.round() as i32;
                                }
                                Drive::Brake => m.brake_mode = MotorBrakeMode::Brake,
                            }
                        }
                    }
                    let slides: Vec<_> = input
                        .slides
                        .iter()
                        .filter_map(|(id, track)| {
                            let p = track.at(time + dt)?;
                            (p.origin == Origin::Measured).then(|| (id.clone(), p.position))
                        })
                        .collect();
                    (state.constraints, slides)
                };
                world
                    .step_observed(dt, &shafts, &slides)
                    .map_err(|e| e.to_string())?;
            }
            let mut coords = ComponentProfiles::default();
            world
                .read_coordinates(&mut coords)
                .map_err(|e| e.to_string())?;
            let Some(out) = output.upgrade() else {
                return Ok(());
            };
            out.history
                .lock()
                .map_err(|e| e.to_string())?
                .push(frame, coords);
            out.changed.notify_all();
            frame += 1;
        }
    }
    Ok(())
}
