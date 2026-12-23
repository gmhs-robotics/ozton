use std::{collections::VecDeque, path::Path};

use ozton_sim_core::protocol::{COMP_AUTONOMOUS, COMP_DISABLED, ControllerInput, HubCommand};
use vex_sdk::V5_TouchEvent;

use super::{ControllerKeyframe, PendingTouch, SimWorld, clock};

pub(super) fn load_controller_script(path: &Path) -> VecDeque<ControllerKeyframe> {
    let Ok(bytes) = std::fs::read(path) else {
        return VecDeque::new();
    };
    let Ok(val) = serde_json::from_slice::<serde_json::Value>(&bytes) else {
        return VecDeque::new();
    };
    let Some(arr) = val.as_array() else {
        return VecDeque::new();
    };
    let mut frames = Vec::with_capacity(arr.len());
    for item in arr {
        let Some(at_s) = item.get("at_s").and_then(|v| v.as_f64()) else {
            continue;
        };
        let Some(input_val) = item.get("input") else {
            continue;
        };
        let Ok(input) = serde_json::from_value::<ControllerInput>(input_val.clone()) else {
            continue;
        };
        if at_s.is_finite() {
            frames.push(ControllerKeyframe { at_s, input });
        }
    }
    frames.sort_by(|a, b| a.at_s.total_cmp(&b.at_s));
    frames.into()
}

impl SimWorld {
    fn apply_controller_input(&mut self, input: ControllerInput) {
        if let Some(slot) = self.controllers.get_mut(usize::from(input.id)) {
            *slot = input;
        }
    }

    pub(super) fn apply_controller_keyframes(&mut self) {
        let now_s = self.physics.sim_time_s;
        while let Some(front) = self.controller_script.front() {
            if now_s + 1e-9 >= front.at_s {
                let kf = self.controller_script.pop_front().expect("checked front");
                self.apply_controller_input(kf.input);
            } else {
                break;
            }
        }
    }

    pub(super) fn deliver_touch(&mut self, now_ms: f64) {
        if let Some(release_at) = self.touch_release_ms
            && now_ms >= release_at
        {
            self.touch_release_ms = None;
            self.touch_status.lastEvent = V5_TouchEvent::kTouchEventRelease;
            self.touch_status.releaseCount += 1;
        }
        if self.touch_release_ms.is_none()
            && let Some(front) = self.touch_queue.front().copied()
            && now_ms >= front.at_ms
        {
            self.touch_queue.pop_front();
            self.touch_status.lastXpos = front.x;
            self.touch_status.lastYpos = front.y;
            self.touch_status.lastEvent = V5_TouchEvent::kTouchEventPress;
            self.touch_status.pressCount += 1;
            self.touch_release_ms = Some(now_ms + 35.0);
        }
    }

    pub(super) fn process_commands(&mut self, now_ms: f64) {
        let cmds = self.ipc.poll_commands();
        for cmd in cmds {
            match cmd {
                HubCommand::SetCompetition(flags) => {
                    self.auto_start = None;
                    if flags & (COMP_DISABLED | COMP_AUTONOMOUS) != 0 {
                        self.controllers = self.controllers.map(ControllerInput::released);
                    }
                    self.comp_status = flags;
                }
                HubCommand::Touch(x, y) => {
                    self.touch_queue.push_back(PendingTouch {
                        at_ms: now_ms,
                        x,
                        y,
                    });
                }
                HubCommand::ResetPose(x, y, h) => {
                    self.start_pose = (x, y, h);
                    self.physics.reset_pose(x, y, h);
                }
                HubCommand::SetSpeed(speed) => {
                    clock::set_speed_mode(speed);
                }
                HubCommand::Controller(input) => {
                    self.apply_controller_input(input);
                }
                HubCommand::LoadParams(params) => {
                    self.physics.set_physics_params(*params);
                }
                HubCommand::SetFidelity(fidelity) => {
                    self.physics.set_fidelity(fidelity);
                }
                HubCommand::RechargeBattery => {
                    self.physics.recharge_battery();
                    self.last_stats_ms = now_ms - 250.0;
                }
                HubCommand::CoolMotors => {
                    self.physics.cool_motors();
                    self.last_stats_ms = now_ms - 250.0;
                }
                HubCommand::ResetWorld => {
                    // The running firmware and IPC clocks stay monotonic across a
                    // field reset. Avoid replaying elapsed physics in realtime mode.
                    let elapsed = self.physics.sim_time_s;
                    self.physics.reset_world(self.start_pose);
                    self.physics.sim_time_s = elapsed;
                    self.last_truth_ms = now_ms - 16.0;
                    self.last_score_ms = now_ms - 200.0;
                    self.last_stats_ms = now_ms - 250.0;
                }
                HubCommand::Quit => {
                    self.ipc.flush_serial();
                    std::process::exit(0);
                }
            }
        }
    }
}
