use std::{collections::VecDeque, path::Path};

use ozton_simulator::protocol::{ControllerInput, HubCommand};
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
        let input = item
            .get("input")
            .and_then(|v| serde_json::from_value::<ControllerInput>(v.clone()).ok());
        let game_action = item.get("game_action").and_then(|v| match v {
            serde_json::Value::String(id) => Some(id.clone()),
            serde_json::Value::Object(_) => Some(v.to_string()),
            _ => None,
        });
        if at_s.is_finite() && (input.is_some() || game_action.is_some()) {
            frames.push(ControllerKeyframe {
                at_s,
                input,
                game_action,
            });
        }
    }
    frames.sort_by(|a, b| a.at_s.total_cmp(&b.at_s));
    frames.into()
}

impl SimWorld {
    fn apply_controller_input(&mut self, input: ControllerInput) {
        if input.id == 1 && self.behavior.as_ref().is_some_and(|s| s.owns_partner()) {
            return;
        }
        if let Some(slot) = self.controllers.get_mut(usize::from(input.id)) {
            *slot = input;
        }
    }

    pub(super) fn apply_controller_keyframes(&mut self) {
        let now_s = self.physics.sim_time_s;
        while let Some(front) = self.controller_script.front() {
            if now_s + 1e-9 >= front.at_s {
                let kf = self.controller_script.pop_front().expect("checked front");
                if let Some(input) = kf.input {
                    self.apply_controller_input(input);
                }
                if let Some(id) = kf.game_action {
                    self.game_action(&id);
                }
            } else {
                break;
            }
        }
    }

    fn game_action(&mut self, id: &str) {
        if let Err(e) = self.physics.game_action(id) {
            eprintln!("[ozton-sim] Field action rejected: {e}");
        }
        self.last_score_ms = self.physics.sim_time_s * 1000. - 200.;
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

    pub(super) fn process_commands(&mut self, now_ms: f64) -> bool {
        let cmds = self.ipc.poll_commands();
        let received = !cmds.is_empty();
        let mut sample_scene = false;
        for cmd in cmds {
            match cmd {
                HubCommand::UsbWrite(bytes) => {
                    if self.physics.competition().flags & ozton_simulator::competition::DISABLED
                        != 0
                        && self.ipc.usb_input.len() + bytes.len() <= 8192
                    {
                        self.ipc.usb_input.extend(bytes);
                    }
                }
                HubCommand::SetCompetition(flags)
                    if self.waiting_for_route
                        && flags == ozton_simulator::competition::AUTONOMOUS =>
                {
                    self.auto_start = Some((
                        now_ms.round().max(360.0),
                        ozton_simulator::competition::RunMode::Autonomous,
                    ));
                }
                HubCommand::SetCompetition(flags) => self.switch(flags),
                HubCommand::RunMatch(timing) => {
                    self.begin_run();
                    self.auto_start = Some((
                        now_ms.round(),
                        ozton_simulator::competition::RunMode::Match(timing),
                    ));
                    self.update_competition();
                }
                HubCommand::SampleScene => sample_scene = true,
                HubCommand::PieceDrag(action) => self.physics.drag_piece(action),
                HubCommand::GameAction(id) => self.game_action(&id),
                HubCommand::Touch(x, y) => {
                    self.touch_queue.push_back(PendingTouch {
                        at_ms: now_ms,
                        x,
                        y,
                    });
                }
                HubCommand::ResetPose(x, y, h) => {
                    if let Err(error) = self.physics.reset_pose(x, y, h) {
                        self.ipc
                            .push_serial_slice(format!("Placement rejected: {error}\n").as_bytes());
                        continue;
                    }
                    self.start_pose = (x, y, h);
                    if let Some(session) = &mut self.behavior {
                        session.reset(self.physics.sim_time_s, &mut self.controllers);
                    }
                }
                HubCommand::SetSpeed(speed) => {
                    clock::set_speed_mode(speed);
                }
                HubCommand::Controller(input) => {
                    self.apply_controller_input(input);
                }
                HubCommand::LoadBehaviors(doc) => {
                    if let Some(session) = &mut self.behavior
                        && let Err(error) = session.replace(&doc, self.physics.sim_time_s)
                    {
                        self.ipc.push_serial_slice(
                            format!("Behavior update rejected: {error}\n").as_bytes(),
                        );
                    }
                }
                HubCommand::SetFidelity(fidelity) => {
                    self.physics.set_fidelity(fidelity);
                    self.stats_dirty = true;
                }
                HubCommand::RechargeBattery => {
                    self.physics.recharge_battery();
                    self.stats_dirty = true;
                }
                HubCommand::CoolMotors => {
                    self.physics.cool_motors();
                    self.stats_dirty = true;
                }
                HubCommand::ResetWorld => {
                    // The running firmware and IPC clocks stay monotonic across a
                    // field reset. Avoid replaying elapsed physics in realtime mode.
                    let elapsed = self.physics.sim_time_s;
                    let competition = self.physics.competition();
                    if let Err(error) = self.physics.reset_world(self.start_pose) {
                        self.ipc
                            .push_serial_slice(format!("Reset rejected: {error}\n").as_bytes());
                        continue;
                    }
                    if let Some(session) = &mut self.behavior {
                        session.reset(elapsed, &mut self.controllers);
                    }
                    self.physics.sim_time_s = elapsed;
                    self.physics.set_competition(competition);
                    self.last_truth_ms = now_ms - 16.0;
                    self.last_score_ms = now_ms - 200.0;
                    self.stats_dirty = true;
                }
                HubCommand::Quit => self.exit(),
            }
        }
        if sample_scene {
            let truth = self.physics.truth_snapshot(self.elapsed_us());
            self.ipc.send_live_scene(&self.physics, truth);
        }
        received
    }
}
