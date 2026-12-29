use gpui::Context;
use ozton_simulator::games::{
    override_game::{
        loaders::{DropPlan, Lift, Loader},
        LoaderId,
    },
    FieldControl,
};

use super::Hub;
use crate::{
    replay::DriverSide,
    sim::field_actions::{LoadEdit, SimFieldKey},
    workspaces::field::Source,
};

#[derive(Clone, Copy)]
pub(crate) enum CameraCommand {
    Fit,
    Orbit(emath::Vec2),
    Reset,
    Overview,
    TopDown,
    Top(bool),
    Follow,
    FollowPhone,
    DriverSide(DriverSide),
    ToggleOrthographic,
    Focus(glam::Vec3),
    ToggleScoring,
}

#[derive(Clone, Copy)]
pub(crate) enum SimFieldCommand {
    Shortcut(SimFieldKey),
    ToggleLift(Loader),
    SetLift(Loader, Lift),
    EditLoad(LoaderId, LoadEdit),
    Select(crate::scene::FieldPickTarget, bool),
    CancelPending(Loader),
    Drop(Loader),
    SendPlan(LoaderId, Option<DropPlan>),
}

impl Hub {
    pub(in crate::shell) fn dispatch_camera(&mut self, id: u64, action: CameraCommand) {
        if matches!(action, CameraCommand::FollowPhone) {
            if let Some(tab) = self.model.field.tab_mut(id) {
                if let Source::Camera(view) = &mut tab.source {
                    view.toggle_follow(&mut tab.replay);
                    if let Some(pane) = self.views.get_mut(&id) {
                        pane.dirty = true;
                    }
                }
            }
            return;
        }
        if matches!(action, CameraCommand::ToggleScoring) {
            if let Some(r) = self.model.replay(id) {
                r.scoring ^= true;
            }
            if let Some(view) = self.views.get_mut(&id) {
                view.dirty = true;
            }
            return;
        }

        self.camera(id, |replay, bounds, field| match action {
            CameraCommand::Fit => replay.fit_view(),
            CameraCommand::Orbit(angle) => {
                replay.begin_navigation(bounds, field);
                let mut pivot = glam::Vec3::ZERO;
                replay.orbit(angle, &mut pivot);
            }
            CameraCommand::Reset => replay.reset_camera(),
            CameraCommand::Overview => replay.field_overview(),
            CameraCommand::TopDown => {
                replay.field_overview();
                replay.top = true;
            }
            CameraCommand::Top(top) => replay.top = top,
            CameraCommand::Follow => replay.toggle_robot_follow(),
            CameraCommand::DriverSide(side) => replay.driver_view(side),
            CameraCommand::ToggleOrthographic => replay.orthographic ^= true,
            CameraCommand::Focus(target) => {
                replay.begin_navigation(bounds, field);
                replay.follow = false;
                replay.pan = target;
            }
            CameraCommand::ToggleScoring | CameraCommand::FollowPhone => unreachable!(),
        });
    }

    pub(super) fn dispatch_sim_field(
        &mut self,
        id: u64,
        action: SimFieldCommand,
        cx: &mut Context<Self>,
    ) -> bool {
        match action {
            SimFieldCommand::Shortcut(action) => {
                let result = self.model.field.tab_mut(id).and_then(|tab| {
                    let Source::Simulation(sim) = &mut tab.source else {
                        return None;
                    };
                    if sim.running() && tab.replay.follow_live {
                        sim.handle_override_key(action)
                    } else {
                        None
                    }
                });
                let Some((outcome, loader_id)) = result else {
                    return false;
                };
                if let Some(pane) = self.views.get_mut(&id) {
                    pane.sim_selected = Some(crate::scene::FieldPickTarget::Loader(loader_id));
                    pane.dirty = true;
                }
                self.apply_field_action_outcome(outcome);
            }
            SimFieldCommand::SetLift(loader, lift) => {
                self.run_sim_field_action(id, |sim| sim.send_override_lift(loader, lift), cx)
            }
            SimFieldCommand::EditLoad(station, edit) => {
                self.run_sim_field_action(id, |sim| sim.edit_override_load(station, edit), cx)
            }
            SimFieldCommand::Select(target, open_popover) => {
                self.select_sim_field_target(id, target, open_popover, cx)
            }
            SimFieldCommand::ToggleLift(loader) => {
                self.run_sim_field_action(id, |sim| sim.toggle_override_loader(loader), cx)
            }
            SimFieldCommand::CancelPending(loader) => {
                self.run_sim_field_action(id, |sim| sim.cancel_override_pending(loader), cx)
            }
            SimFieldCommand::Drop(loader) => {
                self.run_sim_field_action(id, |sim| sim.drop_override_plan(Some(loader)), cx)
            }
            SimFieldCommand::SendPlan(station, Some(plan)) => {
                let Some(tab) = self.model.field.tab_mut(id) else {
                    return false;
                };
                let Source::Simulation(sim) = &mut tab.source else {
                    return false;
                };
                if !sim.running() || !tab.replay.follow_live {
                    return false;
                }
                sim.activate_control(&FieldControl {
                    id: station.zone_id(),
                    point_m: [0.0; 3],
                    label: String::new(),
                    readout: None,
                    hint: String::new(),
                    payload: serde_json::json!(plan).to_string(),
                });
            }
            SimFieldCommand::SendPlan(_, None) => return false,
        }
        true
    }
}
