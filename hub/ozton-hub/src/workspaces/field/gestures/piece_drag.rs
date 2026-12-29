use gpui::{Context, MouseButton, MouseMoveEvent, Pixels, Point};
use ozton_simulator::protocol::PieceDrag;

use super::{Hub, Source};

impl Hub {
    pub(super) fn begin_piece_drag(&mut self, id: u64, position: Point<Pixels>) -> bool {
        if self.live_override_details(id).is_none() {
            return false;
        }
        let Some(pane) = self.views.get_mut(&id) else {
            return false;
        };
        let Some((origin, step)) = pane.pick_ray(position) else {
            return false;
        };
        pane.piece_drag = true;
        pane.sim_popover_open = false;
        self.send_piece_drag(
            id,
            PieceDrag::Begin {
                origin: origin.as_dvec3().to_array(),
                step: step.as_dvec3().to_array(),
            },
        );
        true
    }

    pub(super) fn move_piece_drag(
        &mut self,
        id: u64,
        event: &MouseMoveEvent,
        cx: &mut Context<Self>,
    ) -> bool {
        let Some(pane) = self.views.get(&id).filter(|pane| pane.piece_drag) else {
            return false;
        };
        if event.pressed_button != Some(MouseButton::Left) || self.live_field_sim(id).is_none() {
            self.finish_piece_drag(id, cx);
        } else if let Some((origin, step)) = pane.pick_ray(event.position) {
            self.send_piece_drag(
                id,
                PieceDrag::Move {
                    origin: origin.as_dvec3().to_array(),
                    step: step.as_dvec3().to_array(),
                },
            );
        }
        true
    }

    pub(super) fn finish_piece_drag(&mut self, id: u64, cx: &mut Context<Self>) {
        if let Some(pane) = self.views.get_mut(&id) {
            if std::mem::take(&mut pane.piece_drag) {
                self.send_piece_drag(id, PieceDrag::End);
                cx.notify();
            }
        }
    }

    fn send_piece_drag(&self, id: u64, action: PieceDrag) {
        if let Some(tab) = self.model.field.tabs.iter().find(|tab| tab.id == id) {
            if let Source::Simulation(sim) = &tab.source {
                sim.drag_piece(action);
            }
        }
    }
}
