use gpui::{div, prelude::*, px};

use super::*;

impl Editor {
    pub fn selected_stack(&self) -> bool {
        self.nodes()
            .iter()
            .any(|node| node.id == self.selected && matches!(node.op, Op::Stack { .. }))
    }

    pub fn stack_form(&mut self, ui: &mut Form) {
        let Some(Op::Stack { item }) = self
            .draft
            .profiles
            .get_mut(&self.name)
            .and_then(|profile| {
                profile
                    .nodes
                    .iter_mut()
                    .find(|node| node.id == self.selected)
            })
            .map(|node| &mut node.op)
        else {
            return;
        };
        ui.row(|ui| {
            ui.choice(&mut self.preview.stack_loader, false, "Stack");
            ui.choice(&mut self.preview.stack_loader, true, "Loader");
        });
        if self.preview.stack_loader {
            ui.weak("Raised loader · inward →");
        }
        if let Some(error) = &self.preview.side.error {
            ui.colored_label(ui.p.danger, error);
        }
        if serde_json::from_value::<DropPlan>(item.clone())
            .is_ok_and(|plan| plan.cup || plan.pin.is_some())
        {
            let image = self.preview.side.image.as_ref();
            ui.push(
                div().flex().justify_center().child(
                    div()
                        .relative()
                        .size(px(180.))
                        .flex_none()
                        .bg(ui.p.deep)
                        .when_some(image, |view, image| {
                            view.child(div().absolute().inset_0().child(image.element()))
                        }),
                ),
            );
        }
        override_game::sequence_item(ui, item);
    }
}

impl Preview {
    pub(super) fn stack_scene(
        &mut self,
        scenes: &mut Scenes,
        assets: &crate::models::Assets,
        pieces: &[scene::DynamicPiece],
        background: gpui::Rgba,
    ) {
        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = -min;
        for piece in pieces {
            let center = scene::ground(piece.x_m, piece.y_m, piece.z_m);
            min = min.min(center);
            max = max.max(center);
        }
        let target = (min + max) * 0.5;
        let camera = Camera3D {
            position: target + Vec3::new(0.65, 0.35, 1.),
            target,
            up: Vec3::Y,
            projection: Projection::Orthographics,
            fovy: (max - min).length() + 0.23,
            aspect: Some(1.),
            ..Default::default()
        };
        self.side
            .submit(scenes, u64::MAX - 1, [384; 2], 1., background, || {
                set_camera(
                    &camera,
                    Effects {
                        detail: true,
                        ..Default::default()
                    },
                );
                assets.draw_field_dynamic(pieces);
            });
    }
}
