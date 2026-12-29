use gpui::{div, prelude::*};

use super::*;

impl Editor {
    pub fn selected_item(&self) -> bool {
        self.nodes()
            .iter()
            .any(|node| node.id == self.selected && matches!(node.op, Op::GameItem { .. }))
    }
}

pub(in crate::sim::behaviors) fn edit_item(
    game: ozton_simulator::games::ProjectGame,
    preview: &mut Preview,
    ui: &mut Form,
    item: &mut serde_json::Value,
) {
    let Some(node) = game.item_node() else {
        return;
    };
    ui.row(|ui| {
        ui.choice(&mut preview.release_preview, false, node.label);
        ui.choice(&mut preview.release_preview, true, "Release");
    });
    if preview.release_preview {
        ui.weak("Release · inward →");
    }
    if let Some(error) = &preview.side.error {
        ui.colored_label(ui.p.danger, error);
    }
    if (node.validate)(item).is_ok() {
        let image = preview.side.image.as_ref();
        ui.push(
            div().flex().justify_center().child(
                div()
                    .relative()
                    .size(crate::theme::ui_px(156.))
                    .flex_none()
                    .bg(ui.p.deep)
                    .when_some(image, |view, image| {
                        view.child(div().absolute().inset_0().child(image.element()))
                    }),
            ),
        );
    }
    (node.edit)(ui, item);
}

impl Preview {
    pub(super) fn item_scene(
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
            position: target + Vec3::Z,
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
