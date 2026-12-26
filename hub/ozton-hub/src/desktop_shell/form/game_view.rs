//! A second camera on the active simulation. The game supplies its camera and
//! hit targets. Geometry, transforms and live samples come from the Field tab.
use super::*;
use crate::{desktop_shell::field_preview::FieldPreview, render3d::Camera3D};

const TARGET: u64 = u64::MAX - 2; // The other two preview targets belong to Behaviors.

#[derive(Default)]
pub(super) struct GameView {
    request: Option<(u64, Camera3D)>,
    scope: Option<u64>,
    preview: FieldPreview,
}

impl Form<'_, '_> {
    pub(crate) fn game_view(&mut self, camera: Camera3D) -> Option<Div> {
        let view = &mut self.fields.game;
        view.request = Some((self.scope, camera));
        if view.scope != Some(self.scope) {
            return None;
        }
        view.preview.viewport.poll(self.cx);
        if let Some(error) = view.preview.viewport.error.clone() {
            self.weak(error);
            return None;
        }
        let image = view.preview.viewport.image.as_ref()?;
        Some(div().absolute().inset_0().child(image.element()))
    }
}

impl Hub {
    pub(in crate::desktop_shell) fn sync_game_view(&mut self, p: Palette, cx: &mut Context<Self>) {
        let view = &mut self.fields.game;
        let request = view.request.take();
        let scope = request.as_ref().map(|(id, _)| *id);
        if view.scope != scope {
            view.preview.clear(TARGET, &self.scenes, cx);
            *view = GameView {
                scope,
                ..Default::default()
            };
        }
        let Some((_, camera)) = request else {
            return;
        };
        let Some(tab) = self
            .model
            .field
            .tabs
            .iter()
            .find(|tab| Some(tab.id) == self.model.field.active)
        else {
            return;
        };
        view.preview
            .update(tab, Some(camera), p, &mut self.scenes, TARGET);
    }
}
