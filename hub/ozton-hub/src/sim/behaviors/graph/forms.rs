use std::collections::HashMap;

use gpui::{Context, Div, Window};

use super::*;
use crate::{shell::Hub, theme::Palette, ui::form::Fields};

impl Editor {
    pub(crate) fn node_forms(
        &mut self,
        palette: Palette,
        fields: &mut Fields,
        window: &mut Window,
        cx: &mut Context<Hub>,
    ) -> HashMap<String, Div> {
        let sources = self
            .draft
            .profiles
            .iter()
            .filter(|(name, _)| **name != self.name)
            .flat_map(|(name, profile)| {
                profile
                    .nodes
                    .iter()
                    .filter(|node| node.op.group_condition())
                    .map(move |node| (name.clone(), node.id.clone()))
            })
            .collect::<Vec<_>>();
        let Some(profile) = self.draft.profiles.get_mut(&self.name) else {
            return HashMap::new();
        };
        let field = self.field.as_ref().map(|(_, field)| field);
        let mut inactive_preview = preview::Preview::default();
        inactive_preview.west = self.preview.west;
        inactive_preview
            .top
            .image
            .clone_from(&self.preview.top.image);
        profile
            .nodes
            .iter_mut()
            .map(|node| {
                let preview = if node.id == self.selected {
                    &mut self.preview
                } else {
                    &mut inactive_preview
                };
                let scope = ("behavior-node", &self.name, &node.id);
                let mut form = Form::new(scope, palette, fields, window, cx);
                inspector::edit(
                    self.game,
                    &mut form,
                    &mut node.op,
                    field,
                    &self.links,
                    &sources,
                    preview,
                );
                (node.id.clone(), form.finish())
            })
            .collect()
    }

    pub(crate) fn set_card_height(&mut self, id: String, height: f32) -> bool {
        if self
            .view
            .card_heights
            .get(&id)
            .is_some_and(|old| (*old - height).abs() < 0.5)
        {
            return false;
        }
        self.view.card_heights.insert(id, height);
        if self.view.arrange_when_measured
            && self
                .nodes()
                .iter()
                .all(|node| self.view.card_heights.contains_key(&node.id))
        {
            self.view.arrange_when_measured = false;
            self.arrange();
        } else if self.view.auto_fit && !self.view.dragging() {
            self.fit();
        }
        true
    }
}
