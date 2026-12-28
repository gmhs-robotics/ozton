use gpui_component::slider::{Slider, SliderState};

use super::*;
use crate::theme::ui_px;

pub(super) struct StepSlider {
    state: Entity<SliderState>,
    model: usize,
    observed: usize,
}

impl Form<'_, '_> {
    #[track_caller]
    pub fn step_slider(
        &mut self,
        label: impl ToString,
        selected: &mut usize,
        stops: &[&str],
    ) -> bool {
        self.named_slider(label, selected, stops, None)
    }

    #[track_caller]
    pub fn named_slider(
        &mut self,
        label: impl ToString,
        selected: &mut usize,
        stops: &[&str],
        override_label: Option<&str>,
    ) -> bool {
        if stops.len() < 2 {
            return false;
        }
        let label = label.to_string();
        let max_idx = stops.len() - 1;
        let current = (*selected).min(max_idx);
        let id = self.key(&label);
        self.fields.used.insert(id);
        let entry = self.fields.sliders.entry(id).or_insert_with(|| {
            let state = self.cx.new(|_| {
                SliderState::new()
                    .min(0.0)
                    .max(max_idx as f32)
                    .step(1.0)
                    .default_value(current as f32)
            });
            self.cx.observe(&state, |_, _, cx| cx.notify()).detach();
            StepSlider {
                state,
                model: current,
                observed: current,
            }
        });
        let state = entry.state.clone();
        let raw = state.read(self.cx).value().end();
        let observed = (raw.round() as isize).clamp(0, max_idx as isize) as usize;
        let mut changed = false;
        if self.enabled && observed != entry.observed {
            entry.observed = observed;
            if *selected != observed {
                *selected = observed;
                self.fields.changed = true;
                changed = true;
            }
        } else if entry.model != current {
            entry.observed = current;
            state.update(self.cx, |s, cx| {
                s.set_value(current as f32, self.window, cx)
            });
        }
        entry.model = *selected;

        let p = self.p;
        let enabled = self.enabled;
        let active_idx = (*selected).min(max_idx);
        let active_label = override_label.unwrap_or(stops[active_idx]);

        let header = div()
            .flex()
            .items_center()
            .justify_between()
            .w_full()
            .text_size(ui_px(12.))
            .child(div().text_color(p.dim).child(label.clone()))
            .child(
                div()
                    .font_family(crate::theme::mono_font())
                    .font_weight(FontWeight::MEDIUM)
                    .text_color(if enabled { p.text } else { p.dim })
                    .child(active_label.to_owned()),
            );

        let track = div()
            .w_full()
            .px_1()
            .when(!enabled, |el| el.opacity(0.46))
            .child(
                Slider::new(&state)
                    .horizontal()
                    .disabled(!enabled)
                    .accessibility_label(label)
                    .bg(p.accent)
                    .text_color(p.on_action),
            );

        let labels_row = div()
            .flex()
            .items_center()
            .justify_between()
            .w_full()
            .children(stops.iter().enumerate().map(|(i, stop)| {
                let is_active = override_label.is_none() && i == active_idx;
                div()
                    .text_size(ui_px(10.))
                    .font_family(crate::theme::mono_font())
                    .text_color(if is_active { p.text } else { p.dim })
                    .font_weight(if is_active {
                        FontWeight::SEMIBOLD
                    } else {
                        FontWeight::NORMAL
                    })
                    .child((*stop).to_owned())
            }));

        self.push(
            div()
                .flex()
                .flex_col()
                .w_full()
                .gap_1()
                .child(header)
                .child(track)
                .child(labels_row),
        );
        changed
    }
}
