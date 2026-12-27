use gpui::{prelude::*, *};

use crate::{
    shell::{
        commands::{Command, SessionCommand},
        Hub,
    },
    sim::{SimMode, SimulationCommand as SimAction},
    theme::{ui_px, Palette},
    ui::{icons::icon, Button},
    workspaces::field::Source,
};
impl Hub {
    pub(in crate::shell) fn driver_bar(
        &mut self,
        id: u64,
        p: Palette,
        w: &Window,
        cx: &Context<Self>,
    ) -> Div {
        let model = &mut self.model;
        let blocked = model.root().is_none()
            || model.deployment.busy()
            || model.terminal.busy()
            || model.sim_building();
        let Some(tab) = model.field.tab_mut(id) else {
            return div();
        };
        let Source::Simulation(sim) = &mut tab.source else {
            return div();
        };
        let has_brain = tab.replay.brain_screen.frame_height().is_some();
        let error = sim.take_pending_error();
        let pad = sim.pads.label(&model.gamepads, 0);
        let width = f32::from(w.viewport_size().width) / model.prefs.ui_scale();
        let status = if sim.building() {
            sim.build_stage_label()
        } else if sim.finishing() {
            "Saving recording…".into()
        } else if !sim.running() && blocked {
            if model.project.is_none() {
                "Open a project to drive".into()
            } else {
                "Waiting for build".into()
            }
        } else if let Some(stats) = sim.status().and_then(|s| s.stats) {
            format!(
                "{}  ·  {:.1} Wh used  ·  {:.2}×",
                model.project.as_ref().map_or(&sim.route, |p| &p.name),
                stats.battery_energy_wh,
                stats.realtime_ratio
            )
        } else {
            model.project.as_ref().map_or_else(
                || sim.route.clone(),
                |p| format!("{}  ·  {}", p.name, sim.route),
            )
        };
        let info = div()
            .flex_1()
            .min_w_0()
            .overflow_hidden()
            .flex()
            .flex_col()
            .child(
                div()
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_size(ui_px(15.))
                    .truncate()
                    .child(status),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .text_size(ui_px(14.))
                    .text_color(p.muted)
                    .child(icon("controller", p.muted))
                    .child(div().min_w_0().truncate().child(pad)),
            );
        let mut bar = div()
            .flex()
            .items_center()
            .flex_none()
            .flex_wrap()
            .gap_2()
            .px_3()
            .py_2()
            .border_t_1()
            .border_color(p.border)
            .bg(p.panel)
            .when(width >= 820. || !sim.running(), |row| row.child(info));
        let action = |label: &'static str, kind: Button, enabled: bool, command: SimAction| {
            kind.component((label, id), enabled, p)
                .h(ui_px(44.))
                .text_size(ui_px(15.))
                .child(label)
                .on_click(cx.listener(move |hub, _, window, cx| {
                    hub.focus.focus(window, cx);
                    hub.dispatch(
                        Command::Session(id, SessionCommand::Simulation(command)),
                        window,
                        cx,
                    );
                }))
        };
        if sim.building_host() {
            bar = bar.child(action(
                "Cancel build",
                Button::Secondary,
                true,
                SimAction::CancelBuild,
            ));
        } else if sim.running() {
            if has_brain {
                let kind = if self.brain.is_hidden(id) {
                    Button::Secondary
                } else {
                    Button::Selected
                };
                bar = bar.child(
                    kind.component(("driver-brain", id), true, p)
                        .h(ui_px(44.))
                        .child("Brain")
                        .on_click(cx.listener(move |hub, _, w, cx| {
                            hub.dispatch(Command::ToggleBrainOverlay(id), w, cx);
                        })),
                );
            }
            if sim.mode != SimMode::Match {
                let driving = sim.is_driver_active();
                bar = bar
                    .child(action(
                        if driving { "Disable" } else { "Driver" },
                        Button::Primary,
                        true,
                        SimAction::SetMode(if driving {
                            SimMode::Disabled
                        } else {
                            SimMode::Driver
                        }),
                    ))
                    .child(action(
                        "Reset robot",
                        Button::Secondary,
                        true,
                        SimAction::ResetRobot,
                    ))
                    .child(action(
                        "Reset field",
                        Button::Secondary,
                        true,
                        SimAction::ResetField,
                    ))
                    .when(width >= 820., |bar| {
                        bar.child(action(
                            "Recharge",
                            Button::Secondary,
                            true,
                            SimAction::Recharge,
                        ))
                        .child(action(
                            "Cool",
                            Button::Secondary,
                            true,
                            SimAction::Cool,
                        ))
                    });
            }
            bar = bar.child(action(
                "Stop",
                Button::Secondary,
                true,
                SimAction::Stop { setup_again: true },
            ));
        } else if !sim.locked() {
            if sim.mode == SimMode::Match {
                bar = bar.child(action(
                    "Start timed run",
                    Button::Secondary,
                    !blocked,
                    SimAction::Start,
                ));
            }
            {
                bar = bar.child(action(
                    "Start driver",
                    Button::Primary,
                    !blocked,
                    SimAction::StartDriver,
                ));
            }
        }
        if let Some(error) = error {
            model.fail(error);
        }
        bar.child(
            Button::Secondary
                .component(("exit-driver", id), true, p)
                .h(ui_px(44.))
                .text_size(ui_px(15.))
                .child(icon("minimize", p.text))
                .child("Exit fullscreen")
                .on_click(cx.listener(|hub, _, w, cx| hub.toggle_driver_view(w, cx))),
        )
    }
}
