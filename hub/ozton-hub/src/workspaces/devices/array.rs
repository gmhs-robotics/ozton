//! Paired iPhone publisher cards and Combined Multi-iPhone Array fusion controls.
use gpui::{prelude::*, *};
use gpui_component::{checkbox::Checkbox, Disableable as _};

use super::status_pill;
use crate::{
    companion::{self, fusion},
    shell::{
        commands::{Command, DeviceCommand},
        Hub,
    },
    theme::{mono_font, ui_px, Palette},
    ui::{icons::icon, Button, ButtonSize, Card},
};

impl Hub {
    pub(super) fn iphone_publishers_row(
        &self,
        phones: &std::collections::BTreeMap<String, bool>,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let publishers = self.model.field.publishers();
        let devices = &self.model.field.devices;
        let locked_selection = devices.is_recording() || devices.is_fusing();

        let ids = phones
            .keys()
            .chain(publishers.keys())
            .collect::<std::collections::BTreeSet<_>>();
        let container = div().flex().flex_col().gap_2p5().px_4().py_3p5().child(
            div()
                .flex()
                .items_center()
                .justify_between()
                .gap_2()
                .child(
                    div()
                        .text_size(ui_px(12.5))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.text)
                        .child(format!("iPhones ({})", ids.len())),
                )
                .child(
                    div()
                        .text_size(ui_px(11.5))
                        .text_color(p.dim)
                        .child("Check 2+ iPhones to combine into a fused array"),
                ),
        );

        let mut list = div().flex().flex_col().gap_2();
        let idle = companion::Camera::default();
        for (idx, publisher) in ids.into_iter().enumerate() {
            let online = phones.get(publisher).copied().unwrap_or(true);
            let camera = publishers.get(publisher).unwrap_or(&idle);
            let selected = devices.is_selected(publisher);
            let active = camera.active();
            let stale_pose = camera
                .pose
                .as_ref()
                .is_none_or(|sample| sample.received.elapsed() >= companion::STALE_AFTER);
            let recording = camera.recording_enabled();
            let reference = camera.current_reference();

            let (state_text, state_color) = if recording {
                ("Recording", p.red)
            } else if !online {
                ("Offline", p.dim)
            } else if active && !stale_pose {
                ("Active", p.green)
            } else if active {
                ("Stale", p.yellow)
            } else {
                ("Connected", p.green)
            };

            let lock_text = match reference {
                Some(r) => format!("Tag {} locked", r.tag_id),
                None => "No AprilTag lock".to_owned(),
            };
            let lock_color = if reference.is_some() { p.green } else { p.dim };

            let pose_text = match reference {
                Some(r) => format!(
                    "X {:.3} m · Y {:.3} m · {:.1}° · {:.0}% conf · {:.2} px RMSE",
                    r.x_m,
                    r.y_m,
                    r.heading_rad.to_degrees(),
                    r.confidence * 100.0,
                    r.reprojection_rmse_px
                ),
                None if !online => "Saved on this Hub".to_owned(),
                None => match &camera.pose {
                    Some(sample) => format!(
                        "Cam ({:.2}, {:.2}) m · {:.0}° — waiting for robot tag",
                        sample.value.x_m,
                        sample.value.y_m,
                        sample.value.heading_rad.to_degrees()
                    ),
                    None => "Connected — waiting for pose stream".to_owned(),
                },
            };

            let pub_for_toggle = publisher.clone();
            let pub_for_open = publisher.clone();
            let pub_for_removal = publisher.clone();

            list = list.child(
                Card::new(p)
                    .child(
                        div()
                            .flex()
                            .flex_wrap()
                            .items_center()
                            .justify_between()
                            .gap_3()
                            .px_3p5()
                            .py_2p5()
                            .bg(p.bg)
                            .child(
                                div()
                                    .flex_1()
                                    .min_w(ui_px(240.))
                                    .flex()
                                    .items_start()
                                    .gap_2p5()
                                    .child(
                                        Checkbox::new(("devices-phone-check", idx))
                                            .checked(selected)
                                            .disabled(locked_selection || (!active && !selected))
                                            .accessibility_label(format!(
                                                "Include {publisher} in fused array"
                                            ))
                                            .on_change(cx.listener(move |hub, _, window, cx| {
                                                hub.dispatch(
                                                    Command::Device(DeviceCommand::ToggleCamera(
                                                        pub_for_toggle.clone(),
                                                    )),
                                                    window,
                                                    cx,
                                                );
                                            })),
                                    )
                                    .child(
                                        div()
                                            .flex_1()
                                            .min_w_0()
                                            .flex()
                                            .flex_col()
                                            .gap_1()
                                            .child(
                                                div()
                                                    .flex()
                                                    .flex_wrap()
                                                    .items_center()
                                                    .gap_2()
                                                    .child(
                                                        div()
                                                            .text_size(ui_px(13.))
                                                            .font_weight(FontWeight::SEMIBOLD)
                                                            .text_color(p.text)
                                                            .child(format!(
                                                                "iPhone · {}",
                                                                publisher
                                                                    .get(..8)
                                                                    .unwrap_or(publisher)
                                                            )),
                                                    )
                                                    .child(status_pill(state_text, state_color, p))
                                                    .when(active && online, |row| {
                                                        row.child(status_pill(
                                                            lock_text, lock_color, p,
                                                        ))
                                                    }),
                                            )
                                            .child(
                                                div()
                                                    .font_family(mono_font())
                                                    .text_size(ui_px(11.5))
                                                    .text_color(p.muted)
                                                    .truncate()
                                                    .child(pose_text),
                                            ),
                                    ),
                            )
                            .child(
                                Button::Secondary
                                    .component_sized(
                                        ("devices-phone-open", idx),
                                        ButtonSize::Sm,
                                        active,
                                        p,
                                    )
                                    .child(icon("field", p.accent))
                                    .child("Open in Field")
                                    .on_click(cx.listener(move |hub, _, w, cx| {
                                        hub.focus.focus(w, cx);
                                        hub.dispatch(
                                            Command::Device(DeviceCommand::OpenPhone(
                                                pub_for_open.clone(),
                                            )),
                                            w,
                                            cx,
                                        );
                                    })),
                            )
                            .when(phones.contains_key(publisher), |row| {
                                row.child(
                                    Button::Quiet
                                        .component_sized(
                                            ("remove-phone", idx),
                                            ButtonSize::Sm,
                                            !recording,
                                            p,
                                        )
                                        .label("Revoke")
                                        .on_click(cx.listener(move |hub, _, window, cx| {
                                            hub.dispatch(
                                                Command::Device(DeviceCommand::RemovePhone(
                                                    pub_for_removal.clone(),
                                                )),
                                                window,
                                                cx,
                                            );
                                        })),
                                )
                            }),
                    )
                    .into_div(),
            );
        }

        container.child(list)
    }

    pub(super) fn iphone_combined_array_row(&self, p: Palette, cx: &Context<Self>) -> Div {
        let field = &self.model.field;
        let devices = &field.devices;
        let selected = fusion::normalize_selection(&devices.selected_cameras);
        let is_recording = devices.is_recording();
        let is_fusing = devices.is_fusing();
        let has_project = field.companion_project().is_some();
        let listener_running = field.listener().is_some();

        let mut panel = div().flex().flex_col().gap_3().px_4().py_3p5().child(
            div()
                .flex()
                .flex_wrap()
                .items_center()
                .justify_between()
                .gap_2()
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(icon("layers", p.accent))
                        .child(
                            div()
                                .text_size(ui_px(13.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.text)
                                .child("Combined Multi-iPhone Array"),
                        ),
                )
                .child(status_pill(
                    format!("{} selected", selected.len()),
                    if selected.len() >= 2 { p.accent } else { p.dim },
                    p,
                )),
        );

        if selected.len() < 2 {
            panel = panel.child(
                div()
                    .text_size(ui_px(12.5))
                    .text_color(p.muted)
                    .child("Select 2 or more iPhones above to view a live fused field pose, open a combined Field viewport, or record and fuse synchronized .log runs."),
            );
        } else {
            let fused = fusion::fuse_cameras(field.publishers(), &selected);
            let (lock_badge, lock_color, readout_line, contrib_line) = match &fused {
                Some(f) => {
                    let count = f.contributors.len();
                    let badge = format!("{count}/{} cameras locked", f.total_selected);
                    let color = if count >= 2 { p.green } else { p.yellow };
                    let readout = format!(
                        "X {:.3} m · Y {:.3} m · Heading {:.1}° · Quality {:.0}% · {:.2} px RMSE",
                        f.x_m,
                        f.y_m,
                        f.heading_rad.to_degrees(),
                        f.confidence * 100.0,
                        f.reprojection_rmse_px
                    );
                    let contrib = format!("Contributing: {}", f.contributors.join(", "));
                    (badge, color, readout, contrib)
                }
                None => (
                    format!("0/{} cameras locked", selected.len()),
                    p.dim,
                    "Waiting for at least one selected iPhone to lock onto the robot AprilTag."
                        .to_owned(),
                    format!("Selected: {}", selected.join(", ")),
                ),
            };

            panel = panel.child(
                div()
                    .flex()
                    .flex_col()
                    .gap_1p5()
                    .p_3()
                    .rounded_lg()
                    .bg(p.bg)
                    .border_1()
                    .border_color(p.border)
                    .child(
                        div()
                            .flex()
                            .flex_wrap()
                            .items_center()
                            .justify_between()
                            .gap_2()
                            .child(
                                div()
                                    .text_size(ui_px(12.))
                                    .font_weight(FontWeight::SEMIBOLD)
                                    .text_color(p.text)
                                    .child("Live Fused Robot Pose"),
                            )
                            .child(status_pill(lock_badge, lock_color, p)),
                    )
                    .child(
                        div()
                            .font_family(mono_font())
                            .text_size(ui_px(12.5))
                            .text_color(if fused.is_some() { p.text } else { p.muted })
                            .child(readout_line),
                    )
                    .child(
                        div()
                            .text_size(ui_px(11.5))
                            .text_color(p.dim)
                            .child(contrib_line),
                    ),
            );

            let selected_for_view = selected.clone();
            let can_record = listener_running && has_project && !is_fusing;

            let record_btn = if is_fusing {
                Button::Secondary
                    .component("devices-combined-fusing", false, p)
                    .child(icon("layers", p.muted))
                    .child("Fusing recordings…")
            } else if is_recording {
                Button::Destructive
                    .component("devices-combined-stop", true, p)
                    .child(icon("stop", p.on_danger))
                    .child("Stop & Fuse Recording")
                    .on_click(cx.listener(|hub, _, window, cx| {
                        hub.dispatch(
                            Command::Device(DeviceCommand::StopCombinedRecording),
                            window,
                            cx,
                        );
                    }))
            } else {
                Button::Primary
                    .component("devices-combined-start", can_record, p)
                    .child(icon("record", p.on_action))
                    .child("Start Combined Recording")
                    .on_click(cx.listener(|hub, _, window, cx| {
                        hub.dispatch(
                            Command::Device(DeviceCommand::StartCombinedRecording),
                            window,
                            cx,
                        );
                    }))
            };

            let open_combined_btn = Button::Secondary
                .component("devices-open-combined-field", true, p)
                .child(icon("field", p.accent))
                .child("Open Combined View in Field")
                .on_click(cx.listener(move |hub, _, w, cx| {
                    hub.focus.focus(w, cx);
                    hub.dispatch(
                        Command::Device(DeviceCommand::OpenPhoneArray(selected_for_view.clone())),
                        w,
                        cx,
                    );
                }));

            panel = panel.child(
                div()
                    .flex()
                    .flex_wrap()
                    .items_center()
                    .gap_2()
                    .child(record_btn)
                    .child(open_combined_btn),
            );
        }

        if let Some(err) = &devices.last_fusion_error {
            panel = panel.child(
                div()
                    .text_size(ui_px(12.))
                    .text_color(p.red)
                    .child(format!("Fusion error: {err}")),
            );
        }

        if let Some(path) = &devices.last_fused_recording {
            let path_for_open = path.clone();
            let path_menu = path.clone();
            let display = path
                .file_name()
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_else(|| path.display().to_string());
            panel = panel.child(
                div()
                    .on_mouse_down(
                        MouseButton::Right,
                        cx.listener(move |hub, event: &MouseDownEvent, w, cx| {
                            cx.stop_propagation();
                            hub.open_recording_menu(&path_menu, event.position, w, cx);
                        }),
                    )
                    .flex()
                    .flex_wrap()
                    .items_center()
                    .justify_between()
                    .gap_2()
                    .px_3()
                    .py_2()
                    .rounded_md()
                    .bg(p.bg)
                    .border_1()
                    .border_color(p.border)
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .text_size(ui_px(12.))
                            .text_color(p.muted)
                            .child(icon("check", p.green))
                            .child(format!("Last fused recording: {display}")),
                    )
                    .child(
                        Button::Quiet
                            .component("devices-open-last-fused", true, p)
                            .child(icon("record", p.accent))
                            .child("Open in Field")
                            .on_click(cx.listener(move |hub, _, window, cx| {
                                hub.dispatch(
                                    Command::LoadRecording(path_for_open.clone()),
                                    window,
                                    cx,
                                );
                            })),
                    ),
            );
        }

        panel
    }
}
