use gpui::{prelude::*, *};

use super::view::heading;
use crate::{
    shell::Hub,
    theme::Palette,
    ui::{Button, ButtonSize},
};
impl Hub {
    pub(super) fn pair_phones(&self, mut body: Div, p: Palette, cx: &Context<Self>) -> Div {
        let state = &self.model.calibration;
        let runs = state.dataset.runs();
        let pending = state.dataset.pending_cameras();
        if !pending.is_empty() {
            body = body.child(heading(
                "Pair iPhone recordings with their real runs".into(),
                p,
            ));
        }
        for (index, path) in pending.iter().enumerate() {
            let mut choices = div().flex().flex_wrap().gap_2();
            for (i, run) in runs
                .iter()
                .enumerate()
                .filter(|(_, r)| !r.simulation && r.camera_path().is_none())
            {
                let camera = path.clone();
                choices = choices.child(
                    Button::Secondary
                        .component_sized(
                            ("pair-camera", index * runs.len() + i),
                            ButtonSize::Sm,
                            true,
                            p,
                        )
                        .child(format!(
                            "Pair with {}",
                            run.path.file_name().unwrap_or_default().to_string_lossy()
                        ))
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            if let Some(root) = hub.model.root().map(std::path::PathBuf::from) {
                                hub.model.calibration.process(
                                    root,
                                    Vec::new(),
                                    Some((i, camera.clone())),
                                );
                            }
                            cx.notify();
                        })),
                );
            }
            let camera = path.clone();
            body = body
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(
                            div().min_w_0().flex_1().truncate().child(
                                path.file_name()
                                    .unwrap_or_default()
                                    .to_string_lossy()
                                    .into_owned(),
                            ),
                        )
                        .child(
                            Button::Quiet
                                .component_sized(("dismiss-camera", index), ButtonSize::Sm, true, p)
                                .child("Remove")
                                .on_click(cx.listener(move |hub, _, _, cx| {
                                    hub.model.calibration.dataset.dismiss_camera(&camera);
                                    cx.notify();
                                })),
                        ),
                )
                .child(choices);
        }

        body
    }
}
