use gpui::{prelude::*, *};
use ozton_simulator::{physics::PHYSICS_TICK, SimSpeed};

use crate::{render3d::Viewport, sim::Sim, theme::Palette};

pub(super) fn overlay(viewport: &Viewport, sim: Option<&Sim>, p: Palette) -> Div {
    let mut panel = div()
        .absolute()
        .left_3()
        .when_else(
            sim.is_some(),
            |panel| panel.top(crate::theme::ui_px(68.)),
            |panel| panel.bottom_3(),
        )
        .max_w_full()
        .bg(p.panel)
        .px_2()
        .py_1()
        .text_sm()
        .text_color(p.text);
    if let Some(frame) = &viewport.stats {
        let cadence = viewport.cadence.frame_seconds().map_or_else(
            || "Renderer idle".to_owned(),
            |seconds| {
                format!(
                    "{:.0} render FPS · {:.1} ms/frame",
                    1.0 / seconds,
                    seconds * 1000.0
                )
            },
        );
        let peak = viewport
            .cadence
            .peak()
            .map_or_else(String::new, |interval| {
                format!(" · {:.1} ms peak", interval.as_secs_f64() * 1000.0)
            });
        let [width, height] = frame.size;
        let worker_ms = frame.worker_time.as_secs_f64() * 1000.0;
        panel = panel
            .child(div().child(format!("{cadence}{peak}")))
            .child(div().child(format!(
                "{worker_ms:.1} ms render worker · {width} × {height} px"
            )))
            .child(div().child(format!(
                "{} triangles · {} draw calls",
                frame.draws.triangles, frame.draws.calls
            )));
    } else {
        panel = panel.child(div().child("Awaiting scene frame"));
    }
    if let Some(sim) = sim {
        panel = panel.child(
            div()
                .mt_1()
                .pt_1()
                .border_t_1()
                .border_color(p.border)
                .children(physics(sim)),
        );
    }
    panel
}

fn physics(sim: &Sim) -> Vec<Div> {
    let Some(stats) = sim.live_stats() else {
        return vec![div().child("Awaiting live physics timing")];
    };
    let nominal_hz = 1.0 / PHYSICS_TICK.as_secs_f64();
    let actual_hz = f64::from(stats.realtime_ratio) * nominal_hz;
    let scale = match sim.speed.to_protocol() {
        SimSpeed::Realtime => Some(1.0),
        SimSpeed::Scaled(scale) => Some(scale),
        SimSpeed::Sprint => None,
    };
    let pace = scale.map_or_else(
        || format!("{actual_hz:.0} physics ticks/s · Sprint"),
        |scale| format!("{actual_hz:.0} / {:.0} physics ticks/s", nominal_hz * scale),
    );
    let mut lines = vec![
        div().child(pace),
        div().child(format!("{:.2}× real time", stats.realtime_ratio)),
    ];
    if stats.sim_step_us > 0.0 {
        let step_ms = f64::from(stats.sim_step_us) / 1000.0;
        let budget = scale.map_or_else(String::new, |scale| {
            let budget_ms = 1000.0 / (nominal_hz * scale);
            format!(" / {budget_ms:.2} ms budget")
        });
        lines.push(div().child(format!("{step_ms:.2} ms/tick avg{budget}")));
    }
    lines
}
