use eframe::egui as eg;
use egui_plot::{Plot, Points, VLine};

use super::{Alignment, Event, ReferenceView, ReplayCursor, comparison, coverage, nearest};
use crate::{
    companion::{Camera, ReferenceTrace},
    theme::Palette,
};

impl ReferenceView {
    pub(in crate::desktop_field) fn inspect(
        &mut self,
        ui: &mut eg::Ui,
        camera: &Camera,
        cursor: Option<&ReplayCursor>,
    ) {
        ui.collapsing("Tripod robot reference", |ui| {
            if let Some(sample) = camera.current_reference() {
                ui.label(format!(
                    "Tag {} · {:.3} m right · {:.3} m forward",
                    sample.tag_id, sample.x_m, sample.y_m
                ));
                ui.label(format!(
                    "{:.1}° · quality {:.0}% · {:.2} px RMS",
                    sample.heading_rad.to_degrees(),
                    sample.confidence * 100.0,
                    sample.reprojection_rmse_px
                ));
            } else {
                ui.label("No current robot fix");
            }

            let Some(shared) = self.trace.clone() else {
                ui.label("Lock a tripod and observe the chassis tag on the phone.");
                return;
            };
            let trace = shared.lock().expect("reference trace lock poisoned");
            let (Some(first), Some(last)) = (trace.samples.front(), trace.samples.back()) else {
                return;
            };
            let range = trace.elapsed(first)..=trace.elapsed(last);
            let replay = cursor.map(|cursor| cursor.key);
            if self.selected_lock.as_deref() != Some(&last.lock_id) || self.selected_replay != replay {
                self.start = None;
                self.end = None;
                self.selected_replay = replay;
                self.selected_lock = Some(last.lock_id.clone());
                self.time = *range.start();
            }

            ui.label(format!(
                "{} captured samples · {:.1}–{:.1} s",
                trace.samples.len(), range.start(), range.end()
            ));
            let Some(cursor) = cursor else {
                ui.label("Open the matching SD replay to compare against MCL.");
                return;
            };
            ui.separator();
            ui.label(format!("{} · {:.3} s", cursor.title, cursor.time));
            ui.label("Match two shared motion events using the camera trace and the SD replay cursor.");
            self.time = self.time.clamp(*range.start(), *range.end());
            let selection = trace_plot(ui, &trace, self.time, cursor, self.start.zip(self.end));
            if let Some(time) = selection {
                self.time = time.clamp(*range.start(), *range.end());
            }
            ui.add(eg::Slider::new(&mut self.time, range).text("Camera s").max_decimals(3));
            let event = nearest(&trace, self.time).map(|sample| Event {
                camera: trace.elapsed(sample),
                log: cursor.time,
            });
            ui.horizontal(|ui| {
                if ui.add_enabled(event.is_some(), eg::Button::new("Set first")).clicked() {
                    self.start = event;
                }
                if ui.add_enabled(event.is_some(), eg::Button::new("Set second")).clicked() {
                    self.end = event;
                }
                if ui.button("Clear").clicked() {
                    self.start = None;
                    self.end = None;
                }
            });
            for (name, event) in [("First", self.start), ("Second", self.end)] {
                if let Some(event) = event {
                    ui.label(format!("{name} · camera {:.3} s · SD {:.3} s", event.camera, event.log));
                }
            }
            let Some((start, end)) = self.start.zip(self.end) else {
                return;
            };
            let Some(align) = Alignment::new(start, end) else {
                ui.label("Choose events at least one second apart in the same order on both recordings.");
                return;
            };
            ui.label(format!(
                "Camera coverage {:.0}% · camera/SD clock ratio {:.4}",
                coverage(&trace, &align) * 100.0, align.scale()
            ));
            if let Some(([dx, dy, dh], sample, dt)) =
                comparison(&trace, &align, &cursor.session, cursor.time)
            {
                ui.label(format!(
                    "Camera − MCL · right {dx:+.3} m · forward {dy:+.3} m · heading {:+.1}°",
                    dh.to_degrees()
                ));
                ui.label(format!(
                    "Position difference {:.3} m · sample offset {:+.0} ms · quality {:.0}%",
                    dx.hypot(dy), dt * 1_000.0, sample.confidence * 100.0
                ));
            } else {
                ui.label("No paired MCL and camera samples at this replay time.");
            }
        });
    }
}

fn trace_plot(
    ui: &mut eg::Ui,
    trace: &ReferenceTrace,
    selected: f64,
    cursor: &ReplayCursor,
    anchors: Option<(Event, Event)>,
) -> Option<f64> {
    let palette = Palette::from_ui(ui);
    let series = |axis: fn(&crate::companion::RobotReference) -> f32| {
        trace.samples.iter().map(|sample| [trace.elapsed(sample), f64::from(axis(sample))]).collect::<Vec<_>>()
    };
    let plot = Plot::new("tripod_trace")
        .height(130.0)
        .legend(egui_plot::Legend::default())
        .show(ui, |plot| {
            plot.points(Points::new(series(|sample| sample.x_m)).name("Right (m)").color(palette.blue));
            plot.points(Points::new(series(|sample| sample.y_m)).name("Forward (m)").color(palette.green));
            plot.vline(VLine::new(selected).color(palette.text));
            if let Some(time) = anchors.and_then(|(start, end)| Alignment::new(start, end))
                .and_then(|alignment| alignment.camera_time(cursor.time))
            {
                plot.vline(VLine::new(time).color(palette.accent).name("SD cursor"));
            }
            plot.pointer_coordinate().map(|point| point.x)
        });
    plot.response.clicked().then_some(plot.inner).flatten()
}
