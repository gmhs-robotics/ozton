//! Recorded port telemetry, series and event inspection.
use ozton_analysis::analysis;
use serde_json::Value;

use super::Replay;
use crate::{
    Form,
    log::{FieldValue, Session},
    scene, theme,
};

impl Replay {
    /// Telemetry, physics truth, motion KPIs, and Brain Smart Ports for the Field Telemetry rail tab.
    pub fn telemetry_inspector(
        &mut self,
        ui: &mut Form,
        s: &Session,
        layout: Option<scene::FieldLayout>,
    ) {
        let p = ui.p;
        if let Some(integrity) = s
            .recording_integrity
            .filter(|integrity| integrity.is_damaged())
        {
            ui.colored_label(p.yellow, "Recording recovered");
            ui.weak(format!(
                "{} discarded · {} trailing · {} invalid frames",
                integrity.discarded_bytes,
                integrity.trailing_bytes,
                integrity.rejected_frame_candidates
            ));
        }
        super::joints::show(ui, s, self.t);
        ui.row(|ui| {
            if let Some(status) = s.latest(s.competition_stream(), self.t) {
                let mode = match status.text("mode") {
                    "disabled" => ("Disabled", p.yellow),
                    "autonomous" => ("Autonomous", p.green),
                    "driver_control" => ("Driver Control", p.blue),
                    mode => (mode, p.muted),
                };
                ui.colored_label(mode.1, mode.0);
            }
            if s.streams.contains_key("ROBOT_POSE [source=fusion]") {
                ui.colored_label(p.accent, "Fused pose");
            }
            let registered = s.latest("LOCALIZATION_REGISTER", self.t).is_some();
            ui.colored_label(
                if registered { p.green } else { p.yellow },
                if registered {
                    "Registered"
                } else {
                    "Unregistered"
                },
            );
        });

        self.physics_truth_card(ui, s, layout);

        ui.card_section("Motion & Path", false, |ui| {
            self.motion_inspector(ui, s);
        });

        ui.card_section("Brain & Smart Ports", true, |ui| {
            self.brain_inspector(ui, s);
        });
    }

    /// Graphs, Events timeline, Raw streams, and Run report for the Field Logs rail tab.
    pub fn logs_and_graphs_inspector(&mut self, ui: &mut Form, s: &Session, report: &Value) {
        ui.text(&mut self.filter, "Filter series, events, or streams…");
        let filter = self.filter.to_lowercase();

        ui.card_section("Events", true, |ui| {
            let mut count = 0;
            for &idx in &s.event_indices {
                let r = &s.rows[idx];
                let title = analysis::event_title(r);
                if !filter.is_empty() && !title.to_lowercase().contains(&filter) {
                    continue;
                }
                count += 1;
                if ui.button(format!("{:.3}s  {title}", r.time.unwrap_or(0.0))) {
                    self.seek(r.time.unwrap_or(0.0));
                }
            }
            if count == 0 {
                ui.weak("No matching events.");
            }
        });

        ui.card_section("Pinned graphs", false, |ui| {
            ui.weak("Select numeric channels to plot.");
            for key in s
                .series
                .keys()
                .filter(|k| k.to_lowercase().contains(&filter))
            {
                let mut selected = self.pinned.contains(key);
                if ui.toggle(&mut selected, key) {
                    if selected {
                        self.pinned.push(key.clone());
                    } else {
                        self.pinned.retain(|p| p != key);
                    }
                }
            }
        });

        ui.card_section("Streams", false, |ui| {
            for key in s
                .streams
                .keys()
                .filter(|k| k.to_lowercase().contains(&filter))
                .take(self.record_limit)
            {
                if let Some(r) = s.latest(key, self.t) {
                    ui.collapsing(key, |ui| {
                        for (k, v) in r.fields() {
                            ui.label(format!("{k}: {v}"));
                        }
                    });
                }
            }
            if ui.button("Show more streams") {
                self.record_limit += 200;
            }
        });

        ui.card_section("Run JSON", false, |ui| crate::value_ui(ui, report));
    }

    fn brain_inspector(&mut self, ui: &mut Form, s: &Session) {
        let p = ui.p;
        let columns = 7;
        ui.table("port_grid", |ui| {
            for port in 1u8..=21 {
                let row = s
                    .port_streams
                    .get(&port)
                    .into_iter()
                    .flatten()
                    .filter_map(|k| s.latest(k, self.t))
                    .max_by(|a, b| a.time.unwrap_or(0.0).total_cmp(&b.time.unwrap_or(0.0)));
                let color = match row {
                    Some(r) if self.t - r.time.unwrap_or(self.t) > 1.0 => p.dim,
                    Some(r) if r.value("read_ok") == Some(FieldValue::Bool(false)) => p.red,
                    Some(r) if r.kind == "MOTOR" => p.blue,
                    Some(_) => p.green,
                    None => p.dimmer,
                };
                ui.colored_label(color, format!("{port:02}"));
                if port % columns == 0 {
                    ui.end_row();
                }
            }
        });
        for index in 0..4 {
            if let Some(r) = s.latest(&format!("LOCALIZATION_RANGE [index={index}]"), self.t) {
                let c = scene::range_color(&index.to_string());
                ui.colored_label(
                    gpui::Rgba {
                        r: c.r,
                        g: c.g,
                        b: c.b,
                        a: 1.,
                    },
                    format!(
                        "Range {index}: {} m · {}",
                        r.display("distance_m"),
                        r.text("status")
                    ),
                );
            }
        }
        for kind in ["BATTERY", "LOCALIZATION", "TRACKING_UPDATE", "MCL"] {
            if let Some(r) = s.latest(kind, self.t) {
                ui.collapsing(kind, |ui| {
                    for (k, v) in r.fields() {
                        ui.label(format!("{k}: {v}"));
                    }
                });
            }
        }
    }

    fn physics_truth_card(
        &mut self,
        ui: &mut Form,
        s: &Session,
        layout: Option<scene::FieldLayout>,
    ) {
        let p = ui.p;
        if let Some(tr) = crate::sim_events::sim_truth_at(s, self.t) {
            let est = scene::estimate_at(s, self.t).map(|pos| (pos.x, pos.y, pos.h));
            let score = crate::sim_events::override_score_at(s, self.t, layout);
            let section_title = if score.is_some() {
                "Physics truth & score"
            } else {
                "Physics truth"
            };
            ui.card_section(section_title, true, |ui| {
                if tr.colliding {
                    ui.colored_label(p.yellow, "Physical Contact (Wall / Goal)");
                }

                let err_pos_mm =
                    est.map(|(ex, ey, _)| ((ex - tr.pose.x).hypot(ey - tr.pose.y) * 1000.0) as f64);
                let err_h_deg = est.map(|(_, _, eh)| {
                    ((eh - tr.pose.heading).to_degrees() + 180.0).rem_euclid(360.0) - 180.0
                });

                ui.table("unified_sim_truth_grid", |ui| {
                    ui.label("True Pose");
                    ui.monospace(format!(
                        "({:.3}, {:.3}, {:.3}) m · {:.1}°",
                        tr.pose.x,
                        tr.pose.y,
                        tr.pose.z,
                        tr.pose.heading.to_degrees()
                    ));
                    ui.end_row();

                    ui.label("3D Attitude");
                    ui.monospace(format!(
                        "P {:+.1}° · R {:+.1}°",
                        tr.pose.pitch.to_degrees(),
                        tr.pose.roll.to_degrees()
                    ));
                    ui.end_row();

                    ui.label("Loc Error");
                    ui.monospace(match (err_pos_mm, err_h_deg) {
                        (Some(mm), Some(deg)) => format!("{mm:.1} mm · {deg:+.2}°"),
                        _ => "—".into(),
                    });
                    ui.end_row();

                    ui.label("Velocity");
                    ui.monospace(format!(
                        "fwd {:.2} · lat {:.2} m/s · {:.1}°/s",
                        tr.v_fwd_mps,
                        tr.v_right_mps,
                        tr.omega_radps.to_degrees()
                    ));
                    ui.end_row();

                    ui.label("Wheel Slip");
                    let slipping = tr.slip_left_mps.abs() > 0.08 || tr.slip_right_mps.abs() > 0.08;
                    let slip_text = format!(
                        "L {:+.2} · R {:+.2} m/s",
                        tr.slip_left_mps, tr.slip_right_mps
                    );
                    if slipping {
                        ui.colored_label(p.yellow, slip_text);
                    } else {
                        ui.monospace(slip_text);
                    }
                    ui.end_row();

                    let battery = s.latest("BATTERY", self.t).and_then(|row| {
                        Some((
                            row.num("volts")?,
                            row.num("current_a")?,
                            row.num("capacity")? * 100.0,
                        ))
                    });
                    if let Some((volts, amps, charge)) = battery {
                        ui.label("Battery");
                        ui.monospace(format!("{volts:.2} V · {amps:.1} A · {charge:.0}%"));
                        ui.end_row();
                    }

                    if let Some(pieces) = crate::sim_events::sim_pieces_at(s, self.t) {
                        ui.label("Field Pieces");
                        ui.monospace(format!("{} active", pieces.len()));
                        ui.end_row();
                    }
                });

                if let Some(sc) = score {
                    ui.separator();
                    theme::eyebrow(ui, "SCOREBOARD");
                    let is_skills = matches!(
                        sc.mode,
                        ozton_sim_core::MatchMode::CodingSkills
                            | ozton_sim_core::MatchMode::DriverSkills
                    );
                    if is_skills {
                        theme::compact_metric(ui, "Skills", &sc.skills_score.to_string(), p.accent);
                    } else {
                        ui.row(|ui| {
                            theme::compact_metric(
                                ui,
                                "Red Score",
                                &sc.red_score.to_string(),
                                p.red,
                            );
                            theme::compact_metric(
                                ui,
                                "Blue Score",
                                &sc.blue_score.to_string(),
                                p.blue,
                            );
                        });
                    }
                    if sc.red_auton_bonus > 0
                        || sc.blue_auton_bonus > 0
                        || sc.red_awp
                        || sc.blue_awp
                    {
                        ui.row(|ui| {
                            if sc.red_auton_bonus > 0 {
                                ui.colored_label(
                                    p.red,
                                    format!("Red Auton +{}", sc.red_auton_bonus),
                                );
                            }
                            if sc.blue_auton_bonus > 0 {
                                ui.colored_label(
                                    p.blue,
                                    format!("Blue Auton +{}", sc.blue_auton_bonus),
                                );
                            }
                            if sc.red_awp {
                                ui.colored_label(p.green, "Red AWP");
                            }
                            if sc.blue_awp {
                                ui.colored_label(p.green, "Blue AWP");
                            }
                        });
                    }
                    ui.monospace(format!(
                        "Placed {} pins · {} cups · Midfield R {} / B {}",
                        sc.placed_pins,
                        sc.placed_cups,
                        sc.red_midfield_robots,
                        sc.blue_midfield_robots
                    ));
                    if !sc.toggle_states.is_empty() {
                        ui.row(|ui| {
                            ui.label("Toggles:");
                            for (q, state) in &sc.toggle_states {
                                let (tag, col) = match state {
                                    ozton_sim_core::ToggleState::Red => ("R", p.red),
                                    ozton_sim_core::ToggleState::Blue => ("B", p.blue),
                                    ozton_sim_core::ToggleState::Neutral => ("N", p.yellow),
                                };
                                let short = match q.as_str() {
                                    "blue_north" => "N",
                                    "blue_east" => "E",
                                    "red_south" => "S",
                                    "red_west" => "W",
                                    other => other,
                                };
                                ui.colored_label(col, format!("{short}:{tag}"));
                            }
                        });
                    }
                }
            });
        }
    }
    fn motion_inspector(&mut self, ui: &mut Form, s: &Session) {
        let p = ui.p;
        let Some(id) = s.active_path_id(self.t) else {
            ui.label("Waiting for a firmware PATH_PLAN record.");
            return;
        };
        ui.heading(format!("Path {id}"));
        let plan = s.latest("PATH_PLAN", self.t);
        let tick = s
            .latest("PATH_TICK", self.t)
            .filter(|r| r.num("path_id") == Some(id as f64));
        let end = s
            .latest("PATH_END", self.t)
            .filter(|r| r.num("path_id") == Some(id as f64));
        if let Some(end) = end {
            let success = end.text("state") == "complete";
            ui.colored_label(
                if success { p.green } else { p.red },
                format!("{} {}", end.text("state"), end.text("reason")),
            );
        } else {
            ui.colored_label(p.accent, "Executing / awaiting completion");
        }
        if let Some(plan) = plan {
            if let (Some(length), Some(progress)) =
                (plan.num("length_m"), tick.and_then(|r| r.num("progress_m")))
            {
                ui.progress((progress / length.max(0.001)).clamp(0.0, 1.0) as f32);
            }
            if let Some(duration) = plan.num("duration_s") {
                ui.label(format!("Nominal duration: {duration:.3} s"));
            }
        }
        if let Some(tick) = tick {
            let items: Vec<_> = [
                ("Cross-track", "cross_m", 1000.0, "mm"),
                ("Pos error", "error_m", 1000.0, "mm"),
                (
                    "Heading err",
                    "heading_error_rad",
                    180.0 / std::f64::consts::PI,
                    "deg",
                ),
                ("Forward vel", "forward_mps", 1.0, "m/s"),
                ("Left req", "requested_left_mps", 1.0, "m/s"),
                ("Right req", "requested_right_mps", 1.0, "m/s"),
                ("Control dt", "dt_us", 0.001, "ms"),
            ]
            .into_iter()
            .filter_map(|(label, key, scale, unit)| {
                let value = tick.num(key)?;
                Some((label, format!("{:.2} {unit}", value * scale)))
            })
            .collect();
            ui.table("motion_kpis", |ui| {
                for (idx, (label, formatted)) in items.iter().enumerate() {
                    theme::compact_metric(ui, label, formatted, p.accent);
                    if idx % 2 == 1 {
                        ui.end_row();
                    }
                }
            });
        }
        ui.row(|ui| {
            for (label, keys) in [
                (
                    "Tracking error",
                    &[
                        "PATH_TICK.cross_m",
                        "PATH_TICK.error_m",
                        "PATH_TICK.heading_error_rad",
                    ][..],
                ),
                (
                    "Wheel commands",
                    &[
                        "PATH_TICK.requested_left_mps",
                        "PATH_TICK.requested_right_mps",
                        "PATH_TICK.left_mps",
                        "PATH_TICK.right_mps",
                    ][..],
                ),
                (
                    "Velocity",
                    &[
                        "PATH_TICK.forward_mps",
                        "PATH_TICK.lateral_mps",
                        "PATH_TICK.yaw_radps",
                    ][..],
                ),
            ] {
                if ui.button(label) {
                    self.pinned = keys
                        .iter()
                        .filter(|k| s.series.contains_key(**k))
                        .map(|k| (*k).to_owned())
                        .collect();
                }
            }
        });
        let reference = s.path_samples(id);
        ui.label(format!("{} recorded reference samples", reference.len()));
        let speed: Vec<[f64; 2]> = reference
            .iter()
            .filter_map(|r| Some([r.num("progress_m")?, r.num("speed_mps")?]))
            .collect();
        let actual: Vec<[f64; 2]> = s
            .streams
            .get("PATH_TICK")
            .into_iter()
            .flatten()
            .filter_map(|&i| s.rows.get(i))
            .filter(|r| r.time.is_some_and(|t| t <= self.t) && r.num("path_id") == Some(id as f64))
            .filter_map(|r| Some([r.num("progress_m")?, r.num("forward_mps")?.abs()]))
            .collect();
        if speed.len() > 1 || actual.len() > 1 {
            ui.weak("Speed vs distance · planned (blue), measured magnitude (green)");
            ui.plot(vec![(speed, p.blue), (actual, p.green)], None);
        }
    }
}
