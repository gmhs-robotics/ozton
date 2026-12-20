//! Recorded port telemetry, series and event inspection.
use egui_macroquad::egui as eg;
use ozton_analysis::analysis;
use serde_json::Value;

use super::Replay;
use crate::{log::Session, scene, theme};

impl Replay {
    pub fn inspector(&mut self, ui: &mut eg::Ui, s: &Session, report: &Value) {
        let p = theme::Palette::from_ui(ui);
        if let Some(tr) = crate::sim_events::sim_truth_at(s, self.t) {
            let est = scene::estimate_at(s, self.t).map(|pos| (pos.x, pos.y, pos.h));
            ui.collapsing("Physics truth, joints & score", |ui| {
                let status = if tr.colliding {
                    ("Physical Contact (Wall / Goal)", p.yellow)
                } else if (tr.comp_status & 0x01) != 0 {
                    ("Disabled (Calibrating / Ready)", p.yellow)
                } else if (tr.comp_status & 0x02) != 0 {
                    ("Running Autonomous", p.green)
                } else {
                    ("Running Driver Control", p.blue)
                };
                ui.colored_label(status.1, status.0);

                let err_pos_mm =
                    est.map(|(ex, ey, _)| ((ex - tr.pose.x).hypot(ey - tr.pose.y) * 1000.0) as f64);
                let err_h_deg = est.map(|(_, _, eh)| {
                    ((eh - tr.pose.heading).to_degrees() + 180.0).rem_euclid(360.0) - 180.0
                });

                eg::Grid::new("unified_sim_truth_grid")
                    .spacing([12.0, 4.0])
                    .show(ui, |ui| {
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
                        let slipping =
                            tr.slip_left_mps.abs() > 0.08 || tr.slip_right_mps.abs() > 0.08;
                        let slip_text = format!(
                            "L {:+.2} · R {:+.2} m/s",
                            tr.slip_left_mps, tr.slip_right_mps
                        );
                        if slipping {
                            ui.colored_label(p.yellow, eg::RichText::new(slip_text).monospace());
                        } else {
                            ui.monospace(slip_text);
                        }
                        ui.end_row();

                        ui.label("Battery & Air");
                        ui.monospace(format!(
                            "{:.2} V · {:.1} A · {:.0} PSI",
                            tr.battery_v, tr.battery_current_a, tr.pneumatic_psi
                        ));
                        ui.end_row();

                        if let Some(pieces) = crate::sim_events::sim_pieces_at(s, self.t) {
                            ui.label("Field Pieces");
                            ui.monospace(format!("{} active", pieces.len()));
                            ui.end_row();
                        }
                    });

                if let Some(joints) = crate::sim_events::sim_joints_at(s, self.t) {
                    if !joints.is_empty() {
                        ui.separator();
                        theme::eyebrow(ui, "ARTICULATED JOINTS");
                        eg::Grid::new("unified_sim_joints_grid")
                            .spacing([12.0, 4.0])
                            .show(ui, |ui| {
                                for j in &joints {
                                    ui.label(&j.id);
                                    if j.is_prismatic {
                                        ui.monospace(format!(
                                            "{:+.1} mm · {:+.0} mm/s",
                                            j.position * 1000.0,
                                            j.velocity * 1000.0
                                        ));
                                    } else {
                                        ui.monospace(format!(
                                            "{:+.1}° · {:+.0}°/s",
                                            j.position.to_degrees(),
                                            j.velocity.to_degrees()
                                        ));
                                    }
                                    ui.end_row();
                                }
                            });
                    }
                } else {
                    ui.monospace(format!(
                        "Mechanisms: Lift {:.0}° · Pivot {:.0}°",
                        tr.lift_deg, tr.pivot_deg
                    ));
                }

                if let Some(sc) = crate::sim_events::sim_score_at(s, self.t) {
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
                        ui.columns(2, |cols| {
                            theme::compact_metric(
                                &mut cols[0],
                                "Red Score",
                                &sc.red_score.to_string(),
                                p.red,
                            );
                            theme::compact_metric(
                                &mut cols[1],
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
                        ui.horizontal_wrapped(|ui| {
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
                        ui.horizontal_wrapped(|ui| {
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
                                ui.colored_label(
                                    col,
                                    eg::RichText::new(format!("{short}:{tag}")).monospace(),
                                );
                            }
                        });
                    }
                }
            });
        }
        let sections = ["Motion", "Brain", "Graphs", "Events", "Records", "Run"];
        eg::ComboBox::from_id_salt("telemetry_section")
            .selected_text(sections[self.tab])
            .show_ui(ui, |ui| {
                for (index, section) in sections.into_iter().enumerate() {
                    ui.selectable_value(&mut self.tab, index, section);
                }
            });
        if matches!(self.tab, 2..=4) {
            ui.add(
                eg::TextEdit::singleline(&mut self.filter)
                    .hint_text("Filter series, events, or records…"),
            );
        }
        let filter = self.filter.to_lowercase();
        eg::ScrollArea::vertical().show(ui, |ui| match self.tab {
            0 => self.motion_inspector(ui, s),
            1 => {
                theme::metric(ui, "Replay cursor", &format!("{:.3}s", self.t), p.accent);
                let registered = s.latest("LOCALIZATION_REGISTER", self.t).is_some();
                ui.colored_label(
                    if registered { p.green } else { p.yellow },
                    if registered {
                        "Field registered"
                    } else {
                        "Field position unregistered"
                    },
                );
                ui.heading("Smart ports");
                let columns = ((ui.available_width() + ui.spacing().item_spacing.x)
                    / (32.0 + ui.spacing().item_spacing.x))
                    .floor()
                    .clamp(1.0, 7.0) as u8;
                eg::Grid::new("port_grid")
                    .num_columns(usize::from(columns))
                    .show(ui, |ui| {
                        for port in 1u8..=21 {
                            let row = s
                                .port_streams
                                .get(&port)
                                .into_iter()
                                .flatten()
                                .filter_map(|k| s.latest(k, self.t))
                                .max_by(|a, b| {
                                    a.time.unwrap_or(0.0).total_cmp(&b.time.unwrap_or(0.0))
                                });
                            let color = match row {
                                Some(r) if self.t - r.time.unwrap_or(self.t) > 1.0 => p.dim,
                                Some(r) if r.text("read_ok") == "false" => p.red,
                                Some(r) if r.kind == "MOTOR" => p.blue,
                                Some(_) => p.green,
                                None => p.dimmer,
                            };
                            ui.add(
                                eg::Button::new(
                                    eg::RichText::new(format!("{port:02}")).color(color),
                                )
                                .fill(p.deep)
                                .stroke(eg::Stroke::new(1.0_f32, color))
                                .min_size(eg::vec2(32.0, 30.0)),
                            )
                            .on_hover_text(
                                row.map(|r| r.kind.clone()).unwrap_or("No telemetry".into()),
                            );
                            if port % columns == 0 {
                                ui.end_row();
                            }
                        }
                    });
                for kind in ["BATTERY", "LOCALIZATION", "TRACKING_UPDATE", "MCL"] {
                    ui.collapsing(kind, |ui| {
                        if let Some(r) = s.latest(kind, self.t) {
                            for (k, v) in &r.fields {
                                ui.label(format!("{k}: {v}"));
                            }
                        } else {
                            ui.label("No sample");
                        }
                    });
                }
                ui.heading("Measured ranges");
                for index in 0..4 {
                    if let Some(r) =
                        s.latest(&format!("LOCALIZATION_RANGE [index={index}]"), self.t)
                    {
                        let c = scene::range_color(&index.to_string());
                        ui.colored_label(
                            eg::Color32::from_rgb(
                                (c.r * 255.0) as u8,
                                (c.g * 255.0) as u8,
                                (c.b * 255.0) as u8,
                            ),
                            format!("{index}: {} m · {}", r.text("distance_m"), r.text("status")),
                        );
                    }
                }
            }
            2 => {
                ui.label("Select numeric channels to display in the timeline.");
                for key in s
                    .series
                    .keys()
                    .filter(|k| k.to_lowercase().contains(&filter))
                {
                    let mut selected = self.pinned.contains(key);
                    if ui.checkbox(&mut selected, key).changed() {
                        if selected {
                            self.pinned.push(key.clone());
                        } else {
                            self.pinned.retain(|p| p != key);
                        }
                    }
                }
            }
            3 => {
                for &idx in &s.event_indices {
                    let r = &s.rows[idx];
                    let title = analysis::event_title(r);
                    if !filter.is_empty() && !title.to_lowercase().contains(&filter) {
                        continue;
                    }
                    if ui
                        .button(format!("{:.3}  {title}", r.time.unwrap_or(0.0)))
                        .clicked()
                    {
                        self.seek(r.time.unwrap_or(0.0));
                    }
                }
            }
            4 => {
                for key in s
                    .streams
                    .keys()
                    .filter(|k| k.to_lowercase().contains(&filter))
                    .take(self.record_limit)
                {
                    if let Some(r) = s.latest(key, self.t) {
                        ui.collapsing(key, |ui| {
                            for (k, v) in &r.fields {
                                ui.label(format!("{k}: {v}"));
                            }
                        });
                    }
                }
                if ui.button("Show more streams").clicked() {
                    self.record_limit += 200;
                }
            }
            _ => crate::value_ui(ui, report),
        });
    }
    fn motion_inspector(&mut self, ui: &mut eg::Ui, s: &Session) {
        let p = theme::Palette::from_ui(ui);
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
                ui.add(
                    eg::ProgressBar::new((progress / length.max(0.001)).clamp(0.0, 1.0) as f32)
                        .text(format!("{progress:.3} / {length:.3} m")),
                );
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
            let col_w = ((ui.available_width() - 8.0) * 0.5).max(100.0);
            eg::Grid::new("motion_kpis")
                .num_columns(2)
                .spacing([6.0, 6.0])
                .min_col_width(col_w)
                .max_col_width(col_w)
                .show(ui, |ui| {
                    for (idx, (label, formatted)) in items.iter().enumerate() {
                        theme::compact_metric(ui, label, formatted, p.accent);
                        if idx % 2 == 1 {
                            ui.end_row();
                        }
                    }
                });
        }
        ui.horizontal_wrapped(|ui| {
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
                if ui.button(label).clicked() {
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
            ui.small("Speed vs distance · planned (blue), measured magnitude (green)");
            egui_plot::Plot::new("path_speed_progress")
                .height(145.0)
                .show(ui, |plot| {
                    plot.line(
                        egui_plot::Line::new(egui_plot::PlotPoints::from(speed)).color(p.blue),
                    );
                    plot.line(
                        egui_plot::Line::new(egui_plot::PlotPoints::from(actual)).color(p.green),
                    );
                });
        }
    }
}
