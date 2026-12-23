use Op::*;

use super::*;
pub(super) fn edit(
    ui: &mut Form,
    op: &mut Op,
    field: Option<&FieldSpec>,
    links: &[String],
    sources: &[(String, String)],
    preview: &mut preview::Preview,
) {
    match op {
        During { phase } => {
            ui.weak("Connect to When, or combine with another condition using And.");
            ui.row(|ui| {
                ui.choice(phase, Phase::Autonomous, "Autonomous");
                ui.choice(phase, Phase::Driver, "Driver");
            });
        }
        Stack { item } => {
            ui.weak(
                "Pin cycles colors. Flip turns the ends over. Swap changes which piece is on top.",
            );
            ui.weak("Connect Stack chain to the next Stack or to Release → Pieces.");
            preview.show_stack(ui, item);
            super::super::override_game::sequence_item(ui, item)
        }
        Group { profile, output } => {
            ui.weak("Reuse a condition and its inputs from another profile.");
            ui.menu(format!("Condition · {profile}/{output}"), |ui| {
                for (p, n) in sources {
                    if ui.button(format!("{p}/{n}")) {
                        *profile = p.clone();
                        *output = n.clone();
                    }
                }
            });
        }

        Region { .. } | Rect { .. } | Near { .. } | Approaching { .. } => {
            spatial::edit(ui, op, field, links, &preview.top)
        }
        Heading { degrees, tolerance } => {
            ui.row(|ui| {
                ui.number(degrees, None, "°");
                ui.label("Heading");
            });
            ui.row(|ui| {
                ui.number(tolerance, Some(0.0..=180.), "°");
                ui.label("Tolerance");
            });
        }
        Stationary { mps, deg_s } => {
            ui.number(mps, None, "m/s");
            ui.number(deg_s, None, "°/s");
        }
        Capture {
            link,
            center_m,
            half_m,
            dwell_s,
        } => {
            ui.weak("Input · release. All part centers must stay inside this body-local box.");
            ui.menu(
                format!(
                    "Frame · {}",
                    if link.is_empty() {
                        "Chassis"
                    } else {
                        link.as_str()
                    }
                ),
                |ui| {
                    ui.choice(link, String::new(), "Chassis");
                    for id in links {
                        ui.choice(link, id.clone(), id);
                    }
                },
            );
            for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
                ui.row(|ui| {
                    ui.number(&mut center_m[i], None, &format!("m {axis}"));
                    ui.number(&mut half_m[i], None, &format!("m half {axis}"));
                });
            }
            ui.number(dwell_s, None, "s held");
        }
        Contact { link } => {
            ui.weak("Input · release. Detect physical contact with the last released group.");
            spatial::select_link(ui, link, links)
        }
        Elapsed { seconds } | Cooldown { seconds } => {
            ui.number(seconds, None, "s");
        }
        Stable { seconds, jitter_s } => {
            ui.row(|ui| {
                ui.number(seconds, None, "s");
                ui.label("Continuous hold");
            });
            ui.row(|ui| {
                ui.number(jitter_s, None, "s");
                ui.label("Jitter (±)");
            });
        }
        Count { target } => {
            ui.row(|ui| {
                ui.number(target, None, "");
                ui.label("Rising edges");
            });
        }
        Sequence {
            items,
            order,
            weights,
        } => {
            ui.row(|ui| {
                for option in [Order::Ordered, Order::Shuffle, Order::Weighted] {
                    ui.choice(order, option, format!("{option:?}"));
                }
            });
            if items.is_empty() {
                ui.weak("Add a piece to start the sequence.")
            }
            if !items.is_empty() {
                preview.piece = preview.piece.min(items.len() - 1);
                ui.row(|ui| {
                    if ui.enabled_action(preview.piece > 0, "Previous") {
                        preview.piece -= 1;
                    }
                    ui.label(format!("{} / {}", preview.piece + 1, items.len()));
                    if ui.enabled_action(preview.piece + 1 < items.len(), "Next") {
                        preview.piece += 1;
                    }
                });
                preview.show_stack(ui, &items[preview.piece]);
            }
            let weighted = *order == Order::Weighted || !weights.is_empty();
            if weighted {
                weights.resize(items.len(), 1.)
            }
            let length = items.len();
            let mut reorder = None;
            let mut remove = None;
            for (i, item) in items.iter_mut().enumerate() {
                ui.scope(i, |ui| {
                    ui.section(format!("Piece {}", i + 1), false, |ui| {
                        super::super::override_game::sequence_item(ui, item);
                        if *order == Order::Weighted {
                            ui.number(&mut weights[i], None, "weight");
                        }
                        ui.row(|ui| {
                            if ui.enabled_action(i > 0, "Earlier") {
                                reorder = Some((i, i - 1))
                            }
                            if ui.enabled_action(i + 1 < length, "Later") {
                                reorder = Some((i, i + 1))
                            }
                            if ui.button("Remove piece") {
                                remove = Some(i)
                            }
                        });
                    });
                });
            }
            if let Some((i, j)) = reorder {
                items.swap(i, j);
                if weighted {
                    weights.swap(i, j);
                }
            }
            if let Some(i) = remove {
                items.remove(i);
                if i < weights.len() {
                    weights.remove(i);
                }
            }
            if ui.button("Add piece") {
                items.push(super::super::override_game::default_item(preview.west));
                if weighted {
                    weights.push(1.);
                }
            }
        }
        Curve { points, spread_mps } => curve::edit(ui, points, spread_mps, preview),
        Action {
            count,
            interval_s,
            timeout_s,
            per_entry,
        } => {
            ui.row(|ui| {
                let mut once = *count == 0;
                if ui.toggle(&mut once, "Play whole chain once") {
                    *count = if once { 0 } else { 1 };
                }
            });
            ui.row(|ui| {
                if *count > 0 {
                    ui.number(count, Some(1..=10000), "");
                    ui.label("Releases");
                }
            });
            ui.row(|ui| {
                ui.number(interval_s, Some(0.05..=3600.), "s");
                ui.label("Interval");
            });
            ui.row(|ui| {
                ui.number(timeout_s, None, "s");
                ui.label("Blocked timeout");
            });
            ui.toggle(per_entry, "Once per entry");
        }
        Assert { timeout_s, message } => {
            ui.row(|ui| {
                ui.number(timeout_s, None, "s");
                ui.label("Timeout");
            });
            ui.text(message, "Failure message");
        }
        Fail { message } => {
            ui.text(message, "Failure message");
        }
        Partner { axes, buttons } => {
            ui.weak("Driver only · overrides the partner pad");
            for (v, label) in axes
                .iter_mut()
                .zip(["Left X", "Left Y", "Right X", "Right Y"])
            {
                ui.number(v, Some(-127..=127), label);
            }
            ui.row(|ui| {
                ui.number(buttons, Some(0..=4095), "");
                ui.label("Button mask");
            });
        }
        Branch => ui.weak("Inputs · condition, true signal, false signal"),
        All | Any => ui.weak("Connect one or more condition outputs."),
        Edge | Not => ui.weak("Connect one condition output."),
    }
}
