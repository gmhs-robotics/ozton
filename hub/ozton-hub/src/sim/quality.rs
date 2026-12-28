use gpui::{prelude::*, *};
use ozton_sim_core::{spec::SolverQuality, SimFidelity};

use super::{Form, Sim};
use crate::{render3d::Effects, replay::Replay, theme::ui_px};

const NAMES: [&str; 5] = ["Low", "Medium", "Standard", "High", "Ultra"];

#[derive(Clone, Copy, PartialEq, Eq)]
struct Quality {
    physics: SimFidelity,
    graphics: Effects,
}

impl Quality {
    fn preset(i: usize) -> Self {
        let mut f = if i == 0 {
            SimFidelity::fast_auton()
        } else {
            SimFidelity::realistic()
        };
        f.solver_quality = SolverQuality::ALL[i];
        f.roller_inertia = i >= 2;
        f.link_collisions = i >= 3;
        f.extra_contact_pass = i == 4;
        f.extra_stabilization = i == 4;
        let graphics = Effects {
            high_quality: i >= 3,
            detail: i >= 3,
            shadows: i >= 3,
            reflections: i == 4,
            full_cad: i == 4,
        };
        Self {
            physics: f,
            graphics,
        }
    }

    fn matching(self) -> Option<usize> {
        (0..NAMES.len()).find(|&i| self == Self::preset(i))
    }
}

impl Sim {
    pub(super) fn quality_settings(&mut self, ui: &mut Form, replay: &mut Replay) {
        let mut settings = Quality {
            physics: self.practice.fidelity,
            graphics: replay.effects,
        };
        let current = settings.matching();
        let mut selected = current.or(self.practice.preset).unwrap_or(2);
        let editable = self.can_edit_physics();
        ui.enabled(editable, |ui| {
            let custom = current.is_none().then_some("Custom");
            let moved = ui.named_slider("Quality preset", &mut selected, &NAMES, custom);
            let restore =
                ui.enabled_action(custom.is_some(), format!("Restore {}", NAMES[selected]));
            if moved || restore {
                settings = Quality::preset(selected);
            }
        });
        self.practice.preset = Some(selected);
        impact(ui, settings);
        if !editable {
            ui.weak("Physics is fixed during timed runs.");
        }
        let f = &mut settings.physics;
        ui.enabled(editable, |ui| {
            ui.heading("Solver");
            let mut passes = f.solver_quality.iterations() as u8;
            if ui.row(|ui| {
                ui.label("Passes per ms");
                ui.number(&mut passes, Some(1..=32), "")
            }) {
                f.solver_quality = SolverQuality::from_passes(passes).unwrap();
            }
            ui.weak("1–32 passes. Fewer passes can change motion and contacts.");
            ui.toggle(&mut f.extra_contact_pass, "Extra contact iteration");
            ui.toggle(&mut f.extra_stabilization, "Extra joint stabilization");
            ui.toggle(&mut f.warmstart_joints, "Reuse joint impulses");
            ui.toggle(&mut f.contact_clustering, "Group nearby contacts");
            ui.toggle(&mut f.contact_recycling, "Reuse contact points");
            ui.separator();
            ui.heading("Drivetrain & mechanisms");
            ui.toggle(&mut f.chain_tension, "Chain tension");
            ui.toggle(&mut f.link_collisions, "Individual link collisions");
            ui.toggle(&mut f.roller_inertia, "Omni roller inertia");
            ui.toggle(&mut f.wheel_slip, "Wheel slip");
            ui.toggle(&mut f.drag_and_stiction, "Friction & drag");
            ui.separator();
            ui.heading("Electronics");
            ui.toggle(&mut f.sensor_noise, "Sensor noise");
            ui.toggle(&mut f.motor_current_limit, "Current limits");
            ui.toggle(&mut f.thermal_simulation, "Motor heat");
            ui.toggle(&mut f.battery_simulation, "Battery drain & sag");
            if !f.thermal_simulation || !f.battery_simulation {
                ui.weak("Disabling heat cools motors. Disabling battery drain restores charge.");
            }
        });
        self.apply_fidelity(*f);
        ui.separator();
        ui.heading("Graphics");
        let g = &mut settings.graphics;
        ui.toggle(&mut g.high_quality, "Studio lighting");
        ui.toggle(&mut g.detail, "Surface detail");
        ui.toggle(&mut g.shadows, "Shadows");
        ui.toggle(&mut g.reflections, "Reflections");
        ui.toggle(&mut g.full_cad, "Full CAD geometry");
        ui.toggle(&mut replay.show_statistics, "Render statistics");
        replay.effects = *g;
    }
}

// Relative cost classes describe the work enabled, never sampled utilization.
fn impact(
    ui: &mut Form,
    Quality {
        physics: f,
        graphics: g,
    }: Quality,
) {
    let cpu = if f.extra_contact_pass
        || f.extra_stabilization
        || f.link_collisions
        || f.solver_quality.iterations() > 8
    {
        2
    } else if f.solver_quality.iterations() > 4
        || f.roller_inertia
        || f.chain_tension
        || !f.contact_recycling
        || !f.contact_clustering
    {
        1
    } else {
        0
    };
    let gpu = if g.full_cad || g.shadows {
        2
    } else if g.high_quality || g.reflections || g.detail {
        1
    } else {
        0
    };
    let p = ui.p;
    ui.weak("Estimated impact");
    ui.push(
        div()
            .flex()
            .gap_2()
            .w_full()
            .children([("CPU", cpu), ("GPU", gpu)].map(|(name, level)| {
                div()
                    .flex()
                    .flex_col()
                    .flex_1()
                    .gap_1()
                    .bg(p.raised)
                    .rounded_md()
                    .p_2()
                    .child(
                        div()
                            .flex()
                            .justify_between()
                            .text_size(ui_px(11.))
                            .child(name)
                            .child(["Low", "Medium", "High"][level]),
                    )
                    .child(div().flex().gap_1().children((0..3).map(|i| {
                        div().flex_1().h(ui_px(4.)).rounded_sm().bg(if i <= level {
                            p.accent
                        } else {
                            p.border
                        })
                    })))
            })),
    );
}

#[cfg(test)]
mod tests {
    use super::{Quality, SolverQuality};
    #[test]
    fn custom_includes_physics_and_graphics() {
        for i in 0..5 {
            let mut q = Quality::preset(i);
            assert_eq!(q.matching(), Some(i));
            q.graphics.shadows ^= true;
            assert_eq!(q.matching(), None);
            q = Quality::preset(i);
            q.physics.solver_quality = SolverQuality::from_passes(7).unwrap();
            assert_eq!(q.matching(), None);
        }
    }
}
