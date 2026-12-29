use ozton_simulator::{spec::SolverQuality, SimFidelity};

use super::{Form, Sim};

mod preset;
pub(super) use preset::Preset;

impl Sim {
    pub(super) fn quality_settings(&mut self, ui: &mut Form) {
        let initial = self.fidelity();
        let current = Preset::matching(initial);
        let mut selected = Preset::ALL
            .iter()
            .position(|&preset| preset == current.unwrap_or(self.practice.preset))
            .expect("all physics presets are listed");
        let mut chosen = current;
        let mut auto = false;
        let editable = self.can_edit_physics();
        ui.enabled(editable, |ui| {
            let custom = current.is_none().then_some("Custom");
            let labels = ["Fast auton", "Driving", "Std", "High", "Ultra"];
            if ui.named_slider("Physics preset", &mut selected, &labels, custom)
                || (current.is_none()
                    && ui.enabled_action(true, format!("Restore {}", self.practice.preset.name())))
            {
                chosen = Some(Preset::ALL[selected]);
            }
            if self.practice.fidelity.is_some() {
                auto = ui.enabled_action(true, "Use mode default");
            }
        });
        let mut settings = initial;
        if let Some(preset) = chosen {
            self.practice.preset = preset;
            settings = preset.physics();
        }
        impact(ui, settings);
        if !editable {
            ui.weak("Physics is fixed during timed runs.");
        }
        let f = &mut settings;
        ui.enabled(editable, |ui| {
            ui.heading("Solver");
            ui.toggle(&mut f.fast_dynamics, "Fast dynamics");
            let cadence = if f.fast_dynamics {
                format!(
                    "{}–{}",
                    f.contact_hz(),
                    SimFidelity::realistic().contact_hz()
                )
            } else {
                f.contact_hz().to_string()
            };
            ui.weak(format!(
                "{cadence} Hz · {} segments per band span",
                f.band_segments()
            ));
            if *f == SimFidelity::fast_auton() {
                ui.weak("Omits chain tension, roller inertia, heat and battery sag.");
            }
            let mut passes = f.solver_quality.iterations() as u8;
            if ui.row(|ui| {
                ui.label("Passes per update");
                ui.number(&mut passes, Some(1..=32), "")
            }) {
                f.solver_quality = SolverQuality::from_passes(passes).unwrap();
            }
            if f.fast_dynamics
                && usize::from(passes) < SimFidelity::driving().solver_quality.iterations()
            {
                ui.weak("Fewer than 10 passes can destabilize loaded joints.");
            }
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
        if auto {
            self.apply_fidelity(None);
        } else if *f != initial {
            self.apply_fidelity(Some(*f));
        }
    }
}

// Relative cost classes describe the work enabled, never sampled utilization.
fn impact(ui: &mut Form, f: SimFidelity) {
    let low = cost(f, f.contact_hz());
    let high = cost(f, SimFidelity::realistic().contact_hz());
    let estimate = if low == high {
        low.to_owned()
    } else {
        format!("{low}–{high}")
    };
    crate::theme::inspector_row(ui, "Estimated CPU", &estimate, true);
}

fn cost(f: SimFidelity, hz: usize) -> &'static str {
    let passes = f.solver_quality.iterations() * hz;
    if f.extra_contact_pass
        || f.extra_stabilization
        || f.link_collisions
        || passes > SolverQuality::Standard.iterations() * SimFidelity::realistic().contact_hz()
    {
        "High"
    } else if !f.fast_dynamics
        || passes > SolverQuality::Low.iterations() * SimFidelity::realistic().contact_hz()
        || !f.contact_recycling
        || !f.contact_clustering
    {
        "Medium"
    } else {
        "Low"
    }
}

#[cfg(test)]
mod tests {
    use super::{Sim, SimFidelity};
    use crate::sim::SimMode;
    #[test]
    fn driving_default_follows_mode_without_overwriting_custom_physics() {
        let mut sim = Sim::default();
        sim.mode = SimMode::Driver;
        assert_eq!(sim.fidelity(), SimFidelity::driving());
        sim.mode = SimMode::Autonomous;
        assert_eq!(sim.fidelity(), SimFidelity::realistic());
        sim.mode = SimMode::Match;
        sim.practice.timing.driver_s = 60;
        assert_eq!(sim.fidelity(), SimFidelity::driving());
        sim.practice.timing.driver_s = 0;
        assert_eq!(sim.fidelity(), SimFidelity::realistic());
        sim.apply_fidelity(Some(SimFidelity::fast_auton()));
        sim.mode = SimMode::Driver;
        assert_eq!(sim.fidelity(), SimFidelity::fast_auton());
        sim.practice.project_fidelity.sensor_noise = false;
        sim.apply_fidelity(None);
        assert_eq!(sim.fidelity(), sim.practice.project_fidelity);
    }
}
