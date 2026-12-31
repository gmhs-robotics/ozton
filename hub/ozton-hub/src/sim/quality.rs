pub(super) use ozton_simulator::spec::PhysicsQuality as Preset;
use ozton_simulator::{
    spec::{PhysicsDetail, PhysicsResolution},
    SimFidelity,
};

use super::{Form, Sim};

impl Sim {
    pub(super) fn set_quality(&mut self, quality: Preset) {
        let mut settings = self.fidelity();
        settings.set_quality(quality);
        self.apply_fidelity(Some(settings));
    }

    pub(super) fn quality_settings(&mut self, ui: &mut Form) {
        let initial = self.fidelity();
        let mut settings = initial;
        let mut selected = settings.quality as usize;
        let editable = self.can_edit_physics();
        let mut reset = false;
        ui.heading("Physics quality");
        ui.enabled(editable, |ui| {
            let custom = settings
                .is_custom()
                .then(|| format!("{} · Custom", settings.quality.name()));
            if ui.named_slider(
                "Preset",
                &mut selected,
                &Preset::ALL.map(Preset::name),
                custom.as_deref(),
            ) {
                settings.set_quality(Preset::ALL[selected]);
            }
        });
        ui.weak(match settings.quality {
            Preset::Performance => "Screen large batches with coarser bands.",
            Preset::Low => "Keep eight segments per span at 250 Hz.",
            Preset::Realtime => "Targets 1× on typical drives. Run speed is adjustable.",
            Preset::High => "Check fast mechanisms and close clearances.",
            Preset::Ultra => "Resolve impacts every millisecond.",
        });
        if let Some(stats) = self.live_stats() {
            crate::theme::inspector_row(
                ui,
                "Measured speed",
                &format!("{:.2}×", stats.realtime_ratio),
                true,
            );
            crate::theme::inspector_row(
                ui,
                "Physics per 1 ms tick",
                &format!("{:.0} µs", stats.sim_step_us),
                true,
            );
        }
        if !editable {
            ui.weak("Physics is fixed during timed runs.");
        }
        ui.enabled(editable, |ui| {
            ui.separator();
            ui.heading("Simulation detail");
            detail_controls(ui, &mut settings);
            if settings.resolution.is_some()
                && ui.enabled_action(true, format!("Restore {} detail", settings.quality.name()))
            {
                settings.resolution = None;
            }
            ui.card_section("Physics experiments", !settings.models_enabled(), |ui| {
                model_controls(ui, &mut settings);
            });
            if self.practice.fidelity.is_some() {
                ui.separator();
                reset = ui.enabled_action(true, "Use project default");
            }
        });
        if reset {
            self.apply_fidelity(None);
        } else if settings != initial {
            self.apply_fidelity(Some(settings));
        }
        if reset || settings != initial {
            // The preset is drawn before its individual controls.
            ui.window.request_animation_frame();
        }
    }
}

fn detail_controls(ui: &mut Form, settings: &mut SimFidelity) {
    let mut detail = settings.resolution();
    let original = detail;
    let rates = PhysicsDetail::ALL.map(|q| format!("{} Hz", 1000 / q.interval_ms()));
    slider(ui, "Contact rate", &mut detail.contacts, rates);
    let iterations = PhysicsDetail::ALL.map(|solver| {
        PhysicsResolution { solver, ..detail }
            .solver_iterations()
            .to_string()
    });
    slider(ui, "Solver substeps", &mut detail.solver, iterations);
    slider(
        ui,
        "Segments per band span",
        &mut detail.bands,
        PhysicsDetail::ALL.map(|q| q.band_segments().to_string()),
    );
    if detail != original {
        settings.resolution = (detail != settings.quality.resolution()).then_some(detail);
    }
}

fn slider(ui: &mut Form, label: &str, value: &mut PhysicsDetail, labels: [String; 4]) {
    let mut selected = *value as usize;
    if ui.step_slider(label, &mut selected, &labels.each_ref().map(String::as_str)) {
        *value = PhysicsDetail::ALL[selected];
    }
}

fn model_controls(ui: &mut Form, f: &mut SimFidelity) {
    ui.separator();
    ui.heading("Traction & mechanisms");
    ui.toggle(&mut f.drag_and_stiction, "Friction & drag");
    ui.separator();
    ui.heading("Power & sensors");
    ui.toggle(&mut f.motor_current_limit, "Current limits");
    ui.toggle(&mut f.thermal_simulation, "Motor heat");
    ui.toggle(&mut f.battery_simulation, "Battery drain & sag");
    ui.toggle(&mut f.sensor_noise, "Sensor noise");
    if !f.thermal_simulation || !f.battery_simulation {
        ui.weak("Turning off heat cools motors. Turning off battery drain restores charge.");
    }
    if !f.models_enabled() {
        ui.weak("Disabled effects stay off when you change presets.");
        if ui.enabled_action(true, "Enable all effects") {
            *f = SimFidelity {
                quality: f.quality,
                resolution: f.resolution,
                ..Default::default()
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use ozton_simulator::SimFidelity;

    use super::Sim;
    use crate::sim::SimMode;
    #[test]
    fn driver_and_autonomous_share_realtime_and_keep_project_overrides() {
        let mut sim = Sim::default();
        sim.mode = SimMode::Driver;
        assert_eq!(sim.fidelity().quality, super::Preset::Realtime);
        sim.speed = crate::sim::SimSpeed::Fast2x;
        sim.set_quality(super::Preset::Performance);
        sim.set_quality(super::Preset::Realtime);
        assert!(sim.speed == crate::sim::SimSpeed::Fast2x);
        sim.apply_fidelity(None);
        assert_eq!(sim.fidelity(), SimFidelity::realistic());
        sim.mode = SimMode::Autonomous;
        assert_eq!(sim.fidelity(), SimFidelity::realistic());
        sim.mode = SimMode::Match;
        sim.practice.timing.driver_s = 60;
        assert_eq!(sim.fidelity(), SimFidelity::realistic());
        sim.practice.timing.driver_s = 0;
        assert_eq!(sim.fidelity(), SimFidelity::realistic());
        sim.apply_fidelity(Some(SimFidelity::ultra()));
        sim.mode = SimMode::Driver;
        assert_eq!(sim.fidelity(), SimFidelity::ultra());
        sim.practice.project_fidelity.sensor_noise = false;
        sim.apply_fidelity(None);
        assert_eq!(sim.fidelity(), sim.practice.project_fidelity);
        let mut custom = sim.fidelity();
        custom.resolution = Some(super::Preset::High.resolution());
        sim.apply_fidelity(Some(custom));
        sim.set_quality(super::Preset::Ultra);
        assert_eq!(sim.fidelity().resolution, None);
        assert!(!sim.fidelity().sensor_noise);
        assert_eq!(sim.fidelity().quality, super::Preset::Ultra);
    }
}
