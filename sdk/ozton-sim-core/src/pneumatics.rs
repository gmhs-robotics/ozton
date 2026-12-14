//! VEX V5 pneumatics physics: air reservoir pressure decay, regulator, solenoid delay,
//! and double/single-acting cylinder actuation forces.

use crate::spec::{PneumaticCylinderSpec, PneumaticSystemSpec};

const PSI_TO_PA: f64 = 6_894.757_293_168;
const ATM_PSI: f64 = 14.696;

#[derive(Clone, Debug)]
pub struct CylinderState {
    pub spec: PneumaticCylinderSpec,
    /// Solenoid digital command (`true` = extended, `false` = retracted).
    pub commanded_extended: bool,
    /// Effective valve state after solenoid + tubing delay.
    pub valve_extended: bool,
    /// Remaining delay until `valve_extended` catches up to `commanded_extended`.
    pending_delay_s: f64,
    /// Normalized extension `[0.0, 1.0]` along stroke.
    pub extension: f64,
    /// Linear extension velocity in m/s.
    pub velocity_mps: f64,
    /// Total actuation transitions (for diagnostics).
    pub actuation_count: u32,
}

impl CylinderState {
    pub fn new(spec: PneumaticCylinderSpec) -> Self {
        Self {
            spec,
            commanded_extended: false,
            valve_extended: false,
            pending_delay_s: 0.0,
            extension: 0.0,
            velocity_mps: 0.0,
            actuation_count: 0,
        }
    }

    /// Current linear force produced along the cylinder axis (+extend, -retract) in Newtons.
    pub fn axial_force_n(&self, gauge_pressure_psi: f64) -> f64 {
        let p_pa = gauge_pressure_psi.max(0.0) * PSI_TO_PA;
        let area_extend = core::f64::consts::FRAC_PI_4 * self.spec.bore_m * self.spec.bore_m;
        // Rod occupies ~20% of bore area on retract side.
        let area_retract = area_extend * 0.80;
        if self.valve_extended {
            p_pa * area_extend
        } else if self.spec.double_acting {
            -p_pa * area_retract
        } else {
            // Single-acting spring return (~8 N nominal spring).
            -8.0
        }
    }

    pub fn position_m(&self) -> f64 {
        self.extension * self.spec.stroke_m
    }
}

#[derive(Clone, Debug)]
pub struct PneumaticSystemState {
    pub spec: PneumaticSystemSpec,
    /// Current reservoir gauge pressure in PSI (starts at `spec.initial_pressure_psi`, e.g. 100 PSI).
    pub reservoir_pressure_psi: f64,
    pub cylinders: Vec<CylinderState>,
}

impl PneumaticSystemState {
    pub fn new(spec: PneumaticSystemSpec) -> Self {
        let cylinders = spec
            .cylinders
            .iter()
            .cloned()
            .map(CylinderState::new)
            .collect();
        Self {
            reservoir_pressure_psi: spec.initial_pressure_psi,
            spec,
            cylinders,
        }
    }

    pub fn reset(&mut self) {
        self.reservoir_pressure_psi = self.spec.initial_pressure_psi;
        for cyl in &mut self.cylinders {
            *cyl = CylinderState::new(cyl.spec.clone());
        }
    }

    /// Effective regulated gauge pressure delivered to solenoids.
    pub fn regulated_pressure_psi(&self) -> f64 {
        self.reservoir_pressure_psi
            .min(self.spec.regulated_pressure_psi)
            .max(0.0)
    }

    /// Set solenoid state for all cylinders bound to a given 1-based ADI port (1..=8, A..=H).
    pub fn set_adi_solenoid(&mut self, adi_port_1based: u8, extended: bool) {
        for cyl in &mut self.cylinders {
            if cyl.spec.adi_port == adi_port_1based && cyl.commanded_extended != extended {
                cyl.commanded_extended = extended;
                cyl.pending_delay_s = cyl.spec.actuation_delay_s.max(0.005);
            }
        }
    }

    /// Set solenoid state by cylinder index (used by CTE pneumatic SDK calls).
    pub fn set_cylinder_by_index(&mut self, index: usize, extended: bool) {
        if let Some(cyl) = self.cylinders.get_mut(index)
            && cyl.commanded_extended != extended
        {
            cyl.commanded_extended = extended;
            cyl.pending_delay_s = cyl.spec.actuation_delay_s.max(0.005);
        }
    }

    /// Advance solenoid delays, air consumption, and unlinked cylinder kinematics by `dt`.
    pub fn step(&mut self, dt: f64) {
        let tank_vol = self.spec.tank_volume_l.max(0.05);
        let reg_p = self.regulated_pressure_psi();

        for cyl in &mut self.cylinders {
            if cyl.valve_extended != cyl.commanded_extended {
                cyl.pending_delay_s -= dt;
                if cyl.pending_delay_s <= 0.0 {
                    cyl.valve_extended = cyl.commanded_extended;
                    cyl.pending_delay_s = 0.0;
                    cyl.actuation_count = cyl.actuation_count.saturating_add(1);
                    // Isothermal Boyle's law air draw per stroke:
                    // dP_abs = (P_reg_abs * V_stroke_free) / V_tank
                    let consumes_air = cyl.valve_extended || cyl.spec.double_acting;
                    if consumes_air && self.reservoir_pressure_psi > 0.0 {
                        let p_reg_abs = reg_p + ATM_PSI;
                        let dp = (p_reg_abs * cyl.spec.air_per_stroke_l) / tank_vol;
                        self.reservoir_pressure_psi =
                            (self.reservoir_pressure_psi - dp).max(0.0);
                    }
                }
            }

            // If not mechanically attached to a Rapier joint, integrate standalone stroke dynamics.
            if cyl.spec.joint_id.is_none() && cyl.spec.stroke_m > 1e-6 {
                let force = cyl.axial_force_n(reg_p);
                let eff_mass = 0.15; // piston + linkage equivalent mass (kg)
                let damp = 18.0 * cyl.velocity_mps;
                let accel = (force - damp) / eff_mass;
                cyl.velocity_mps = (cyl.velocity_mps + accel * dt).clamp(-2.5, 2.5);
                let next_pos = cyl.extension * cyl.spec.stroke_m + cyl.velocity_mps * dt;
                if next_pos <= 0.0 {
                    cyl.extension = 0.0;
                    cyl.velocity_mps = 0.0;
                } else if next_pos >= cyl.spec.stroke_m {
                    cyl.extension = 1.0;
                    cyl.velocity_mps = 0.0;
                } else {
                    cyl.extension = next_pos / cyl.spec.stroke_m;
                }
            }
        }
    }
}
