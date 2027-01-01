use ozton_log::Value;
use ozton_robot::{
    calibration::{Electrical, Feedforward, Motor},
    MotorKind,
};
use ozton_robot_model::MotorGearset;

use super::{fit::Sample, Data, FitContext, Report, Run};

pub(super) fn fit(context: &FitContext<'_>, report: &mut Report) {
    context.devices(
        report,
        |kind| kind == ozton_robot::DeviceKind::Motor,
        |device, profile, lines| {
            let Some(gearset) = device.gearset else {
                lines.push("Skipped motor fit · assign a cartridge in the CAD model.".into());
                return;
            };
            if let Some(motor) = context.data.motor(device.port, gearset, lines) {
                profile.motors.insert(device.port, motor);
            }
        },
    );
}

#[derive(Default)]
struct Samples {
    electrical: Vec<Sample<2>>,
    motion: Vec<Sample<4>>,
}

impl Samples {
    fn collect(runs: &[&Run], port: u8) -> Self {
        let mut samples = Self::default();
        for run in runs {
            let mut previous = None;
            for row in run.samples("MOTOR", Some(port)) {
                let (Some(t), Some(rpm), Some(volts)) =
                    (row.time, row.num("rpm"), row.num("measured_v"))
                else {
                    previous = None;
                    continue;
                };
                if !rpm.is_finite()
                    || !volts.is_finite()
                    || rpm * volts <= 0.
                    || ["current_limited", "over_temp"]
                        .iter()
                        .any(|k| row.value(k) == Some(Value::Bool(true)) || row.text(k) == "true")
                    || row.text("command_mode") == "brake"
                {
                    previous = None;
                    continue;
                }
                if let Some(amps) = row.num("current_a").filter(|a| a.is_finite() && *a > 0.) {
                    samples.electrical.push(([rpm.abs(), amps], volts.abs()));
                }
                let omega = rpm * std::f64::consts::TAU / 60.;
                // Integrate over consecutive samples. Never differentiate across
                // a reversal, a current-limited interval or a telemetry gap.
                if let Some((time, speed, voltage)) = previous.replace((t, omega, volts)) {
                    let dt = t - time;
                    if dt > 0. && dt <= super::MAX_GAP_S && speed * omega > 0. {
                        let features = [
                            omega.signum(),
                            omega.midpoint(speed),
                            (omega - speed) / dt,
                            1.,
                        ];
                        samples.motion.push((features, volts.midpoint(voltage)));
                    }
                }
            }
        }
        samples
    }
}

impl Data<'_> {
    pub(super) fn motor(
        &self,
        port: u8,
        gearset: MotorKind,
        report: &mut Vec<String>,
    ) -> Option<Motor> {
        let sim = Samples::collect(&self.sim, port);
        let real = Samples::collect(&self.train, port);
        let test = Samples::collect(&self.test, port);
        let gear = MotorGearset::from_robot_kind(gearset);
        let circuit = self.compare(
            &sim.electrical,
            &real.electrical,
            &test.electrical,
            "Electrical",
            "V",
            report,
        );
        let electrical = circuit.and_then(|[emf, resistance]| {
            if emf <= 0. || resistance < gear.armature_resistance_ohm() {
                report.push("Electrical fit outside cartridge model. Check current and voltage measurements.".into());
                return None;
            }
            report.push(format!("Sim · {emf:.5} V/rpm · {resistance:.3} Ω total"));
            Some(Electrical { emf_v_per_rpm: emf, resistance_ohm: resistance })
        });
        // A constant load voltage (e.g. lifting against gravity) is confounded
        // with static friction unless the mechanism moves in both directions.
        if ![-1., 1.]
            .iter()
            .all(|sign| real.motion.iter().any(|(row, _)| row[0] == *sign))
        {
            report.push("Skipped friction_current_a · need powered travel in both directions to separate friction from load.".into());
        }
        let motion = self.compare(
            &sim.motion,
            &real.motion,
            &test.motion,
            "Bidirectional feedforward",
            "V",
            report,
        );
        let feedforward = motion.and_then(|[ks, kv, ka, load]| {
            if ks < 0. || ks + load.abs() >= gear.nominal_voltage_v() || kv <= 0. || ka <= 0. {
                report.push("Inconsistent friction or inertia. Collect more speed changes under comparable load.".into());
                return None;
            }
            report.push(format!("Motor · kS {ks:.3} V · kV {kv:.4} V·s/rad · kA {ka:.5} V·s²/rad · load {load:.3} V"));
            Some(Feedforward { ks_v: ks, kv_v_s_rad: kv, ka_v_s2_rad: ka, load_v: load })
        });
        (electrical.is_some() || feedforward.is_some()).then_some(Motor {
            gearset,
            velocity_response_s: None,
            electrical,
            feedforward,
        })
    }
}
