use ozton_robot::{calibration::Calibration, DeviceKind, Robot};

use super::{sensors, tracking::Tracking, Data, Report};

impl Data<'_> {
    pub(super) fn report(&self, robot: &Robot) -> Report {
        let mut profile = Calibration::default();
        let mut sections = self.comparisons();
        let mut drive = Vec::new();
        profile.drive_diameter_m = self.fit_diameter(&mut drive);
        let sim = Tracking::collect(&self.sim, None);
        let real = Tracking::collect(&self.train, profile.drive_diameter_m);
        let test = Tracking::collect(&self.test, profile.drive_diameter_m);
        profile.track_width_m = self
            .compare(
                &sim.turns,
                &real.turns,
                &test.turns,
                "Differential travel",
                "m",
                &mut drive,
            )
            .map(|[w]| w)
            .filter(|width| {
                if *width <= 0. {
                    drive.push(
                        "Skipped track width · nonpositive fit. Check wheel and IMU directions."
                            .into(),
                    );
                }
                *width > 0.
            });
        if let Some(width) = profile.track_width_m {
            drive.push(format!("Effective track width · {:.2} mm", width * 1000.));
        }
        for (index, samples) in &real.wheels {
            if let Some([lever]) = self.compare(
                sim.wheels.get(index).map_or(&[], Vec::as_slice),
                samples,
                test.wheels.get(index).map_or(&[], Vec::as_slice),
                &format!("Pod {index}"),
                "m",
                &mut drive,
            ) {
                drive.push(format!(
                    "Pod {index} · signed rotation lever {:.2} mm",
                    lever * 1000.
                ));
                profile.wheel_lever_m.insert(*index, lever);
            }
        }
        sections.push(("Path following and odometry".into(), drive));
        let mut battery = Vec::new();
        profile.battery_resistance_ohm = self
            .compare(
                &sensors::battery(&self.sim),
                &sensors::battery(&self.train),
                &sensors::battery(&self.test),
                "Voltage sag",
                "V",
                &mut battery,
            )
            .map(|[r]| r)
            .filter(|resistance| {
                if *resistance <= 0. {
                    battery.push(
                        "Skipped battery resistance · voltage did not fall under load.".into(),
                    );
                }
                *resistance > 0.
            });
        if let Some(r) = profile.battery_resistance_ohm {
            battery.push(format!("Battery and wiring · {:.1} mΩ", r * 1000.));
        }
        sections.push(("Power".into(), battery));

        let mut devices: Vec<_> = robot.devices.iter().collect();
        devices.sort_by_key(|(_, device)| device.port);
        let imu_count = devices
            .iter()
            .filter(|(_, d)| d.kind == DeviceKind::Inertial)
            .count();
        for (name, device) in devices {
            let port = device.port;
            let mut lines = Vec::new();
            if device.kind != DeviceKind::Radio {
                if let Some(link) = self.smart_port(port, device.kind, &mut lines) {
                    profile.smart_ports.insert(port, link);
                }
            }
            match device.kind {
                DeviceKind::Motor => {
                    if let Some(gearset) = device.gearset {
                        if let Some(motor) = self.motor(port, gearset, &mut lines) {
                            profile.motors.insert(port, motor);
                        }
                    } else {
                        lines.push(
                            "Skipped motor fit · assign a cartridge in the CAD model.".into(),
                        );
                    }
                }
                DeviceKind::Distance => {
                    if let Some(range) = self.range(port, &mut lines) {
                        profile.ranges.insert(port, range);
                    }
                }
                DeviceKind::Rotation => self.rotation(port, &mut lines),
                DeviceKind::Inertial => {
                    if let Some(sigma) = sensors::sigma(&real.gyro)
                        .filter(|_| imu_count == 1 && !sim.gyro.is_empty())
                    {
                        lines.push(format!(
                            "Stationary gyro σ · {:.3}°/s · {} samples",
                            sigma.to_degrees(),
                            real.gyro.len()
                        ));
                        if self.noise_improves(
                            sensors::sigma(&sim.gyro),
                            sigma,
                            sensors::sigma(&test.gyro),
                            &mut lines,
                        ) {
                            profile.gyro_sigma_rad_s.insert(port, sigma);
                        }
                    } else {
                        lines.push("Need one identifiable IMU and stationary rate samples.".into());
                    }
                }
                DeviceKind::Radio => lines.push("No physical calibration channel.".into()),
            }
            sections.push((
                format!("Port {port} · {}", device.display_label(name)),
                lines,
            ));
        }
        Report { profile, sections }
    }
}
