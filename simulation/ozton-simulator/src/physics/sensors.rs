//! Supply body motion and ray queries to the devices. Smart Ports deliver timestamped reports.
mod install;
use rapier3d_f64::prelude::*;

use super::{
    PhysicsWorld,
    world::{G, PIECE},
};
use crate::{
    SimRng,
    components::{
        distance::Distance,
        imu::InertialUnit,
        rotation,
        smart_port::{Link, Report},
    },
};

#[derive(Debug)]
struct Device {
    port: u8,
    body: RigidBodyHandle,
    link: Link,
    mount: Vector,
    orientation: Rotation,
    next: u32,
    sensor: Sensor,
}

#[derive(Debug)]
enum Sensor {
    Imu(InertialUnit, Rotation),
    Distance(Distance, SimRng),
    Rotation(usize, rotation::Encoder),
}

#[derive(Default)]
pub(super) struct Sampling {
    devices: Vec<Device>,
    encoders: Vec<(usize, crate::motor::encoder::Encoder)>,
}
impl Sampling {
    pub fn zero(&mut self, port: Option<u8>, heading: f64, calibrate: bool) -> u32 {
        let mut duration = 0;
        for d in &mut self.devices {
            if port.is_none_or(|p| d.port == p)
                && let Sensor::Imu(imu, _) = &mut d.sensor
            {
                imu.zero(heading);
                if calibrate {
                    duration = imu.calibrate();
                }
                d.link.flush();
            }
        }
        duration
    }
}
fn gyro_delta(start: Rotation, end: Rotation) -> Vector {
    let delta = start.inverse() * end;
    // Equivalent quaternion signs must give the same short rotation.
    (if delta.w < 0. { -delta } else { delta }).to_scaled_axis()
}

#[test]
fn gyro_integrates_the_local_turn_across_wrap_and_grouped_ticks() {
    let start =
        Rotation::from_rotation_z(std::f64::consts::PI - 0.001) * Rotation::from_rotation_x(0.3);
    let end = start * Rotation::from_rotation_z(0.012);
    let mut imu = InertialUnit::new(Default::default(), 0., SimRng::new(1));
    for (before, after) in [(start, start), (start, -end), (end, end), (end, end)] {
        imu.observe(gyro_delta(before, after) / 0.001, 0.001);
    }
    imu.sample(end, Vector::ZERO, G, None);
    assert!((imu.heading - 0.012).abs() < 1e-10);
}

impl PhysicsWorld {
    pub(super) fn begin_sensor_tick(&mut self) {
        for device in &mut self.robot_physics.sensors.devices {
            if let Sensor::Imu(_, start) = &mut device.sensor {
                let body = &self.engine.sim.bodies[device.body];
                *start = body.position().rotation * device.orientation;
            }
        }
    }

    /// Tare the shaft at command time, including before the first port report.
    pub fn set_rotation_position_cdeg(&mut self, port: u8, cdeg: i32) {
        let Some(rot) = self.sensors.rotations.get_mut(&port) else {
            return;
        };
        for device in &mut self.robot_physics.sensors.devices {
            if device.port == port
                && let Sensor::Rotation(i, encoder) = &mut device.sensor
            {
                device.link.flush();
                let raw = encoder.position_cdeg(self.joints[*i].position);
                rot.offset_cdeg = f64::from(cdeg) - if rot.reverse { -raw } else { raw };
                rot.position_cdeg = cdeg;
                break;
            }
        }
    }

    pub(super) fn sample_sensors(&mut self, dt: f64) {
        if !self.brain.is_powered {
            return;
        }
        let now = (self.sim_time_s * 1000. + 1e-7) as u32;
        let params = self.robot.physics;
        let noise = params.fidelity.sensor_noise;
        let sim = &self.engine.sim;
        for (i, encoder) in &mut self.robot_physics.sensors.encoders {
            encoder.step(now, &self.motors[*i], &mut self.sensors);
        }
        for d in &mut self.robot_physics.sensors.devices {
            if let Sensor::Imu(imu, start) = &mut d.sensor {
                let body = &sim.bodies[d.body];
                // A contact solve can span several ticks. Its final angular
                // velocity misses changes during the solve and persists on idle ticks.
                let end = body.position().rotation * d.orientation;
                imu.observe(gyro_delta(*start, end) / dt, dt);
            }
            if now >= d.next {
                let body = &sim.bodies[d.body];
                let pose = body.position();
                let (period, report) = match &mut d.sensor {
                    Sensor::Imu(imu, _) => (
                        10,
                        imu.sample(
                            pose.rotation * d.orientation,
                            body.velocity_at_point(pose.transform_point(d.mount)),
                            G,
                            noise.then_some(params.imu_gyro_noise_dps),
                        ),
                    ),
                    Sensor::Rotation(i, encoder) => (
                        10,
                        encoder.measure(self.joints[*i].position, self.sim_time_s),
                    ),
                    Sensor::Distance(spec, rng) => {
                        let origin = pose.transform_point(d.mount);
                        let out = spec.measure(
                            d.port,
                            now,
                            pose.rotation * d.orientation,
                            rng,
                            noise.then_some(params.distance_noise_m),
                            |dir| {
                                let filter = QueryFilter::default()
                                    .exclude_sensors()
                                    // The mounting body can include the sensor housing. Other
                                    // moving assemblies, including the intake, can block the beam.
                                    .exclude_rigid_body(d.body);
                                let mut start = origin;
                                let mut traveled = 0.0;
                                let max_toi = 2.05;
                                for _ in 0..4 {
                                    let remaining = max_toi - traveled;
                                    if remaining <= 1e-4 {
                                        return None;
                                    }
                                    let (h, hit) = sim.cast_ray_and_get_normal(
                                        &Ray::new(start, dir),
                                        remaining,
                                        false,
                                        filter,
                                    )?;
                                    let dist = traveled + hit.time_of_impact;
                                    let collider = &sim.colliders[h];
                                    // Clear polycarbonate transmits ~89% of 940 nm IR at near-normal
                                    // incidence (within ~60° of normal) while reflecting at grazing angles.
                                    if super::contact_materials::is_optically_clear(collider)
                                        && hit.normal.dot(dir).abs() > 0.5
                                    {
                                        let step = hit.time_of_impact + 0.0025;
                                        traveled += step;
                                        start += dir * step;
                                        continue;
                                    }
                                    return Some((
                                        dist,
                                        hit.normal,
                                        super::contact_materials::tag(collider) >= PIECE,
                                    ));
                                }
                                None
                            },
                        );
                        (33, Report::Distance(out))
                    }
                };
                d.next = now.saturating_add(period);
                d.link.send(now, report);
            }
            d.link.deliver(now, d.port, &mut self.sensors);
        }
    }
}

#[test]
fn rotation_tare_uses_live_shaft_and_discards_older_reports() {
    use crate::{
        components::smart_port::SmartPort,
        spec::{SensorKind, SensorSpec},
    };
    let mut robot = super::setup_tests::drivetrain();
    let id = "shaft".to_owned();
    let joint_id = robot.joints[0].id.clone();
    robot.sensors.clear();
    robot.sensors.push(SensorSpec {
        id: id.clone(),
        name: id.clone(),
        port: 21,
        body_id: "chassis".into(),
        mount_m: [0.; 3],
        mount_rpy_rad: [0.; 3],
        reversed: true,
        kind: SensorKind::Rotation {
            joint_id,
            revs_per_rad: 1. / std::f64::consts::TAU,
        },
    });
    robot.components.smart_ports.insert(
        id,
        SmartPort {
            latency_ms: 5,
            ..Default::default()
        },
    );
    let mut w = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    assert!(!w.sensors.rotations[&21].reverse);
    w.joints[0].position = std::f64::consts::FRAC_PI_2;
    w.set_rotation_position_cdeg(21, 0);
    assert_eq!(w.sensors.rotations[&21].offset_cdeg, 9000.);
    let sample = |w: &mut PhysicsWorld, ms| {
        w.sim_time_s = f64::from(ms) / 1000.;
        w.sample_sensors(0.001);
    };
    sample(&mut w, 10);
    w.joints[0].position = std::f64::consts::PI;
    w.set_rotation_position_cdeg(21, 123);
    for ms in [15, 20, 25] {
        sample(&mut w, ms);
        assert_eq!(w.sensors.rotations[&21].position_cdeg, 123);
    }
    assert_eq!(w.sensors.rotations[&21].timestamp_ms, 20);
    w.joints[0].position += std::f64::consts::FRAC_PI_2;
    for ms in [30, 35] {
        sample(&mut w, ms);
    }
    assert_eq!(w.sensors.rotations[&21].position_cdeg, 123 - 9000);
}
