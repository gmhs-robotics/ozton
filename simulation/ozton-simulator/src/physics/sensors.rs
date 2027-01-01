//! Supply body motion and ray queries to the devices. Smart Ports deliver timestamped reports.
mod install {
    //! Bind the installed sensors to bodies, shafts and Smart Ports once at startup.
    use super::*;
    use crate::SimRobotSpec;
    impl Sampling {
        pub fn new(world: &mut PhysicsWorld, seed: u64) -> Self {
            let robot: &SimRobotSpec = &world.robot;
            let mut stagger = 10;
            let mut devices = vec![];
            for s in &robot.sensors {
                let mut root = SimRng::new(seed);
                let mut rng = root.fork(u64::from(s.port));
                let link = robot
                    .components
                    .smart_ports
                    .get(&s.id)
                    .copied()
                    .unwrap_or_default()
                    .connect(rng.fork(1));
                let Some((sensor, next)) = Sensor::install(
                    &robot.components,
                    crate::components::sensors::Mount {
                        spec: s,
                        snapshot: &mut world.sensors,
                        joints: &world.joints,
                        heading: world.chassis.heading_rad,
                        rng,
                        stagger: &mut stagger,
                    },
                ) else {
                    continue;
                };
                let [x, y, z] = s.mount_rpy_rad;
                devices.push(Device {
                    port: s.port,
                    link,
                    sensor,
                    next,
                    body: world
                        .robot_physics
                        .links
                        .get(&s.body_id)
                        .copied()
                        .unwrap_or(world.robot_physics.chassis),
                    mount: s.mount_m.into(),
                    orientation: Rotation::from_rotation_z(z)
                        * Rotation::from_rotation_y(y)
                        * Rotation::from_rotation_x(x),
                });
            }
            let encoders = robot
                .motors
                .iter()
                .map(|m| {
                    let bus = robot
                        .components
                        .smart_ports
                        .get(&m.id)
                        .copied()
                        .unwrap_or_default();
                    (
                        usize::from(m.port - 1),
                        crate::motor::encoder::Encoder::new(
                            m.port,
                            bus,
                            SimRng::new(seed).fork(u64::from(m.port)),
                        ),
                    )
                })
                .collect();
            Self {
                devices,
                encoders,
                crossed_sheets: Vec::new(),
            }
        }
    }
}
use rapier3d_f64::prelude::*;

use super::{
    PhysicsWorld,
    world::{G, PIECE},
};
use crate::{
    SimRng,
    components::{
        distance::{Distance, Echo},
        polycarbonate::{IR_REFLECTION, IR_TRANSMISSION},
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

use crate::components::Sensor;
#[cfg(test)]
use crate::components::imu::InertialUnit;
#[derive(Default)]
pub(super) struct Sampling {
    devices: Vec<Device>,
    crossed_sheets: Vec<ColliderHandle>,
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

    pub fn set_rotation_interval_ms(&mut self, port: u8, requested_ms: u32) {
        if let Some(device) = self
            .robot_physics
            .sensors
            .devices
            .iter_mut()
            .find(|d| d.port == port)
            && let Sensor::Rotation(_, encoder) = &mut device.sensor
        {
            let period = (requested_ms / 5).max(1) * 5;
            if period != encoder.period_ms {
                encoder.period_ms = period;
                device.next = ((self.sim_time_s * 1000. + 1e-7) as u32).saturating_add(period);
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
                            noise.then_some(crate::engineering::imu_device::GYRO_NOISE_DPS),
                        ),
                    ),
                    Sensor::Rotation(i, encoder) => (
                        encoder.period_ms,
                        encoder.measure(self.joints[*i].position, self.sim_time_s),
                    ),
                    Sensor::Distance(spec, rng) => {
                        let origin = pose.transform_point(d.mount);
                        let out = spec.measure(
                            d.port,
                            now,
                            pose.rotation * d.orientation,
                            rng,
                            noise.then_some(crate::engineering::distance_device::NOISE_M),
                            |dir| {
                                distance_echo(
                                    sim,
                                    d.body,
                                    spec,
                                    Ray::new(origin, dir),
                                    &mut self.robot_physics.sensors.crossed_sheets,
                                )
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

fn distance_echo(
    sim: &rapier3d_f64::prelude::PhysicsWorld,
    housing: RigidBodyHandle,
    sensor: &Distance,
    ray: Ray,
    crossed: &mut Vec<ColliderHandle>,
) -> Option<Echo> {
    crossed.clear();
    let mut strength = 1.;
    loop {
        // Exclude both faces of sheets already crossed, independent of CAD thickness.
        let unseen = |handle, _: &Collider| !crossed.contains(&handle);
        let filter = QueryFilter::default()
            .exclude_sensors()
            .exclude_rigid_body(housing)
            .predicate(&unseen);
        let (handle, hit) = sim.cast_ray_and_get_normal(&ray, Distance::MAX_M, false, filter)?;
        let collider = &sim.colliders[handle];
        let clear = super::contact_materials::is_optically_clear(collider);
        let echo = sensor.echo(
            hit.time_of_impact,
            hit.normal.dot(ray.dir),
            super::contact_materials::tag(collider) >= PIECE,
            if clear {
                strength * IR_REFLECTION
            } else {
                strength
            },
        );
        if !clear || echo.is_some() {
            return echo;
        }
        crossed.push(handle);
        strength *= IR_TRANSMISSION.powi(2);
    }
}

#[test]
fn a_weak_clear_sheet_echo_allows_a_more_distant_return() {
    let mut sim = rapier3d_f64::prelude::PhysicsWorld::default();
    let housing = sim.insert_body(RigidBodyBuilder::fixed());
    for (distance, clear) in [(1., true), (1.5, false)] {
        let panel =
            ColliderBuilder::cuboid(0.1, 0.005, 0.1).translation(Vector::Y * (distance + 0.005));
        sim.insert_collider(
            super::contact_materials::robot_collider_material(
                panel,
                super::world::ROBOT,
                Default::default(),
                false,
                clear,
            ),
            None,
        );
    }
    sim.step();
    let mut crossed = Vec::new();
    let mut read = |min_return| {
        let sensor = Distance {
            min_return,
            ..Default::default()
        };
        sensor
            .measure(1, 0, Rotation::IDENTITY, &mut SimRng::new(1), None, |dir| {
                distance_echo(
                    &sim,
                    housing,
                    &sensor,
                    Ray::new(Vector::ZERO, dir),
                    &mut crossed,
                )
            })
            .distance_mm
    };
    assert_eq!(read(0.), 1000);
    assert_eq!(read(Distance::default().min_return), 1500);
    assert_eq!(read(0.4), 9999);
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
    assert_eq!(w.robot_physics.sensors.devices[0].next, 20);
    w.joints[0].position = std::f64::consts::PI;
    w.set_rotation_position_cdeg(21, 123);
    for ms in [15, 20, 25] {
        sample(&mut w, ms);
        assert_eq!(w.sensors.rotations[&21].position_cdeg, 123);
    }
    assert_eq!(w.sensors.rotations[&21].timestamp_ms, 20);
    w.joints[0].position += std::f64::consts::FRAC_PI_2;
    w.set_rotation_interval_ms(21, 7);
    for ms in [30, 35] {
        sample(&mut w, ms);
    }
    assert_eq!(w.sensors.rotations[&21].timestamp_ms, 30);
    assert_eq!(w.sensors.rotations[&21].position_cdeg, 123 - 9000);
}
