//! Bind the installed sensors to bodies, shafts and Smart Ports once at startup.
use super::*;
use crate::{SensorKind, SimRobotSpec};
impl Sampling {
    pub fn new(world: &PhysicsWorld, seed: u64) -> Self {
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
            let heading = world.chassis.heading_rad;
            let (sensor, next) = match &s.kind {
                SensorKind::Imu => (
                    Sensor::Imu(
                        InertialUnit::new(
                            robot
                                .components
                                .imus
                                .get(&s.id)
                                .copied()
                                .unwrap_or_default(),
                            heading,
                            rng,
                        ),
                        Rotation::IDENTITY,
                    ),
                    10,
                ),
                SensorKind::Distance => {
                    let next = stagger;
                    stagger += 8;
                    (
                        Sensor::Distance(
                            robot
                                .components
                                .distances
                                .get(&s.id)
                                .copied()
                                .unwrap_or_default(),
                            rng,
                        ),
                        next,
                    )
                }
                SensorKind::Rotation {
                    joint_id,
                    revs_per_rad,
                } => {
                    let Some(index) = robot.joints.iter().position(|j| j.id == *joint_id) else {
                        continue;
                    };
                    (
                        Sensor::Rotation(
                            index,
                            rotation::Encoder::new(
                                // Mount polarity precedes taring and any SDK direction change.
                                if s.reversed {
                                    -*revs_per_rad
                                } else {
                                    *revs_per_rad
                                },
                                world.joints[index].position,
                                robot
                                    .components
                                    .rotations
                                    .get(&s.id)
                                    .copied()
                                    .unwrap_or_default(),
                            ),
                        ),
                        rotation::DEFAULT_PERIOD_MS,
                    )
                }
                SensorKind::Radio => continue,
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
