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
