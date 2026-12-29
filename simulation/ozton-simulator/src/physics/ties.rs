//! A cinched tie locks the current relative pose. Its exposed strap
//! rides on the first link and remains collidable with other mechanisms.
use rapier3d_f64::prelude::*;

use super::{contact_materials::robot_collider_material, robot::RobotPhysics, world::ROBOT};
use crate::{SimRobotSpec, components::mechanical::cable::route::connector};
impl RobotPhysics {
    pub(super) fn install_ties(&mut self, robot: &SimRobotSpec, sim: &mut PhysicsWorld) {
        for tie in robot.components.zip_ties.values() {
            let [(a, start), (b, end)] = tie.anchors.each_ref().map(|id| {
                let c = connector(robot, id).expect("validated tie");
                (self.links[&c.body_id], Vector::from(c.position_body_m))
            });
            let relative = sim.bodies[a].position().inverse() * *sim.bodies[b].position();
            sim.insert_impulse_joint(
                a,
                b,
                FixedJointBuilder::new()
                    .local_frame1(relative)
                    .contacts_enabled(true),
            );
            let finish = relative.transform_point(end);
            let frame = Pose::from_parts(
                start.midpoint(finish),
                Rotation::from_rotation_arc(Vector::X, (finish - start).normalize_or(Vector::X)),
            );
            let strap = ColliderBuilder::cuboid(
                start.distance(finish) * 0.5,
                tie.width_m * 0.5,
                tie.thickness_m * 0.5,
            )
            .position(frame)
            .density(0.);
            let handle = sim.insert_collider(
                robot_collider_material(
                    strap,
                    ROBOT,
                    crate::MaterialKind::NYLON.contact_material(),
                    false,
                    false,
                ),
                Some(a),
            );
            for other in sim.bodies[b].colliders().to_vec() {
                self.fits.exempt(sim, handle, other);
            }
        }
    }
}
