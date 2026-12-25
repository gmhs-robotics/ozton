use super::*;
impl PhysicsWorld {
    pub(super) fn measure_robot(&mut self) {
        let mut pose = std::mem::take(&mut self.judging.robot);
        self.measure_into(&mut pose);
        self.judging.robot = pose;
    }

    pub(super) fn measure_into(&self, r: &mut RobotScorePose) {
        let sim = &self.engine.sim;
        r.alliance = self.alliance;
        r.touching_perimeter = self.chassis.touching_perimeter;
        r.contacts.clear();
        r.moving = false;
        r.projections.clear();
        let level = Pose::from_parts(
            Vector::ZERO,
            Rotation::from_rotation_z(-self.chassis.heading_rad),
        );
        let mut lo = Vector::splat(f64::INFINITY);
        let mut hi = -lo;
        for &b in self.robot_physics.links.values() {
            let body = &sim.bodies[b];
            r.moving |= body.linvel().length() > 0.001 || body.angvel().length() > 0.01;
            for &ch in sim.bodies[b].colliders() {
                let c = &sim.colliders[ch];
                if c.is_sensor() || !c.is_enabled() {
                    continue;
                }
                let bounds = c.shape().compute_aabb(&(level * *c.position()));
                lo = lo.min(bounds.mins);
                hi = hi.max(bounds.maxs);
                let aabb = c.compute_aabb();
                let at = Pose::from_translation(Vector::Z * aabb.center().z);
                for (name, prism, area) in &self.judging.zones {
                    if area.maxs.x <= aabb.mins.x
                        || area.mins.x >= aabb.maxs.x
                        || area.maxs.y <= aabb.mins.y
                        || area.mins.y >= aabb.maxs.y
                        || r.in_zone(name)
                    {
                        continue;
                    }
                    if let Ok(Some(p)) =
                        query::contact(&at, prism.as_ref(), c.position(), c.shape(), 0.)
                        && p.dist < -1e-9
                    {
                        r.projections.push(Projection {
                            id: name.clone(),
                            point_m: p.point2.to_array(),
                            pose: *c.position(),
                            shape: c.shared_shape().clone(),
                        });
                    }
                }
                self.collider_contacts(ch, |who, point| r.contacts.push((who, point)));
            }
        }
        r.size_m = lo.is_finite().then(|| (hi - lo).to_array());
        r.bounds = r.size_m.map(|span_m| Envelope {
            base_m: level
                .inverse()
                .transform_point(Vector::new((lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5, lo.z))
                .to_array(),
            span_m,
            yaw_rad: self.chassis.heading_rad,
        });
    }

    /// Inspect the same contact points used by the referee, with their robot
    /// link IDs. A single link can have several contact points on one object.
    pub fn visit_robot_contacts(&self, mut visit: impl FnMut(&str, Contact, [f64; 3])) {
        let sim = &self.engine.sim;
        for (id, &handle) in &self.robot_physics.links {
            for &ch in sim.bodies[handle].colliders() {
                let collider = &sim.colliders[ch];
                if collider.is_enabled() && !collider.is_sensor() {
                    self.collider_contacts(ch, |who, point| visit(id, who, point));
                }
            }
        }
    }

    fn collider_contacts(
        &self,
        ch: rapier3d_f64::prelude::ColliderHandle,
        mut visit: impl FnMut(Contact, [f64; 3]),
    ) {
        let sim = &self.engine.sim;
        let c = &sim.colliders[ch];
        for pair in sim.narrow_phase.contact_pairs_with(ch) {
            if !pair.has_any_active_contact() {
                continue;
            }
            let first = pair.collider1 == ch;
            let id = tag(&sim.colliders[if first {
                pair.collider2
            } else {
                pair.collider1
            }]);
            if id == world::ROBOT {
                continue;
            }
            let index = (id as u32) as usize;
            for m in pair.manifolds() {
                for pt in &m.points {
                    if pt.dist > 0. && pt.data.impulse <= 0. {
                        continue;
                    }
                    let p =
                        c.position()
                            .transform_point(if first { pt.local_p1 } else { pt.local_p2 });
                    visit(
                        match id {
                            world::FLOOR => Contact::Floor([p.x, p.y]),
                            world::WALL => Contact::Wall([p.x, p.y]),
                            world::PIECE.. => Contact::Piece(index),
                            world::TOGGLE_BASE.. => Contact::Toggle(index),
                            world::GOAL.. => Contact::Goal(index),
                            world::OBSTACLE.. => Contact::Obstacle(index),
                            _ => continue,
                        },
                        p.to_array(),
                    );
                }
            }
        }
    }
}
