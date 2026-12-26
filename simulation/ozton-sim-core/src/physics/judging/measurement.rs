use super::*;

const LINEAR_MPS: f64 = 0.001;
const ANGULAR_RADPS: f64 = 0.01;

impl PhysicsWorld {
    pub(super) fn measure_robot(&mut self) {
        let mut pose = std::mem::take(&mut self.judging.robot);
        self.measure_into(&mut pose);
        self.measure_motion(&mut pose);
        self.judging.robot = pose;
    }

    // Contact impulses can leave a nonzero solver velocity on a stationary link.
    // Judge the displacement Rapier actually integrated, including joint rotation.
    fn measure_motion(&mut self, robot: &mut RobotScorePose) {
        let dt = self.sim_time_s - self.judging.last_motion_s;
        let previous = &mut self.judging.previous_links;
        if !previous.is_empty() && dt == 0.0 {
            // A competition transition re-observes the last completed step.
            return;
        }
        self.judging.last_motion_s = self.sim_time_s;
        let max_distance_sq = (LINEAR_MPS * dt).powi(2);
        // The vector part of the relative quaternion has length sin(angle / 2).
        // This stays precise for short steps and treats q and -q identically.
        let max_rotation_sq = libm::sin(0.5 * ANGULAR_RADPS * dt).powi(2);
        if !previous.is_empty() {
            robot.moving = false;
        }
        // Link order is fixed until reset_judging rebuilds the world snapshot.
        for (i, &handle) in self.robot_physics.links.values().enumerate() {
            let body = &self.engine.sim.bodies[handle];
            let current = Pose::from_parts(body.center_of_mass(), *body.rotation());
            if let Some(last) = previous.get_mut(i) {
                robot.moving |= (current.translation - last.translation).length_squared()
                    > max_distance_sq
                    || (current.rotation * last.rotation.conjugate())
                        .xyz()
                        .length_squared()
                        > max_rotation_sq;
                *last = current;
            } else {
                previous.push(current);
            }
        }
    }

    pub(super) fn measure_into(&self, r: &mut RobotScorePose) {
        let sim = &self.engine.sim;
        r.alliance = self.alliance;
        r.touching_perimeter = self.chassis.touching_perimeter;
        r.contacts.clear();
        // Initial and stateless score queries have no integrated step to compare.
        if self.judging.previous_links.is_empty() {
            r.moving = self.robot_physics.links.values().any(|&handle| {
                let body = &sim.bodies[handle];
                body.linvel().length() > LINEAR_MPS || body.angvel().length() > ANGULAR_RADPS
            });
        }
        r.projections.clear();
        let level = Pose::from_parts(
            Vector::ZERO,
            Rotation::from_rotation_z(-self.chassis.heading_rad),
        );
        let mut lo = Vector::splat(f64::INFINITY);
        let mut hi = -lo;
        for &b in self.robot_physics.links.values() {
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
