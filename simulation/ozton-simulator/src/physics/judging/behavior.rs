use super::*;
use crate::behavior::Op;
impl PhysicsWorld {
    pub(crate) fn behavior_phase(&self) -> Phase {
        match self.competition().mode() {
            CompetitionMode::Disabled => Phase::Disabled,
            CompetitionMode::Autonomous => Phase::Autonomous,
            CompetitionMode::DriverControl => Phase::Driver,
        }
    }
    pub(crate) fn behavior_action(
        &mut self,
        item: &serde_json::Value,
        velocity: Option<[f64; 3]>,
    ) -> Result<std::ops::Range<usize>, crate::SimulationError> {
        let mut judge = self
            .judging
            .referee
            .take()
            .ok_or("No referee for this field")?;
        let start = self.pieces.len();
        let result = judge
            .behavior(item, velocity, &self.frame())
            .map_err(crate::SimulationError::from)
            .and_then(|release| self.release(judge.as_mut(), release));
        self.judging.referee = Some(judge);
        result.map(|()| start..self.pieces.len())
    }

    /// Check the centers of every part of the last release in body-local coordinates.
    pub(crate) fn captured(
        &self,
        mut pieces: std::ops::Range<usize>,
        link: &str,
        center: [f64; 3],
        half: [f64; 3],
    ) -> Result<bool, crate::SimulationError> {
        let handle = if link.is_empty() {
            self.robot_physics.chassis
        } else {
            *self
                .robot_physics
                .links
                .get(link)
                .ok_or_else(|| format!("Unknown robot body {link}"))?
        };
        let frame = self.engine.sim.bodies[handle].position();
        Ok(pieces.all(|i| {
            let pos = frame.inverse_transform_point(Vector::from(self.pieces[i].pos_m));
            (0..3).all(|axis| (pos[axis] - center[axis]).abs() <= half[axis])
        }))
    }
    pub(crate) fn check_region(&self, op: &Op) -> Result<bool, crate::SimulationError> {
        let corners;
        let prism;
        let (polygon, shape, origin, link, inside) = match op {
            Op::Region { zone, link, inside } => {
                let poly = &self
                    .field_spec
                    .zones
                    .iter()
                    .find(|z| z.id == *zone)
                    .ok_or_else(|| format!("Unknown field zone {zone}"))?
                    .polygon_xy_m;
                let (_, shape, _) = self
                    .judging
                    .zones
                    .iter()
                    .find(|z| z.0.as_ref() == zone)
                    .ok_or("Invalid zone geometry")?;
                (poly.as_slice(), shape, Vector::ZERO, link, *inside)
            }
            Op::Rect {
                center_m: [x, y],
                half_m: [a, b],
                link,
                inside,
            } => {
                corners = [
                    [x - a, y - b],
                    [x + a, y - b],
                    [x + a, y + b],
                    [x - a, y + b],
                ];
                prism = SharedShape::cuboid(*a, *b, self.judging.projection_height);
                (
                    corners.as_slice(),
                    &prism,
                    Vector::new(*x, *y, 0.),
                    link,
                    *inside,
                )
            }
            _ => unreachable!(),
        };
        let edges = polygon.iter().zip(polygon.iter().cycle().skip(1));
        let winding = edges
            .clone()
            .map(|(a, b)| a[0] * b[1] - a[1] * b[0])
            .sum::<f64>()
            .signum();
        let mut found = false;
        let sim = &self.engine.sim;
        for (id, &body) in &self.robot_physics.links {
            if !link.is_empty() && link != id {
                continue;
            }
            for &ch in sim.bodies[body].colliders() {
                let c = &sim.colliders[ch];
                if !c.is_enabled() || c.is_sensor() {
                    continue;
                }
                found = true;
                if inside {
                    let solid = c
                        .shape()
                        .as_support_map()
                        .ok_or("Containment requires convex robot solids")?;
                    for (a, b) in edges.clone() {
                        let out = Vector::new(b[1] - a[1], a[0] - b[0], 0.) * winding;
                        if out.length_squared() == 0. {
                            continue;
                        }
                        let p = solid.support_point(c.position(), out);
                        if (p - Vector::new(a[0], a[1], 0.)).dot(out) > 1e-9 * out.length() {
                            return Ok(false);
                        }
                    }
                } else {
                    let at =
                        Pose::from_translation(origin + Vector::Z * c.compute_aabb().center().z);
                    if query::intersection_test(&at, shape.as_ref(), c.position(), c.shape())
                        .map_err(|_| "Unsupported region intersection")?
                        .intersecting
                    {
                        return Ok(true);
                    }
                }
            }
        }
        if !found {
            return Err(format!("No physical colliders for robot link '{link}'").into());
        }
        Ok(inside)
    }
}
