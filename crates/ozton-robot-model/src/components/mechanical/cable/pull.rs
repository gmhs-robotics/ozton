use rapier3d_f64::prelude::Vector;

use super::{Cable, CablePath, Tie, geometry::Site, route::Route, terminal::winding};
use crate::{ModelError, SimRobotSpec};

/// An uncommitted line pulled through the selected CAD supports at the displayed pose.
pub struct Pull {
    path: CablePath,
    cable: Cable,
    cursor: Vector,
    holes: Vec<Option<Tie>>,
    arrival: Option<(usize, Vector)>,
}

impl Pull {
    pub fn new(robot: &SimRobotSpec, nodes: &[String], start: &str) -> Result<Self, ModelError> {
        use super::route::{connector, support};
        let mut cable = Cable {
            selected_only: true,
            start: start.into(),
            surface_start: support(robot, connector(robot, start)?).is_some(),
            ..Cable::default()
        };
        for id in nodes.iter().filter(|s| s.as_str() != start) {
            cable.end = id.clone();
            if support(robot, connector(robot, id)?).is_some() {
                cable.spacers.push(id.clone());
            }
        }
        let mut path = CablePath::bind(&cable, robot)?;
        let start = path.route.start;
        let world = start.world(path.bodies[start.body].1);
        let cursor = world.center
            + world
                .tie
                .map_or(Vector::ZERO, |t| Vector::from(t.radial) * world.radius);
        let holes = path
            .route
            .spacers
            .iter()
            .zip(&cable.spacers)
            .map(|(s, id)| {
                let c = connector(robot, id)?;
                let p = support(robot, c).ok_or("Missing round support")?;
                Ok(s.attach(
                    p.to_body.transform_point(c.position_body_m.into()),
                    None,
                    &c.name,
                )?
                .tie)
            })
            .collect::<Result<_, ModelError>>()?;
        // The free end needs a frame independent of all selected supports.
        let cursor_body = path.bodies.len();
        path.bodies
            .push((String::new(), rapier3d_f64::prelude::Pose::IDENTITY));
        path.route.end = Site {
            center: cursor,
            axis: Vector::ZERO,
            radius: 0.,
            tie: None,
            body: cursor_body,
        };
        Ok(Self {
            holes,
            arrival: None,
            path,
            cable,
            cursor,
        })
    }

    /// Subdivide long pointer jumps so a swept span cannot skip a whole spacer.
    pub fn move_to(&mut self, point: [f64; 3]) {
        let target = Vector::from(point);
        if !target.is_finite() {
            return;
        }
        let route = &mut self.path.route;
        let pose = |i: usize| self.path.bodies[i].1;
        let step = route
            .spacers
            .iter()
            .map(|s| s.radius)
            .chain(Some(route.start.radius).filter(|r| *r > 0.))
            .fold(f64::INFINITY, f64::min);
        let steps = (self.cursor.distance(target) / step).ceil().max(1.) as usize;
        for i in 1..=steps {
            let p = self.cursor.lerp(target, i as f64 / steps as f64);
            if route.guides.is_empty() && route.start.radius > 0. {
                let start = &mut route.start;
                let local = pose(start.body).inverse_transform_point(p);
                if !start.depart(local) {
                    continue;
                }
            }
            let inside = route.spacers.iter().enumerate().find_map(|(index, s)| {
                let d = pose(s.body).inverse_transform_point(p) - s.center;
                let radial = d - s.axis * d.dot(s.axis);
                (radial.length() <= s.radius).then_some((index, radial))
            });
            if let Some((index, radial)) = inside {
                if self.arrival.is_none_or(|(i, _)| i != index) {
                    let site = route.spacers[index];
                    let back = pose(site.body).rotation.inverse() * (self.cursor - target);
                    let direction = back - site.axis * back.dot(site.axis);
                    // Intersect the incoming pointer segment with the rim. Using
                    // the first interior sample would depend on the event rate.
                    self.arrival = direction.try_normalize().map(|u| {
                        let h = radial.dot(u);
                        let t = (h * h + site.radius * site.radius - radial.length_squared())
                            .max(0.)
                            .sqrt()
                            - h;
                        (index, (radial + u * t).normalize())
                    });
                }
                continue;
            }
            self.arrival = None;
            route.end.center = p;
            let _ = route.follow(pose);
        }
        self.cursor = target;
    }

    /// Turns from the first tie to its current point of departure.
    pub fn start_turns(&self) -> f64 {
        self.path.turns()[0]
    }

    pub fn diameter_m(&self) -> f64 {
        self.path.route.diameter
    }

    pub fn segments(&self, segment: impl FnMut([f64; 3], [f64; 3])) {
        if let Some((index, radial)) = self.arrival {
            self.terminated(index, radial)
                .segments(|i| self.path.bodies[i].1, segment);
        } else {
            self.path.segments(|_| None, segment);
        }
    }

    // Transfer a contacted guide into the endpoint without discarding its
    // incoming tangent or moving the tie to the near side of the drum.
    fn terminated(&self, index: usize, radial: Vector) -> Route<usize> {
        let mut route = self.path.route.clone();
        route.end = route.spacers[index];
        let turn = route
            .guides
            .iter()
            .find_map(|g| g.contact.filter(|(i, _)| *i == index).map(|(_, turn)| turn));
        route
            .guides
            .retain(|g| g.contact.is_none_or(|(i, _)| i != index));
        let prev = route.guides.last().map_or(route.start, |g| g.exit);
        let from = prev.world(self.path.bodies[prev.body].1).center;
        let end = &mut route.end;
        let d = self.path.bodies[end.body].1.inverse_transform_point(from) - end.center;
        let hole = self.holes[index];
        let radial = hole.map_or(radial, |t| Vector::from(t.radial));
        end.tie = Some(Tie {
            radial: radial.into(),
            wrap_rad: 0.,
            winding: Some(turn.unwrap_or_else(|| winding(end.axis, radial, d, false))),
        });
        route
    }

    pub fn finish(&mut self, robot: &SimRobotSpec, end: &str) -> Result<Cable, ModelError> {
        let c = super::route::connector(robot, end)?;
        let center = if let Some(i) = self.cable.spacers.iter().position(|id| id == end) {
            let site = self.path.route.spacers[i];
            site.world(self.path.bodies[site.body].1).center
        } else {
            robot.starting_poses()?.get(&c.body_id).map_or_else(
                || super::route::position(robot, c),
                |pose| pose.transform_point(c.position_body_m.into()),
            )
        };
        self.move_to(center.into());
        let mut cable = self.cable.clone();
        cable.end = end.into();
        cable.surface_end = cable.spacers.iter().any(|id| id == end);
        cable.start_tie = self.path.route.start.tie;
        if let Some((i, r)) = self.arrival
            && cable.spacers[i] == end
        {
            cable.end_tie = self.terminated(i, r).end.tie;
        }
        for g in &self.path.route.guides {
            let Some((index, winding)) = g.contact else {
                continue;
            };
            let id = &cable.spacers[index];
            if id != end {
                cable.pulleys.push(super::Pulley {
                    entry: id.clone(),
                    winding: Some(winding),
                    ..Default::default()
                });
            }
        }
        cable.spacers.retain(|id| id != end);
        cable.length_m = cable.initial_path_m(robot)?;
        cable.validate(robot)?;
        Ok(cable)
    }
}
