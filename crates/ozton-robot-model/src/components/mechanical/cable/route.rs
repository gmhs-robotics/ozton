use rapier3d_f64::prelude::Vector;

use super::{Cable, Release, Winding, geometry::Site};
use crate::{CadConnector, SimRobotSpec};

pub fn connector<'a>(
    robot: &'a SimRobotSpec,
    id: &str,
) -> Result<&'a CadConnector, crate::ModelError> {
    let mut matches = robot
        .cad
        .iter()
        .flat_map(|cad| &cad.connectors)
        .filter(|c| c.id == id);
    let c = matches
        .next()
        .ok_or_else(|| format!("missing connector '{id}'"))?;
    if id.trim().is_empty()
        || matches.next().is_some()
        || !robot.bodies.iter().any(|b| b.id == c.body_id)
        || !Vector::from(c.position_body_m).is_finite()
    {
        return Err(format!("invalid or ambiguous connector '{id}'").into());
    }
    Ok(c)
}

pub(crate) fn position(robot: &SimRobotSpec, c: &CadConnector) -> Vector {
    let b = robot
        .bodies
        .iter()
        .find(|b| b.id == c.body_id)
        .expect("resolved body");
    ozton_rigid_body::pose(b.initial_pos_local_m, b.initial_quat_xyzw)
        .transform_point(c.position_body_m.into())
}

#[derive(Clone)]
pub(super) struct Guide<P> {
    pub entry: Site<P>,
    pub exit: Site<P>,
    pub wrap_m: f64,
    pub release: Option<Release>,
    pub elapsed: f64,
    pub derailed: bool,
    pub contact: Option<(usize, Winding)>,
    pub angle: Option<f64>,
}

#[derive(Clone)]
pub(super) struct Route<P> {
    pub start: Site<P>,
    pub spacers: Vec<Site<P>>,
    pub guides: Vec<Guide<P>>,
    pub angles: Vec<f64>,
    pub end: Site<P>,
}

pub use super::support::{Profile, support};
impl Cable {
    pub(super) fn route<P: Copy>(
        &self,
        robot: &SimRobotSpec,
        mut bind: impl FnMut(&CadConnector) -> P,
    ) -> Result<Route<P>, crate::ModelError> {
        let find = |id: &str| connector(robot, id);
        let start = find(&self.start)?;
        let end = find(&self.end)?;
        if start.id == end.id {
            return Err("choose two distinct cable ends".into());
        }
        let mut site = |c: &CadConnector, winding| {
            Site::bind(robot, c, bind(c), winding, self.rope.properties().0 * 0.5)
        };
        let spacers = self
            .spacers
            .iter()
            .map(|id| site(find(id)?, Some(Winding::Positive)))
            .collect::<Result<Vec<_>, _>>()?;
        let mut guides = Vec::new();
        if !self.spacers.is_empty()
            && self
                .pulleys
                .iter()
                .any(|p| p.winding.is_none() || p.release.is_some())
        {
            return Err("Use either automatic spacer contacts or manual guides.".into());
        }
        for (i, p) in self.pulleys.iter().enumerate() {
            let entry = find(&p.entry)?;
            let exit = find(p.exit.as_ref().unwrap_or(&p.entry))?;
            let chord = Vector::from(entry.position_body_m).distance(exit.position_body_m.into());
            if (p.winding.is_some() && p.exit.is_some())
                || entry.body_id != exit.body_id
                || !p.wrap_m.is_finite()
                || p.wrap_m < chord
                || (p.exit.is_some() && chord == 0.0)
                || (p.exit.is_none() && p.wrap_m != 0.0)
            {
                return Err(format!(
                    "pulley {} needs one support and a wrap at least as long as the chord",
                    i + 1
                )
                .into());
            }
            if let Some(r) = p.release
                && (!r.slack_m.is_finite()
                    || r.slack_m <= 0.0
                    || !r.duration_s.is_finite()
                    || r.duration_s < 0.0)
            {
                return Err(format!(
                    "pulley {} needs positive release slack and nonnegative duration",
                    i + 1
                )
                .into());
            }
            guides.push(Guide {
                contact: if let Some(turn) = p.winding {
                    Some((
                        self.spacers
                            .iter()
                            .position(|id| id == &p.entry)
                            .ok_or("Wrap needs a selected spacer")?,
                        turn,
                    ))
                } else {
                    None
                },
                angle: None,
                entry: site(entry, p.winding)?,
                exit: site(exit, p.winding)?,
                wrap_m: p.wrap_m,
                release: p.release,
                elapsed: 0.0,
                derailed: false,
            });
        }
        if let Some(w) = &self.winch
            && (!w.radius_m.is_finite()
                || w.radius_m <= 0.0
                || !robot
                    .joints
                    .iter()
                    .any(|j| j.id == w.joint && j.parent_body == start.body_id))
        {
            return Err(
                "choose a positive drum radius and a joint mounted on the start support".into(),
            );
        }
        // Drawings saved before off-axis tie holes were recognized stored these as points.
        let terminal = |c, surface: bool| {
            (surface || (self.selected_only && support(robot, c).is_some()))
                .then_some(Winding::Positive)
        };
        Ok(Route {
            spacers,
            start: site(start, terminal(start, self.surface_start))?
                .attach(start, self.start_tie)?,
            guides,
            angles: Vec::new(),
            end: site(end, terminal(end, self.surface_end))?.attach(end, self.end_tie)?,
        })
    }

    /// Taut path at the initial pose. Manual guide routes retain the CAD reference pose.
    pub fn initial_path_m(&self, robot: &SimRobotSpec) -> Result<f64, crate::ModelError> {
        let poses = if self.selected_only {
            robot.starting_poses()?
        } else {
            Default::default()
        };
        let mut route = self.route(robot, |c| {
            if let Some(p) = poses.get(&c.body_id) {
                return *p;
            }
            let b = robot.bodies.iter().find(|b| b.id == c.body_id).unwrap();
            ozton_rigid_body::pose(b.initial_pos_local_m, b.initial_quat_xyzw)
        })?;
        route
            .follow(|pose| pose)
            .and_then(|_| route.visit(|pose| pose, |_, _, _, _| {}, |_| {}))
            .ok_or_else(|| "No clear tangent. Check spacer spacing and alignment.".into())
    }

    pub fn validate(&self, robot: &SimRobotSpec) -> Result<(), crate::ModelError> {
        let (diameter, modulus, strength) = self.rope.properties();
        if [
            diameter,
            modulus,
            strength,
            self.length_m,
            self.rope.axial_rigidity() / self.length_m,
        ]
        .iter()
        .any(|&x| !x.is_finite() || x <= 0.0)
        {
            return Err(
                "length, diameter, modulus and breaking force must be positive and finite".into(),
            );
        }
        if self
            .spacers
            .iter()
            .enumerate()
            .any(|(i, id)| id == &self.start || id == &self.end || self.spacers[..i].contains(id))
        {
            return Err("Choose distinct endpoints and spacers.".into());
        }
        self.initial_path_m(robot)?;
        Ok(())
    }
}
