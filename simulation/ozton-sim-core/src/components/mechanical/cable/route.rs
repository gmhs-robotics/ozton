use rapier3d_f64::prelude::Vector;

use super::{Cable, Release};
use crate::{CadConnector, SimRobotSpec};

pub(crate) fn connector<'a>(
    robot: &'a SimRobotSpec,
    id: &str,
) -> Result<&'a CadConnector, crate::SimulationError> {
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
    crate::physics::pose(b.initial_pos_local_m, b.initial_quat_xyzw)
        .transform_point(c.position_body_m.into())
}

pub(super) struct Guide<P> {
    pub entry: P,
    pub exit: P,
    pub wrap_m: f64,
    pub release: Option<Release>,
    pub elapsed: f64,
    pub derailed: bool,
}

pub(super) struct Route<P> {
    pub start: P,
    pub guides: Vec<Guide<P>>,
    pub end: P,
}

impl<P: Copy> Route<P> {
    /// Visit only free spans. Wrapped portions move rigidly with their supports.
    pub fn measure(&self, mut span: impl FnMut(P, P) -> f64) -> f64 {
        let mut length = 0.0;
        let mut prev = self.start;
        for guide in self.guides.iter().filter(|g| !g.derailed) {
            length += span(prev, guide.entry) + guide.wrap_m;
            prev = guide.exit;
        }
        length + span(prev, self.end)
    }
}

impl Cable {
    pub(super) fn route<P>(
        &self,
        robot: &SimRobotSpec,
        mut bind: impl FnMut(&CadConnector) -> P,
    ) -> Result<Route<P>, crate::SimulationError> {
        let find = |id: &str| connector(robot, id);
        let start = find(&self.start)?;
        let end = find(&self.end)?;
        if start.id == end.id {
            return Err("choose two distinct cable ends".into());
        }
        let mut guides = Vec::new();
        for (i, p) in self.pulleys.iter().enumerate() {
            let entry = find(&p.entry)?;
            let exit = find(p.exit.as_ref().unwrap_or(&p.entry))?;
            let chord = Vector::from(entry.position_body_m).distance(exit.position_body_m.into());
            if entry.body_id != exit.body_id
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
                entry: bind(entry),
                exit: bind(exit),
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
        Ok(Route {
            start: bind(start),
            guides,
            end: bind(end),
        })
    }

    /// Length of the taut path at the CAD pose, including all fixed wraps.
    pub fn initial_path_m(&self, robot: &SimRobotSpec) -> Result<f64, crate::SimulationError> {
        let route = self.route(robot, |c| position(robot, c))?;
        let mut valid = true;
        let length = route.measure(|a, b| {
            let d = a.distance(b);
            valid &= d > 0.0;
            d
        });
        if !valid || !length.is_finite() {
            return Err("each free span needs two separated points".into());
        }
        Ok(length)
    }

    pub fn validate(&self, robot: &SimRobotSpec) -> Result<(), crate::SimulationError> {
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
        self.initial_path_m(robot)?;
        Ok(())
    }
}
