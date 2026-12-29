//! Carry the contact path through a starting-pose edit. A final quaternion
//! alone cannot distinguish zero travel from several complete rotations.
use std::f64::consts::FRAC_PI_2;

use super::{Cable, CablePath, InstalledCable, Pulley, route::Route};
use crate::{ModelError, SimRobotSpec, components::ComponentProfiles};

impl<P> Route<P> {
    pub(super) fn save_contacts(&self, cable: &mut Cable) {
        cable.start_tie = self.start.tie;
        cable.end_tie = self.end.tie;
        if !cable.spacers.is_empty() {
            cable.pulleys = self
                .guides
                .iter()
                .filter_map(|guide| {
                    let (i, winding) = guide.contact?;
                    Some(Pulley {
                        entry: cable.spacers[i].clone(),
                        winding: Some(winding),
                        ..Default::default()
                    })
                })
                .collect();
        }
    }
}

impl InstalledCable {
    /// Retain contacts from the most recent tension solve.
    pub fn save_contacts(&self, cable: &mut Cable) {
        self.route.save_contacts(cable);
    }
}

impl SimRobotSpec {
    /// Move tied points with their surfaces without resizing the cut string.
    pub fn follow_strings(&self, target: &mut ComponentProfiles) -> Result<(), ModelError> {
        if target.cables.is_empty() {
            return Ok(());
        }
        let mut paths = target
            .cables
            .iter()
            .map(|(id, c)| Ok((id.clone(), CablePath::new(c, self)?)))
            .collect::<Result<Vec<_>, ModelError>>()?;
        let mut pose = target.clone();
        let mut steps = 1usize;
        let mut rotations = Vec::new();
        for j in &self.joints {
            let at =
                |p: &ComponentProfiles| p.start_joints_rad.get(&j.id).copied().unwrap_or_default();
            let from = at(&self.components);
            let delta = at(target) - from;
            if delta != 0. {
                // Keep each rotation below the half-turn ambiguity in atan2.
                steps = steps.max((delta.abs() / FRAC_PI_2).ceil() as usize);
                rotations.push((&j.id, from, delta));
            }
        }
        // Bound work for an untrusted numeric entry in the editor.
        if steps > u16::MAX as usize {
            return Err("Rotation is too large to trace in one pose edit.".into());
        }
        for step in 1..=steps {
            let t = step as f64 / steps as f64;
            for &(id, from, delta) in &rotations {
                pose.start_joints_rad.insert(id.clone(), from + t * delta);
            }
            let poses = self.poses_for(if step == steps { target } else { &pose })?;
            for (id, path) in &mut paths {
                path.route
                    .follow(|i| {
                        let (body, rest) = &path.bodies[i];
                        poses.get(body).copied().unwrap_or(*rest)
                    })
                    .ok_or_else(|| format!("Cannot trace {id} through this pose."))?;
            }
        }
        for (id, path) in paths {
            path.route
                .save_contacts(target.cables.get_mut(&id).expect("bound cable"));
        }
        Ok(())
    }
}
