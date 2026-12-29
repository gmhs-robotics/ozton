//! Horizontal scrubbing uses the initial pointer and joint value so input
//! coalescing and frame rate cannot change the result.
use super::{JointKind, SimConfigPanel};

pub(super) struct Drag {
    x: f32,
    initial: f64,
    per_pixel: f64,
    moved: bool,
}

impl SimConfigPanel {
    pub(crate) fn begin_joint_drag(&mut self, body: &str, x: f32, width: f32) {
        self.pose.drag = None;
        let Some(spec) = self.spec.as_ref() else {
            return;
        };
        if self.pose.pending.is_some() || width <= 0. {
            return;
        }
        self.pose.target_entry = None;
        self.pose.picking = false;
        if let Some(motion) = &self.pose.motion {
            let Some(j) = spec
                .joints
                .iter()
                .find(|j| Some(&j.id) == self.pose.selection.as_ref())
            else {
                return;
            };
            let JointKind::Revolute { limits_rad, .. } = j.kind;
            self.pose.drag = Some(Drag {
                x,
                initial: motion.frame.as_ref().map_or(motion.target, |f| f.angle),
                per_pixel: limits_rad.map_or(std::f64::consts::TAU, |[lo, hi]| hi - lo)
                    / f64::from(width),
                moved: false,
            });
            return;
        }
        let p = &spec.components;
        let (id, offsets, range) =
            if let Some(j) = spec.joints.iter().find(|j| j.child_body == body) {
                let JointKind::Revolute { limits_rad, .. } = j.kind;
                (
                    &j.id,
                    &p.start_joints_rad,
                    limits_rad.map_or(std::f64::consts::TAU, |[lo, hi]| hi - lo),
                )
            } else if let Some((id, _)) = p.slides.iter().find(|(_, s)| {
                spec.cad
                    .iter()
                    .flat_map(|c| &c.connectors)
                    .any(|c| c.id == s.carriage && c.body_id == body)
            }) {
                let Ok([a, b]) = spec.slide_limits(id) else {
                    return;
                };
                (id, &p.start_slides_m, b - a)
            } else {
                self.pose.selection = None;
                self.pose.message = Some("Select a hinged part or a guided carriage.".into());
                return;
            };
        self.pose.selection = Some(id.clone());
        self.pose.message = None;
        self.pose.drag = Some(Drag {
            x,
            initial: offsets.get(id).copied().unwrap_or_default(),
            per_pixel: range / f64::from(width),
            moved: false,
        });
    }

    pub(crate) fn drag_joint(&mut self, x: f32, finish: bool) -> bool {
        let Some(mut drag) = self.pose.drag.take() else {
            return false;
        };
        let delta = x - drag.x;
        drag.moved |= delta.abs() >= 3.;
        if drag.moved {
            self.edit_selected_joint(drag.initial + f64::from(delta) * drag.per_pixel);
        }
        if !finish {
            self.pose.drag = Some(drag);
        }
        true
    }

    pub(crate) fn cancel_joint_drag(&mut self) {
        self.pose.drag = None;
    }

    pub(super) fn edit_selected_joint(&mut self, value: f64) {
        let (Some(id), Some(spec), Some(bundle)) = (&self.pose.selection, &self.spec, &self.bundle)
        else {
            return;
        };
        let mut profiles;
        if let Some(j) = spec.joints.iter().find(|j| j.id == *id) {
            let JointKind::Revolute { limits_rad, .. } = j.kind;
            let angle = limits_rad.map_or(value, |[lo, hi]| value.clamp(lo, hi));
            self.pose.target_entry = None;
            if self.pose.physics {
                if self.pose.motion.is_none()
                    && angle
                        == spec
                            .components
                            .start_joints_rad
                            .get(id)
                            .copied()
                            .unwrap_or_default()
                {
                    return;
                }
                if !angle.is_finite() {
                    return;
                }
                self.pose.message = None;
                let motion = self.pose.motion.get_or_insert_with(|| {
                    super::motion::Motion::new(spec.clone(), id.clone(), self.revision, angle)
                });
                motion.target = angle;
                motion.resume();
                return;
            }
            profiles = bundle.overrides.components.clone();
            if profiles.start_joints_rad.get(id).copied() == Some(angle) {
                return;
            }
            match spec.joint_edit(id, angle) {
                Ok(set) => profiles.start_joints_rad.extend(set),
                Err(e) => {
                    self.pose.message = Some(e.to_string());
                    return;
                }
            }
        } else if let Ok([a, b]) = spec.slide_limits(id) {
            profiles = bundle.overrides.components.clone();
            let value = value.clamp(a, b);
            if profiles.start_slides_m.insert(id.clone(), value) == Some(value) {
                return;
            }
        } else {
            return;
        }
        self.update_pose(profiles, false);
    }
}
