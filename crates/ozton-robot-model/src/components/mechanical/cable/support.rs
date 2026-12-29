use ozton_rigid_body::CONTACT_TOLERANCE_M as TOL;
use rapier3d_f64::prelude::{Pose, Rotation, Vector};

use super::{Winding, geometry::Site};
use crate::{BodySpec, CadConnector, ColliderShape, JointKind, SimRobotSpec};

/// Circular section at the selected mate, in the connector body's frame.
pub struct Profile<'a> {
    pub body_id: &'a str,
    /// Transform from the mate frame to the surface owner's local frame.
    pub to_body: Pose,
    pub center: Vector,
    pub axis: Vector,
    pub radius_m: f64,
    pub occurrence: &'a [String],
}

fn cylinder(body: &BodySpec, point: Vector) -> Option<Profile<'_>> {
    body.colliders
        .iter()
        .filter_map(|col| {
            let ColliderShape::Cylinder {
                half_height_m,
                radius_m,
            } = col.shape
            else {
                return None;
            };
            let axis = Rotation::from_array(col.local_quat_xyzw) * Vector::Z;
            let origin = Vector::from(col.local_pos_m);
            let station = (point - origin).dot(axis);
            let center = origin + station * axis;
            (!col.is_sensor
                && station.abs() <= half_height_m
                && point.distance(center) <= radius_m + TOL)
                .then_some(Profile {
                    body_id: &body.id,
                    to_body: Pose::IDENTITY,
                    center,
                    axis,
                    radius_m,
                    occurrence: &col.occurrence,
                })
        })
        .max_by(|a, b| {
            let centered = |p: &Profile| p.center.distance(point) <= TOL;
            centered(a)
                .cmp(&centered(b))
                .then_with(|| a.radius_m.total_cmp(&b.radius_m))
        })
}

mod section;
use section::rim;

pub fn support<'a>(robot: &'a SimRobotSpec, c: &CadConnector) -> Option<Profile<'a>> {
    let body = robot.bodies.iter().find(|b| b.id == c.body_id)?;
    let point = Vector::from(c.position_body_m);
    let local = cylinder(body, point);
    if local
        .as_ref()
        .is_some_and(|p| p.center.distance(point) <= TOL)
    {
        return local;
    }
    // A mate may be exported on the stationary mount. The surface and
    // the reaction at its tangent belong to the actual collider owner.
    robot
        .joints
        .iter()
        .filter(|j| j.parent_body == c.body_id || j.child_body == c.body_id)
        .filter_map(|j| {
            let child = robot.bodies.iter().find(|b| b.id == j.child_body)?;
            let JointKind::Revolute { axis, .. } = j.kind;
            let axis = Vector::from(axis).try_normalize()?;
            let parent = robot.bodies.iter().find(|b| b.id == j.parent_body)?;
            let to_child = Rotation::from_array(child.initial_quat_xyzw).inverse()
                * Rotation::from_array(parent.initial_quat_xyzw);
            let direction = to_child * axis;
            if child.id == c.body_id {
                let mount = Vector::from(j.child_anchor_m);
                let at = mount + direction * (point - mount).dot(direction);
                return rim(child, at, direction)
                    .filter(|p| point.distance(at) <= p.radius_m + TOL);
            }
            let mount = Vector::from(j.parent_anchor_m);
            let station = (point - mount).dot(axis);
            let center = mount + station * axis;
            let at = Vector::from(j.child_anchor_m) + station * direction;
            cylinder(child, at)
                .filter(|p| p.center.distance(at) <= TOL && p.axis.cross(direction).length() < 1e-6)
                .into_iter()
                .chain(rim(child, at, direction))
                .filter(|p| center.distance(point) <= p.radius_m + TOL)
                .max_by(|a, b| a.radius_m.total_cmp(&b.radius_m))
                .map(|p| Profile {
                    axis,
                    center,
                    to_body: Pose::from_parts(at - to_child * center, to_child),
                    ..p
                })
        })
        .chain(local)
        .min_by(|a, b| {
            a.center
                .distance(point)
                .total_cmp(&b.center.distance(point))
        })
}

pub(super) enum Contact {
    Guide,
    Endpoint(Option<super::Tie>),
}

impl<P: Copy> Site<P> {
    pub(super) fn bind(
        robot: &SimRobotSpec,
        c: &CadConnector,
        bind: &mut impl FnMut(&str) -> P,
        winding: Option<Winding>,
        rope_radius: f64,
        contact: Contact,
    ) -> Result<Self, crate::ModelError> {
        let point = Vector::from(c.position_body_m);
        let Some(turn) = winding else {
            return Ok(Site {
                body: bind(&c.body_id),
                center: point,
                axis: Vector::ZERO,
                radius: 0.,
                tie: None,
            });
        };
        let p = support(robot, c).ok_or_else(|| format!("{} needs a round support", c.name))?;
        let site = Site {
            body: bind(p.body_id),
            center: p.center,
            axis: if turn == Winding::Negative {
                -p.axis
            } else {
                p.axis
            },
            radius: p.radius_m + rope_radius,
            tie: None,
        }
        .world(p.to_body);
        if let Contact::Endpoint(tie) = contact {
            site.attach(p.to_body.transform_point(point), tie, &c.name)
        } else {
            Ok(site)
        }
    }
}
