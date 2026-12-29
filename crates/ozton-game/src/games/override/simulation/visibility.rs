use rapier3d_f64::{
    math::{Pose, Rotation, Vector},
    parry::{query::contact, shape::Cylinder},
};

use super::*;
pub(super) struct Stacks {
    pub goal: Vec<Option<usize>>,
    pub hidden: Vec<[bool; 2]>,
}

// A cavity or pin half is a finite cylinder, including when inverted or leaning.
struct Volume {
    pose: Pose,
    shape: Cylinder,
    reach: f64,
}
impl Volume {
    fn new(center: Vector, orientation: Rotation, half: f64, radius: f64) -> Self {
        Self {
            pose: Pose::from_parts(
                center,
                orientation * Rotation::from_rotation_x(core::f64::consts::FRAC_PI_2),
            ),
            shape: Cylinder::new(half, radius),
            reach: half.hypot(radius),
        }
    }
    fn overlaps(&self, other: &Self) -> bool {
        // Reject disjoint bounding spheres before rotating axes or running GJK.
        let reach = self.reach + other.reach;
        if self
            .pose
            .translation
            .distance_squared(other.pose.translation)
            >= reach * reach
        {
            return false;
        }
        // Parallel cylinder contact at coincident end planes is degenerate
        // for GJK/EPA. Test the axial and radial intervals directly.
        let axis = self.pose.rotation * Vector::Y;
        let other_axis = other.pose.rotation * Vector::Y;
        if axis.cross(other_axis).length_squared() < 1e-20 {
            let d = other.pose.translation - self.pose.translation;
            let axial = d.dot(axis);
            return axial.abs() < self.shape.half_height + other.shape.half_height - 1e-9
                && (d - axis * axial).length_squared()
                    < (self.shape.radius + other.shape.radius - 1e-9).powi(2);
        }
        contact(&self.pose, &self.shape, &other.pose, &other.shape, 0.)
            .is_ok_and(|r| r.is_some_and(|p| p.dist < -1e-9))
    }
}

impl Stacks {
    pub fn build(spec: &FieldSpec, pieces: &[DynamicPieceState]) -> Self {
        let mut stacks = Self {
            goal: vec![None; pieces.len()],
            hidden: vec![[false; 2]; pieces.len()],
        };
        let mut halves = Vec::new();
        let mut cavities = Vec::new();
        for (i, p) in pieces.iter().enumerate().filter(|(_, p)| p.active) {
            let q = Rotation::from_array(p.quat_xyzw).normalize();
            let h = p.half_len_m * 0.5;
            for half in 0..2 {
                let center = Vector::from(p.pos_m) + q * Vector::Z * if half == 0 { -h } else { h };
                match p.kind {
                    // Ignore contact at the dividing plane.
                    GamePieceKind::Pin => {
                        halves.push((i, half, Volume::new(center, q, h, p.radius_m)));
                    }
                    GamePieceKind::Cup => cavities.push((
                        i,
                        p.cup_top_opaque == (half == 1),
                        Volume::new(center, q, h, p.radius_m * 0.8),
                    )),
                    _ => {}
                }
            }
        }
        let mut edges = vec![Vec::new(); pieces.len()];
        let mut queue = std::collections::VecDeque::new();
        // Only a unique occupant can extend the placement graph. Occlusion
        // still applies to any half inside an overcrowded opaque cavity.
        let mut invalid = vec![false; pieces.len()];
        let mut occupant = |volume: &Volume, opaque: bool| {
            let mut hits =
                halves
                    .iter()
                    .filter(|(_, _, v)| volume.overlaps(v))
                    .map(|(i, half, _)| {
                        stacks.hidden[*i][*half] |= opaque;
                        *i
                    });
            let first = hits.next();
            let first = first?;
            let mut unique = true;
            for other in hits {
                invalid[first] = true;
                invalid[other] = true;
                unique = false;
            }
            unique.then_some(first)
        };
        for (g, goal) in spec.goals.iter().enumerate() {
            let [x, y] = goal.center_m;
            let h = (goal.top_m - goal.riser_m) * 0.5;
            let vol = Volume::new(
                Vector::new(x, y, goal.top_m - h),
                Rotation::IDENTITY,
                h,
                goal.opening_radius_m,
            );
            if let Some(pin) = occupant(&vol, true) {
                queue.push_back((pin, g));
            }
        }
        for (cup, opaque, vol) in cavities {
            if let Some(pin) = occupant(&vol, opaque) {
                edges[pin].push(cup);
                edges[cup].push(pin);
            }
        }
        while let Some((i, g)) = queue.pop_front() {
            if invalid[i] || stacks.goal[i].is_some() {
                continue;
            }
            stacks.goal[i] = Some(g);
            queue.extend(edges[i].iter().map(|&other| (other, g)));
        }
        stacks
    }
}
