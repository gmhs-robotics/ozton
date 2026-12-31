//! Bind surface identities to Rapier colliders and resolve rigid contact friction.

use rapier3d_f64::prelude::*;

use crate::materials::{ContactMaterial, DEFAULT_PEAK_SLIP_MPS, friction_between};

// Rapier exposes a single u128 for collider metadata. Keep the field/robot tag in
// the low 64 bits and use the upper bits for the material, wheel-solver, and optical flags.
const MATERIAL_SHIFT: u32 = 64;
const WHEEL_FLAG: u128 = 1 << 72;
const OPTICAL_CLEAR_FLAG: u128 = 1 << 73;

// Zero marks an ordinary collider. Wheel and flex bindings share this slot
// because a compliant tread never also runs the rigid wheel solver.
const BINDING_SHIFT: u32 = 74;
pub(super) fn bind_index(collider: &mut Collider, index: usize) {
    collider.user_data |= (index as u128 + 1) << BINDING_SHIFT;
}
pub(super) fn binding_index(collider: &Collider) -> Option<usize> {
    ((collider.user_data >> BINDING_SHIFT) as usize).checked_sub(1)
}

pub(super) fn collider_material(
    collider: ColliderBuilder,
    tag: u128,
    material: ContactMaterial,
    wheel: bool,
) -> ColliderBuilder {
    robot_collider_material(collider, tag, material, wheel, false)
}

pub(super) fn robot_collider_material(
    collider: ColliderBuilder,
    tag: u128,
    material: ContactMaterial,
    wheel: bool,
    optically_clear: bool,
) -> ColliderBuilder {
    debug_assert!(tag <= u64::MAX as u128);
    let mut data = tag | u128::from(material.index()) << MATERIAL_SHIFT;
    if wheel {
        data |= WHEEL_FLAG;
    }
    if optically_clear {
        data |= OPTICAL_CLEAR_FLAG;
    }
    collider
        .user_data(data)
        .active_hooks(if tag == super::world::ROBOT {
            ActiveHooks::MODIFY_SOLVER_CONTACTS | ActiveHooks::FILTER_CONTACT_PAIRS
        } else {
            ActiveHooks::MODIFY_SOLVER_CONTACTS
        })
}

/// Rapier stores each manifold in pair order. The boolean selects the local
/// point and normal belonging to the requested collider.
pub(super) fn active_contacts(
    phase: &NarrowPhase,
    handle: ColliderHandle,
) -> impl Iterator<Item = (&ContactPair, ColliderHandle, bool)> {
    phase
        .contact_pairs_with(handle)
        .filter(|pair| pair.has_any_active_contact())
        .map(move |pair| {
            let first = pair.collider1 == handle;
            let other = if first {
                pair.collider2
            } else {
                pair.collider1
            };
            (pair, other, first)
        })
}

pub(super) fn tag(collider: &Collider) -> u128 {
    collider.user_data & u64::MAX as u128
}

pub(super) fn material(collider: &Collider) -> ContactMaterial {
    let index = (collider.user_data >> MATERIAL_SHIFT) as u8;
    ContactMaterial::from_index(index)
}

pub(super) fn is_wheel(collider: &Collider) -> bool {
    collider.user_data & WHEEL_FLAG != 0
}

pub(super) fn is_optically_clear(collider: &Collider) -> bool {
    collider.user_data & OPTICAL_CLEAR_FLAG != 0
}

pub(super) fn tire_friction(a: &Collider, b: &Collider, grip_scale: f64) -> crate::FrictionPair {
    let surfaces = [material(a), material(b)];
    let mut pair = friction_between(surfaces[0], surfaces[1]);
    if surfaces.contains(&ContactMaterial::EVA_FOAM) {
        pair.peak *= grip_scale;
        pair.sliding *= grip_scale;
    }
    pair
}

pub(super) struct MaterialHooks<'a> {
    pub robot: &'a super::robot::RobotPhysics,
    pub dt: f64,
    pub parts: Option<&'a crate::field::setup::FieldComponents>,
    pub bounds: &'a super::bounds::Bounds,
}

impl PhysicsHooks for MaterialHooks<'_> {
    fn filter_contact_pair(&self, context: &PairFilterContext<'_>) -> Option<SolverFlags> {
        if !self.bounds.intersects(context)
            || self
                .robot
                .fits
                .contains(context.collider1, context.collider2)
        {
            return None;
        }
        for (surface, other) in [
            (context.collider1, context.collider2),
            (context.collider2, context.collider1),
        ] {
            if let Some(mesh) = context.colliders[surface].deformable_mesh_ref()
                && self
                    .robot
                    .rubber_bands
                    .iter()
                    .any(|(_, band)| band.handle() == mesh.body && band.is_mounted_to(other))
            {
                return None;
            }
        }
        Some(SolverFlags::default())
    }

    fn modify_solver_contacts(&self, context: &mut ContactModificationContext<'_>) {
        let a = &context.colliders[context.collider1];
        let b = &context.colliders[context.collider2];
        let ModifiableContacts::Rigid(contacts) = &mut context.contacts else {
            return;
        };
        // Leave the web to the spring solver. The hub and flat end faces
        // remain hard constraints even while the tread is compressed.
        let stroke = self.robot.flex.stroke(a, *contacts.normal)
            + self.robot.flex.stroke(b, *contacts.normal);
        if stroke > 0. {
            for point in contacts.solver_contacts.iter_mut() {
                point.dist += stroke;
            }
        }
        let body1 = context.rigid_body1.and_then(|h| context.bodies.get(h));
        let body2 = context.rigid_body2.and_then(|h| context.bodies.get(h));
        let normal = *contacts.normal;
        let velocity = |collider: &Collider, body: Option<&RigidBody>, subshape, point| {
            collider
                .deformable_mesh_ref()
                .and_then(|mesh| self.bounds.band_velocity(mesh, subshape, point))
                .unwrap_or_else(|| body.map_or(Vector::ZERO, |body| body.velocity_at_point(point)))
        };
        let relative_velocity = |point: &SolverContact| {
            velocity(a, body1, contacts.manifold.subshape1, point.anchor1)
                - velocity(b, body2, contacts.manifold.subshape2, point.anchor2)
        };
        // Keep the wide field prediction envelope for fast bodies. Within an
        // assembly, one contact tolerance plus one step of closing motion
        // avoids solving stationary clearances as speculative constraints.
        if tag(a) == super::world::ROBOT && tag(b) == super::world::ROBOT {
            let margin = super::CONTACT_TOLERANCE_M;
            contacts.solver_contacts.retain(|point| {
                if point.dist <= margin {
                    return true;
                }
                point.dist - relative_velocity(point).dot(normal) * self.dt <= margin
            });
            if contacts.solver_contacts.is_empty() {
                return;
            }
        }
        // Wheel pairs share one rigid constraint.
        let wheel = if is_wheel(a) != is_wheel(b) {
            let (tire, other) = if is_wheel(a) { (a, b) } else { (b, a) };
            let Some(entry) =
                binding_index(tire).and_then(|index| self.robot.wheel_colliders.get(index))
            else {
                *contacts.friction = 0.;
                return;
            };
            if entry.rollers.is_some() {
                // Project out the roller direction here. The finite roller bank
                // consumes this slip once, using Rapier’s solved normal impulse.
                let axle = context.bodies[entry.body].rotation() * entry.spin_axis_local;
                let lateral = (axle - normal * normal.dot(axle)).normalize_or_zero();
                for point in contacts.solver_contacts.iter_mut() {
                    point.tangent_velocity = -lateral * relative_velocity(point).dot(lateral);
                }
            }
            Some((entry, tag(other) == super::world::FLOOR))
        } else {
            None
        };
        let slip = contacts
            .solver_contacts
            .iter()
            .fold(0.0_f64, |slip, point| {
                let relative = relative_velocity(point) + point.tangent_velocity;
                slip.max((relative - normal * relative.dot(normal)).length())
            });
        *contacts.friction = if let Some((entry, floor)) = wheel {
            let pair = tire_friction(a, b, entry.wheel.foam_grip_scale.unwrap_or(1.));
            let grip = if floor
                && let Some(parts) = self.parts
                && !contacts.solver_contacts.is_empty()
            {
                // One friction coefficient per manifold. Sample at its centroid.
                let points = &contacts.solver_contacts;
                let p = points.iter().map(|c| c.anchor1).sum::<Vector>() / points.len() as f64;
                parts.grip(p.x, p.y).max(0.)
            } else {
                1.
            };
            entry.wheel.traction(slip, pair) * grip
        } else {
            friction_between(material(a), material(b)).at_slip(slip, DEFAULT_PEAK_SLIP_MPS)
        };
    }
}

#[test]
fn robot_clearance_is_solved_when_it_can_close_within_the_step() {
    let contact = |speed| {
        let mut scene = super::world::PhysicsScene::default();
        scene.sim.integration_parameters = super::world::integration_parameters();
        for (x, v) in [(0., speed), (0.021, 0.)] {
            scene.sim.insert(
                RigidBodyBuilder::dynamic()
                    .translation(Vector::X * x)
                    .linvel(Vector::X * v),
                collider_material(
                    ColliderBuilder::ball(0.01),
                    super::world::ROBOT,
                    crate::engineering::surfaces::BANDS,
                    false,
                ),
            );
        }
        scene.step(0.001, &super::robot::RobotPhysics::default(), None);
        scene
            .sim
            .narrow_phase
            .contact_pairs()
            .any(|p| p.has_any_active_contact())
    };
    assert!(!contact(0.));
    assert!(contact(1.5));
    assert!(!contact(-1.5));
}

#[test]
fn binding_keeps_material_optics_and_tag_independent() {
    let surface = crate::engineering::surfaces::BANDS;
    let mut collider = robot_collider_material(
        ColliderBuilder::ball(0.01),
        super::world::ROBOT,
        surface,
        true,
        true,
    )
    .build();
    assert_eq!(binding_index(&collider), None);
    bind_index(&mut collider, 65536);
    assert_eq!(binding_index(&collider), Some(65536));
    assert!(is_wheel(&collider) && is_optically_clear(&collider));
    assert_eq!(material(&collider), surface);
    assert_eq!(tag(&collider), super::world::ROBOT);
}
