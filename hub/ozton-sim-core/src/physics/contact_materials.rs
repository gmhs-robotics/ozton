//! Bind surface identities to Rapier colliders and resolve rigid contact friction.

use std::collections::BTreeMap;

use rapier3d_f64::prelude::*;

use crate::materials::{ContactMaterial, DEFAULT_PEAK_SLIP_MPS, friction_between};

// Rapier exposes a single u128 for collider metadata. Keep the field/robot tag in
// the low 64 bits and use the upper bits for the material, wheel-solver, and optical flags.
const MATERIAL_SHIFT: u32 = 64;
const WHEEL_FLAG: u128 = 1 << 72;
const OPTICAL_CLEAR_FLAG: u128 = 1 << 73;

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
        .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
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

pub(super) struct MaterialHooks<'a>(
    pub &'a super::flex::Treads,
    pub &'a BTreeMap<String, crate::components::mechanical::rubber_band::InstalledBand>,
);

impl PhysicsHooks for MaterialHooks<'_> {
    fn filter_contact_pair(&self, context: &PairFilterContext<'_>) -> Option<SolverFlags> {
        for (body, other) in [
            (context.rigid_body1, context.collider2),
            (context.rigid_body2, context.collider1),
        ] {
            if let Some(handle) = body.and_then(|body| context.bodies[body].soft_body())
                && self
                    .1
                    .values()
                    .any(|band| band.handle == handle && band.mount_colliders.contains(&other))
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
        let stroke = self.0.stroke(context.collider1, a, *contacts.normal)
            + self.0.stroke(context.collider2, b, *contacts.normal);
        if stroke > 0. {
            for point in contacts.solver_contacts.iter_mut() {
                point.dist += stroke;
            }
        }
        // One anisotropic wheel uses its own tread/roller solver. Two wheels share
        // a single rigid friction constraint to avoid resolving the same pair twice.
        if is_wheel(a) != is_wheel(b) {
            *contacts.friction = 0.;
            return;
        }

        let body1 = context.rigid_body1.and_then(|h| context.bodies.get(h));
        let body2 = context.rigid_body2.and_then(|h| context.bodies.get(h));
        let normal = *contacts.normal;
        let slip = contacts
            .solver_contacts
            .iter()
            .fold(0.0_f64, |slip, point| {
                let v1 = body1.map_or(Vector::ZERO, |body| body.velocity_at_point(point.anchor1));
                let v2 = body2.map_or(Vector::ZERO, |body| body.velocity_at_point(point.anchor2));
                let relative = v1 - v2;
                slip.max((relative - normal * relative.dot(normal)).length())
            });
        *contacts.friction =
            friction_between(material(a), material(b)).at_slip(slip, DEFAULT_PEAK_SLIP_MPS);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rapier_uses_the_material_pair_for_rigid_sliding() {
        let slide = |floor| {
            let mut world = PhysicsWorld::default();
            world.gravity = -Vector::Z * super::super::world::G;
            world.insert_collider(
                collider_material(
                    ColliderBuilder::cuboid(5., 5., 0.1).translation(Vector::new(0., 0., -0.1)),
                    1,
                    floor,
                    false,
                ),
                None,
            );
            let (handle, _) = world.insert(
                RigidBodyBuilder::dynamic()
                    .translation(Vector::new(0., 0., 0.1))
                    .linvel(Vector::X * 2.)
                    .lock_rotations(),
                collider_material(
                    ColliderBuilder::cuboid(0.1, 0.1, 0.1),
                    2,
                    ContactMaterial::OMNIWHEEL_RUBBER,
                    false,
                ),
            );
            for _ in 0..12 {
                world.step_with_events(
                    &MaterialHooks(&Default::default(), &Default::default()),
                    &(),
                );
            }
            world.bodies[handle].linvel().x
        };

        let foam = slide(ContactMaterial::EVA_FOAM);
        let acetal = slide(ContactMaterial::ACETAL);
        assert!((0.7..0.9).contains(&foam), "foam sliding speed {foam}");
        assert!(acetal > foam + 0.3, "acetal sliding speed {acetal}");
    }
}
