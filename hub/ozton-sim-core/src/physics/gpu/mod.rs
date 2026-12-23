//! Rapier supplies the collision manifold and rigid-body state. A projected
//! Gauss-Seidel compute pass solves all joint and contact impulses together.
mod constraints;
mod contacts;
mod device;
mod joints;
#[cfg(test)]
mod tests;

use std::collections::HashMap;

use constraints::System;
use rapier3d_f64::prelude::{PhysicsWorld as Scene, *};

use super::{contact_materials::MaterialHooks, flex::Treads};

type PointKey = (ColliderHandle, ColliderHandle, usize, usize);

pub(super) struct GpuSolver {
    device: device::Compute,
    collisions: CollisionPipeline,
    system: System,
    contacts: HashMap<PointKey, usize>,
}

// CollisionPipeline has no joint input, so apply the same connected-body
// exclusion as PhysicsPipeline before generating any contact manifolds.
struct Hooks<'a> {
    joints: &'a ImpulseJointSet,
    materials: MaterialHooks<'a>,
}

impl PhysicsHooks for Hooks<'_> {
    fn filter_contact_pair(&self, ctx: &PairFilterContext<'_>) -> Option<SolverFlags> {
        if let (Some(a), Some(b)) = (ctx.rigid_body1, ctx.rigid_body2)
            && self
                .joints
                .joints_between(a, b)
                .any(|(_, j)| j.data.is_enabled() && !j.data.contacts_enabled())
        {
            return None;
        }
        Some(SolverFlags::COMPUTE_RIGID_IMPULSES)
    }

    fn modify_solver_contacts(&self, ctx: &mut ContactModificationContext<'_>) {
        self.materials.modify_solver_contacts(ctx);
    }
}

impl GpuSolver {
    pub(super) fn new() -> Result<Self, String> {
        Ok(Self {
            device: pollster::block_on(device::Compute::open())?,
            collisions: CollisionPipeline::new(),
            system: System::default(),
            contacts: HashMap::new(),
        })
    }

    pub(super) fn normal_impulse(&self, pair: &ContactPair, m: usize, p: usize) -> f64 {
        self.contacts
            .get(&(pair.collider1, pair.collider2, m, p))
            .map_or(0., |&row| self.system.impulses[row] as f64)
    }

    pub(super) fn step(&mut self, sim: &mut Scene, flex: &Treads) -> Result<(), String> {
        let params = &sim.integration_parameters;
        self.collisions.step(
            params.prediction_distance(),
            &mut sim.islands,
            &mut sim.broad_phase,
            &mut sim.narrow_phase,
            &mut sim.bodies,
            &mut sim.colliders,
            &Hooks {
                joints: &sim.impulse_joints,
                materials: MaterialHooks(flex),
            },
            &(),
        );

        self.system.begin(sim)?;
        self.system.joints(sim)?;
        self.contacts.clear();
        self.system.contacts(sim, &mut self.contacts);
        self.system.schedule();
        self.device
            .solve(&mut self.system, params.num_solver_iterations as u32)?;
        self.system.integrate(sim)?;
        Ok(())
    }
}
