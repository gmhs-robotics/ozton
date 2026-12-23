//! One solver per world. The scene owns the bodies, geometry and material policy.
use rapier3d_f64::prelude::{ContactPair, PhysicsWorld as Scene};

use super::{contact_materials::MaterialHooks, flex::Treads};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PhysicsBackend {
    #[default]
    Cpu,
    Gpu,
}

impl PhysicsBackend {
    pub const ENV: &str = "OZTON_SIM_PHYSICS";

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Cpu => "cpu",
            Self::Gpu => "gpu",
        }
    }

    pub fn from_env() -> Result<Self, String> {
        match std::env::var(Self::ENV) {
            Err(std::env::VarError::NotPresent) => Ok(Self::Cpu),
            Ok(s) if s.eq_ignore_ascii_case("cpu") => Ok(Self::Cpu),
            Ok(s) if s.eq_ignore_ascii_case("gpu") => Ok(Self::Gpu),
            _ => Err(format!("{} must be cpu or gpu", Self::ENV)),
        }
    }
}

#[derive(Default)]
pub(super) enum Solver {
    #[default]
    Cpu,
    #[cfg(feature = "gpu")]
    Gpu(Box<super::gpu::GpuSolver>),
}

impl Solver {
    pub fn new(choice: PhysicsBackend) -> Result<Self, String> {
        match choice {
            PhysicsBackend::Cpu => Ok(Self::Cpu),
            #[cfg(feature = "gpu")]
            PhysicsBackend::Gpu => super::gpu::GpuSolver::new().map(Box::new).map(Self::Gpu),
            #[cfg(not(feature = "gpu"))]
            PhysicsBackend::Gpu => Err("GPU physics requires the gpu feature".into()),
        }
    }

    pub fn step(&mut self, sim: &mut Scene, dt: f64, flex: &Treads) -> Result<(), String> {
        sim.integration_parameters.dt = dt;
        match self {
            Self::Cpu => {
                sim.step_with_events(&MaterialHooks(flex), &());
                Ok(())
            }
            #[cfg(feature = "gpu")]
            Self::Gpu(gpu) => gpu.step(sim, flex),
        }
    }

    // Rapier exposes its manifold cache read-only. Other solvers keep their own impulses.
    pub fn normal_impulse(&self, pair: &ContactPair, manifold: usize, point: usize) -> f64 {
        match self {
            Self::Cpu => pair.manifolds()[manifold].points[point].data.impulse,
            #[cfg(feature = "gpu")]
            Self::Gpu(gpu) => gpu.normal_impulse(pair, manifold, point),
        }
    }

    pub fn touching(&self, pair: &ContactPair) -> bool {
        pair.has_any_active_contact()
            && pair.manifolds().iter().enumerate().any(|(m, manifold)| {
                manifold
                    .points
                    .iter()
                    .enumerate()
                    .any(|(p, point)| point.dist <= 0. || self.normal_impulse(pair, m, p) > 0.)
            })
    }
}
