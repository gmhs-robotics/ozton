use std::collections::HashMap;

use rapier3d_f64::prelude::{PhysicsWorld as Scene, *};

pub(super) type Velocity = [[f32; 4]; 3];
type Row = [[f32; 4]; 5];

fn packed(v: Vector, w: f64) -> [f32; 4] {
    [v.x as f32, v.y as f32, v.z as f32, w as f32]
}

fn unpack(v: [f32; 4]) -> Vector {
    Vector::new(v[0] as f64, v[1] as f64, v[2] as f64)
}

#[derive(Default)]
pub(super) struct System {
    // Index zero represents all fixed surfaces. No shader invocation writes it.
    pub velocities: Vec<Velocity>,
    pub rows: Vec<Row>,
    pub blocks: Vec<[u32; 4]>,
    pub ranges: Vec<[u32; 2]>,
    pub impulses: Vec<f32>,
    indices: HashMap<RigidBodyHandle, usize>,
    colors: Vec<Vec<[u32; 4]>>,
    used: Vec<Vec<bool>>,
}

impl System {
    pub fn begin(&mut self, sim: &Scene) -> Result<(), String> {
        let dt = sim.integration_parameters.dt;
        self.indices.clear();
        self.rows.clear();
        self.velocities.clear();
        self.velocities.push(Default::default());
        for (handle, body) in sim.bodies.iter() {
            if body.is_kinematic() && body.is_enabled() {
                return Err("GPU physics does not support kinematic bodies".into());
            }
            if body.is_dynamic() && body.is_enabled() {
                let mass = body.mass_properties();
                let angular = if body.gyroscopic_forces_enabled() {
                    body.angvel_with_gyroscopic_forces(dt)
                } else {
                    body.angvel()
                };
                let acceleration = sim.gravity * body.gravity_scale()
                    + mass.effective_inv_mass * body.user_force();
                self.indices.insert(handle, self.velocities.len());
                self.velocities.push([
                    packed(body.linvel() + acceleration * dt, 0.),
                    packed(
                        angular + mass.effective_world_inv_inertia * body.user_torque() * dt,
                        0.,
                    ),
                    packed(mass.effective_inv_mass, 0.),
                ]);
            }
        }
        for color in &mut self.colors {
            color.clear();
        }
        for used in &mut self.used {
            used.resize(self.velocities.len(), false);
            used.fill(false);
        }
        Ok(())
    }

    // Each block owns a joint or contact manifold. Greedy edge coloring
    // lets blocks of one color update velocities concurrently without atomics.
    pub fn block(&mut self, handles: [Option<RigidBodyHandle>; 2], first: usize) {
        if first == self.rows.len() {
            return;
        }
        let [a, b] = handles.map(|h| h.and_then(|h| self.indices.get(&h).copied()).unwrap_or(0));
        let color = self
            .used
            .iter()
            .position(|used| !used[a] && !used[b])
            .unwrap_or_else(|| {
                self.used.push(vec![false; self.velocities.len()]);
                self.colors.push(Vec::new());
                self.colors.len() - 1
            });
        self.used[color][a] = a != 0;
        self.used[color][b] = b != 0;
        self.colors[color].push([a as u32, b as u32, first as u32, self.rows.len() as u32]);
    }

    pub fn schedule(&mut self) {
        self.blocks.clear();
        self.ranges.clear();
        for color in self.colors.iter().filter(|c| !c.is_empty()) {
            let start = self.blocks.len() as u32;
            self.blocks.extend_from_slice(color);
            self.ranges.push([start, self.blocks.len() as u32]);
        }
        self.impulses.resize(self.rows.len(), 0.);
    }

    // J = [-axis, -angular_a, axis, angular_b]. Store M^-1 J^T and
    // the effective mass once for all projected Gauss-Seidel iterations.
    pub fn row(
        &mut self,
        bodies: [Option<&RigidBody>; 2],
        axis: Vector,
        angular: [Vector; 2],
        target: f64,
        bounds: [f64; 2],
        friction: f64,
    ) {
        let mut inverse_mass = 0.;
        let mut response = [Vector::ZERO; 2];
        for i in 0..2 {
            if let Some(body) = bodies[i].filter(|b| b.is_dynamic()) {
                let mass = body.mass_properties();
                response[i] = mass.effective_world_inv_inertia * angular[i];
                inverse_mass +=
                    axis.dot(mass.effective_inv_mass * axis) + angular[i].dot(response[i]);
            }
        }
        let effective = if inverse_mass > 0. {
            inverse_mass.recip()
        } else {
            0.
        };
        self.rows.push([
            packed(axis, target),
            packed(angular[0], bounds[0]),
            packed(angular[1], bounds[1]),
            packed(response[0], effective),
            packed(response[1], friction),
        ]);
    }

    pub fn integrate(&self, sim: &mut Scene) -> Result<(), String> {
        if !self
            .velocities
            .iter()
            .flatten()
            .flatten()
            .chain(&self.impulses)
            .all(|v| v.is_finite())
        {
            return Err("GPU solver returned non-finite velocities or impulses".into());
        }
        let dt = sim.integration_parameters.dt;
        for (handle, body) in sim.bodies.iter_mut() {
            let Some(&index) = self.indices.get(&handle) else {
                continue;
            };
            let [linear, angular, _] = self.velocities[index];
            body.set_linvel(unpack(linear) / (1. + dt * body.linear_damping()), true);
            body.set_angvel(unpack(angular) / (1. + dt * body.angular_damping()), true);
            body.set_position(body.predict_position_using_velocity(dt), true);
        }
        sim.bodies
            .propagate_modified_body_positions_to_colliders(&mut sim.colliders);
        Ok(())
    }
}
