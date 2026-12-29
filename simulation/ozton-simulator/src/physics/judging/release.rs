use super::*;

impl PhysicsWorld {
    pub fn game_action(&mut self, id: &str) -> Result<(), crate::SimulationError> {
        let mut judge = self
            .judging
            .referee
            .take()
            .ok_or("No referee for this field")?;
        let result = judge
            .action(id, &self.frame())
            .map_err(crate::SimulationError::from)
            .and_then(|request| match request {
                Some(release) => self.release(judge.as_mut(), release),
                None => Ok(()),
            });
        self.judging.referee = Some(judge);
        result
    }

    pub(super) fn release(
        &mut self,
        judge: &mut dyn Referee,
        release: Release,
    ) -> Result<(), crate::SimulationError> {
        let result = self.insert_release(&release);
        judge.released(
            &release,
            self.sim_time_s,
            result
                .as_ref()
                .map(|_| ())
                .map_err(|e| e as &dyn std::error::Error),
        );
        result
    }

    fn insert_release(&mut self, release: &Release) -> Result<(), crate::SimulationError> {
        let default = Default::default();
        let material = self
            .field_impl
            .components()
            .map(|c| &c.pieces)
            .unwrap_or(&default);
        // Preflight every object before committing any part of the group.
        for piece in &release.pieces {
            let shape = piece.collider(material).build();
            let at = world::pose(piece.pos_m, piece.quat_xyzw) * *shape.position();
            let bounds = shape.shape().compute_aabb(&at);
            for (_, c) in self
                .engine
                .sim
                .colliders
                .iter()
                .filter(|(_, c)| c.is_enabled() && !c.is_sensor())
            {
                if bounds.intersects(&c.compute_aabb())
                    && !query::intersection_test(&at, shape.shape(), c.position(), c.shape())
                        .is_ok_and(|hit| !hit.intersecting)
                {
                    return Err("Release obstructed".into());
                }
            }
        }
        for piece in &release.pieces {
            let i = self.pieces.len();
            self.engine.insert_piece(piece, material);
            self.engine.sim.bodies[self.engine.pieces[i]]
                .set_linvel(release.velocity_mps.into(), true);
            let mut state = piece.state(i);
            state.vel_mps = release.velocity_mps;
            self.pieces.push(state);
        }
        Ok(())
    }
}
