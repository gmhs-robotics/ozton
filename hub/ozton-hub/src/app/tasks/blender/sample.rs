//! Sample the same recording streams and CAD bindings used by replay.
//! Keep their timestamps independent of the requested delivery frame rate.
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
    sync::Arc,
};

use glam::Mat4;
use ozton_scene::replay::Frame;

use super::{
    mesh::Geometry,
    tracks::{Snapshot, Tracks},
    Export,
};
use crate::{
    models::robot::RigidGroup,
    render3d::{self, capture_geometry, MeshDraw},
    scene, sim_events as events, HubError,
};

impl Export {
    pub(super) fn sample(
        &self,
        [start, end]: [f64; 2],
        geometry: &mut Geometry,
        out: &mut impl Write,
        folder: &Path,
    ) -> Result<Tracks, HubError> {
        let mut tracks = Tracks::default();
        if self.robot.is_none() {
            let cfg = &self.cfg;
            let bounds = capture_geometry(|| {
                render3d::draw_cube(
                    scene::ground(
                        cfg.robot_center_right_m,
                        cfg.robot_center_forward_m,
                        cfg.robot_height_m / 2.,
                    ),
                    glam::vec3(cfg.robot_width_m, cfg.robot_height_m, cfg.robot_length_m),
                    None,
                    render3d::Color::new(0.84, 0.68, 0.16, 1.),
                )
            });
            let mut snapshot = tracks.frame(geometry, out, 0., true);
            snapshot.add("Footprint".into(), Mat4::IDENTITY, &bounds)?;
            snapshot.finish(false);
        }
        let mut offset = 0.;
        for session in &self.sessions {
            let from = (start - offset).max(0.);
            let to = (end - offset).min(session.duration);
            if from < to {
                let boundary = offset + session.duration < end;
                let mut totals = None;
                for tick in super::timeline::ticks(session, from, to) {
                    let t = tick.time;
                    let seconds = offset + t - start;
                    let cut = t == to && boundary;
                    let frame = Frame::at(session, t);
                    if let Some(robot) = self.robot.as_ref().filter(|_| tick.robot) {
                        let mut snapshot = tracks.frame(geometry, out, seconds, true);
                        Self::robot_frame(robot, frame, &mut snapshot)?;
                        snapshot.finish(cut);
                    }
                    if self.layout != scene::FieldLayout::Empty && tick.field {
                        let score = events::sim_score_at(session, t);
                        if let Some(s) = &score {
                            let next = [s.red_score, s.blue_score, s.skills_score];
                            if totals
                                .replace(next)
                                .is_some_and(|old| old.into_iter().zip(next).any(|(a, b)| b > a))
                            {
                                tracks.scores.push(seconds);
                            }
                        }
                        let mut snapshot = tracks.frame(geometry, out, seconds, false);
                        let pieces = frame.pieces();
                        for piece in pieces
                            .as_deref()
                            .unwrap_or_else(|| self.assets.initial_pieces(self.layout))
                        {
                            let draws: Vec<_> = self
                                .assets
                                .piece_meshes(piece)
                                .iter()
                                .map(|mesh| (Arc::clone(mesh.data()), Mat4::IDENTITY, None))
                                .collect();
                            snapshot.add(
                                format!(
                                    "Piece {:03} · {}.{}",
                                    piece.index, piece.kind_code, piece.variant
                                ),
                                piece.transform(),
                                &draws,
                            )?;
                        }
                        let moving = capture_geometry(|| self.assets.draw_moving(score.as_ref()));
                        for (i, mut draw) in moving.into_iter().enumerate() {
                            let pose = std::mem::replace(&mut draw.1, Mat4::IDENTITY);
                            snapshot.add(format!("Fixture {i:03}"), pose, &[draw])?;
                        }
                        snapshot.finish(cut);
                    }
                    if tick.robot || tick.display {
                        tracks
                            .display
                            .sample(session, t, seconds, folder, tick.display)?;
                    }
                }
                if boundary {
                    tracks.display.close_session(folder, offset + to - start)?;
                }
            }
            offset += session.duration;
        }
        tracks.display.flush(folder)?;
        tracks.finish(BufWriter::new(File::create(folder.join("poses.bin"))?))?;
        Ok(tracks)
    }

    fn robot_frame(
        robot: &crate::models::RobotModel,
        frame: Frame<'_>,
        snapshot: &mut Snapshot<'_>,
    ) -> Result<(), HubError> {
        let mut groups = std::collections::BTreeMap::<_, (Mat4, Vec<MeshDraw>)>::new();
        let flexible = capture_geometry(|| {
            let collect = |key, mesh: &crate::models::gpu::GpuMesh, transform, local| {
                groups
                    .entry(key)
                    .or_insert_with(|| (transform, vec![]))
                    .1
                    .push((Arc::clone(mesh.data()), local, None));
            };
            if let Some((pose, bodies)) = frame.robot_relative() {
                robot.visit_sim(
                    Mat4::IDENTITY,
                    Some(&bodies),
                    pose.world_transform().inverse(),
                    None,
                    collect,
                );
            } else {
                robot.visit_recorded(Mat4::IDENTITY, frame.joints(), collect);
            }
        });
        for (key, (pose, parts)) in groups {
            let name = match key {
                RigidGroup::Body(id) => format!("Body {id}"),
                RigidGroup::Link(i, j) => format!("Chain {i} · link {j:03}"),
                RigidGroup::Occurrence(i) => format!("CAD part {i:03}"),
                RigidGroup::Rest => "Chassis".into(),
            };
            snapshot.add(name, pose, &parts)?;
        }
        for draw in flexible {
            snapshot.flexible(&draw)?;
        }
        Ok(())
    }
}
