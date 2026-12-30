//! A single chassis-relative render path for the viewport and offline export.
use ozton_scene::{reconstruction, replay::Frame};

use super::*;

pub(crate) struct Recorded {
    local: Mat4,
    bodies: BTreeMap<String, BodyPose>,
}

impl RobotModel {
    pub(crate) fn report_motion_error(&self, error: &str) {
        self.motion_error
            .get_or_init(|| crate::app::journal::event("ERROR", "reconstruction", error));
    }

    pub(crate) fn sample_recording(
        &self,
        frame: Frame<'_>,
        clockwise: bool,
        wait: bool,
    ) -> Result<Option<Recorded>, String> {
        if let Some((pose, bodies)) = frame.robot_relative() {
            return Ok(Some(Recorded {
                local: pose.world_transform().inverse(),
                bodies,
            }));
        }
        // Keep old hand-authored projects readable when the log only has
        // application-specific coordinates with no corresponding physical axis.
        let session = frame.session();
        if frame.joints().any(|j| self.articulation.matches(&j))
            && !session
                .streams
                .keys()
                .any(|k| k == "SHAFTS" || k.starts_with("MOTOR [") || k.starts_with("ROTATION ["))
        {
            return Ok(None);
        }
        Ok(self
            .reconstruction
            .sample(session, frame.seconds, clockwise, wait)?
            .map(|state| Recorded {
                local: Mat4::IDENTITY,
                bodies: state.bodies,
            }))
    }

    pub(crate) fn visit_recorded<'a>(
        &'a self,
        world: Mat4,
        frame: Frame<'_>,
        sample: &Option<Recorded>,
        flexible: bool,
        rigid: impl FnMut(RigidGroup<'a>, &GpuMesh, Mat4, Mat4),
    ) {
        if let Some(sample) = sample {
            self.visit_sim(
                world,
                Some(&sample.bodies),
                world * sample.local,
                None,
                flexible,
                rigid,
            );
        } else {
            self.visit_legacy(world, frame.joints(), flexible, rigid);
        }
    }

    pub(crate) fn draw_recorded(&self, world: Mat4, frame: Frame<'_>, clockwise: bool) {
        let sample = self
            .sample_recording(frame, clockwise, false)
            .inspect_err(|err| self.report_motion_error(err))
            .unwrap_or_default();
        self.visit_recorded(world, frame, &sample, true, |_, mesh, pose, local| {
            mesh.draw(pose * local)
        });
    }

    pub(crate) fn motion_inspector(&self, ui: &mut crate::Form, frame: Frame<'_>, clockwise: bool) {
        if frame
            .session()
            .streams
            .contains_key(ozton_scene::simulation::BODY_POSES)
        {
            return;
        }
        match self
            .reconstruction
            .sample(frame.session(), frame.seconds, clockwise, false)
        {
            Err(e) => ui.colored_label(ui.p.yellow, e),
            Ok(Some(state)) => {
                if let Some(e) = state.issue {
                    ui.colored_label(ui.p.yellow, e);
                } else if self.reconstruction.pending(frame.session(), frame.seconds) {
                    ui.weak("Reconstructing motion…");
                }
                ui.collapsing("Reconstructed motion", |ui| {
                    let streams = &frame.session().streams;
                    if !streams.contains_key(ozton_log::shaft::KIND)
                        && streams
                            .keys()
                            .any(|k| k.starts_with("MOTOR [") || k.starts_with("ROTATION ["))
                    {
                        ui.weak(
                            "Legacy feedback uses the configured shaft directions and starting \
                             positions. Encoder resets can shift the result.",
                        );
                    }
                    self.motion_groups(ui, state.sources);
                });
            }
            Ok(None) => {}
        }
    }
    fn motion_groups(
        &self,
        ui: &mut crate::Form,
        sources: BTreeMap<String, reconstruction::Origin>,
    ) {
        use reconstruction::Origin;

        use crate::workspaces::robot::sim_config::compact_cad_label;

        for (source, title) in [
            (Origin::Measured, "Measured"),
            (Origin::Derived, "Derived"),
            (Origin::Predicted, "Predicted"),
            (Origin::Unknown, "Unknown"),
        ] {
            let mut labels: Vec<_> = sources
                .iter()
                .filter(|(_, s)| **s == source)
                .map(|(id, _)| compact_cad_label(self.reconstruction.label(id)))
                .collect();
            if labels.is_empty() {
                continue;
            }
            labels.sort();
            ui.scope(title, |ui| {
                ui.collapsing(format!("{title} · {}", labels.len()), |ui| {
                    for label in labels {
                        ui.label(label);
                    }
                });
            });
        }
    }
}
