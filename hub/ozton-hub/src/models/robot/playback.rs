//! A single chassis-relative render path for the viewport and offline export.
use ozton_scene::{
    reconstruction,
    replay::Frame,
    resolution::{Motion, Policy, Query, Scene},
};

use super::*;

pub(crate) type Recorded = Motion<'static>;

impl RobotModel {
    pub(crate) fn report_motion_error(&self, error: &str) {
        self.motion_error
            .get_or_init(|| crate::app::journal::event("ERROR", "reconstruction", error));
    }

    pub(crate) fn sample_recording(
        &self,
        frame: Frame<'_>,
        clockwise: bool,
        _wait: bool,
    ) -> Result<Option<Recorded>, String> {
        let query = Query {
            model: Some(&self.reconstruction),
            clockwise,
            ..frame.query()
        };
        match query.motion() {
            Ok(sample) => Ok(Some(Motion {
                to_chassis: sample.value.to_chassis,
                bodies: std::borrow::Cow::Owned(sample.value.bodies.into_owned()),
                axes: sample.value.axes,
            })),
            Err(ozton_scene::resolution::Missing::Invalid) => Err("Invalid recorded motion".into()),
            Err(_) => Ok(None),
        }
    }

    pub(crate) fn visit_recorded<'a>(
        &'a self,
        world: Mat4,
        frame: Frame<'_>,
        sample: &Option<Recorded>,
        flexible: bool,
        rigid: impl FnMut(RigidGroup<'a>, &GpuMesh, Mat4, Mat4),
    ) {
        self.visit_motion(world, Some(frame), sample.as_ref(), flexible, rigid);
    }

    fn visit_motion<'a>(
        &'a self,
        world: Mat4,
        frame: Option<Frame<'_>>,
        sample: Option<&Motion<'_>>,
        flexible: bool,
        rigid: impl FnMut(RigidGroup<'a>, &GpuMesh, Mat4, Mat4),
    ) {
        if let Some(sample) = sample {
            self.visit_sim(
                world,
                Some(&sample.bodies),
                world * sample.to_chassis,
                None,
                flexible,
                rigid,
            );
        } else if let Some(frame) = frame.filter(|f| {
            f.policy != Policy::Observed && f.joints().any(|j| self.articulation.matches(&j))
        }) {
            // Legacy hand-authored coordinates may have no physical CAD axis.
            self.visit_legacy(world, frame.joints(), flexible, rigid);
        } else {
            self.visit_sim(world, None, Mat4::IDENTITY, None, flexible, rigid);
        }
    }

    pub(crate) fn visit_resolved<'a>(
        &'a self,
        world: Mat4,
        scene: &Scene<'_>,
        flexible: bool,
        rigid: impl FnMut(RigidGroup<'a>, &GpuMesh, Mat4, Mat4),
    ) {
        if matches!(scene.motion, Err(ozton_scene::resolution::Missing::Invalid)) {
            self.report_motion_error("Invalid recorded motion");
        }
        self.visit_motion(
            world,
            scene.recording,
            scene.motion.as_ref().ok().map(|m| &m.value),
            flexible,
            rigid,
        );
    }

    pub(crate) fn draw_resolved(&self, world: Mat4, scene: &Scene<'_>) {
        self.visit_resolved(world, scene, true, |_, mesh, pose, local| {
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
            .kinematics(frame.session(), frame.seconds, clockwise)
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
