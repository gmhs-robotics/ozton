//! Secondary orthographic views use Field geometry and the same sampled bodies,
//! game pieces, fixtures and telemetry as the main viewport.
use gpui::{prelude::*, *};

use crate::{
    render3d::{self, Camera3D, Effects, Projection, Scenes, Vec3, Viewport},
    scene,
    theme::{ui_px, Palette},
    workspaces::field::{Data, Tab},
};

#[derive(Default)]
pub(crate) struct FieldPreview {
    pub(crate) viewport: Viewport,
    revision: Option<Revision>,
}

#[derive(PartialEq)]
struct Revision {
    tab: u64,
    time: f64,
    layout: scene::FieldLayout,
    geometry: (String, bool),
    reconstructing: bool,
    background: Rgba,
    camera: glam::Mat4,
}

impl FieldPreview {
    pub(crate) fn clear(&mut self, target: u64, scenes: &Scenes, cx: &mut App) {
        if let Some(image) = self.viewport.image.take() {
            cx.drop_image(image.key, None);
        }
        if self.revision.is_some() {
            scenes.release(target);
        }
        *self = Self::default();
    }

    pub(crate) fn inspector(
        &mut self,
        tab: &Tab,
        p: Palette,
        scenes: &mut Scenes,
        target: u64,
        cx: &mut App,
    ) -> Option<Div> {
        if self.revision.as_ref().is_some_and(|r| r.tab != tab.id) {
            self.clear(target, scenes, cx);
        }
        self.viewport.poll(cx);
        self.update(tab, None, p, scenes, target);
        let image = self.viewport.image.as_ref()?;
        Some(
            div()
                .size(ui_px(148.))
                .flex_none()
                .rounded_md()
                .overflow_hidden()
                .child(image.element()),
        )
    }

    // Live controls always operate on the current field. The Inspector follows
    // the selected replay cursor and includes the registered and truth trails.
    pub(crate) fn update(
        &mut self,
        tab: &Tab,
        live_camera: Option<Camera3D>,
        p: Palette,
        scenes: &mut Scenes,
        target: u64,
    ) {
        if self.viewport.pending() || self.viewport.error.is_some() {
            return;
        }
        let Some(Data::Telemetry(data)) = &tab.data else {
            return;
        };
        let geometry = &tab.geometry;
        let Some(assets) = geometry.assets.as_deref() else {
            return;
        };
        let follow = live_camera.is_some();
        let session = if follow {
            data.scene_session(true)
        } else {
            data.session.as_deref()
        };
        let Some(session) = session else {
            return;
        };
        let time = if follow {
            session.duration
        } else {
            tab.replay.t
        };
        let layout = if follow {
            data.layout.unwrap_or(scene::FieldLayout::Match)
        } else {
            tab.replay.field_layout(data.layout)
        };
        let camera = live_camera.unwrap_or_else(|| {
            let [w, h] = geometry.game.half_extents_m();
            Camera3D {
                position: Vec3::Y * 5.,
                target: Vec3::ZERO,
                up: -Vec3::Z,
                projection: Projection::Orthographics,
                aspect: Some(1.),
                fovy: 2.1 * w.max(h) as f32,
                ..Default::default()
            }
        });
        let (key, ready) = geometry.revision();
        let revision = Revision {
            tab: tab.id,
            time,
            layout,
            geometry: (key.into(), ready),
            reconstructing: geometry
                .robot()
                .is_some_and(|m| m.reconstruction.pending(session, time)),
            background: p.deep,
            camera: render3d::Camera::matrix(&camera),
        };
        if self.revision.as_ref() == Some(&revision) {
            return;
        }
        let frame = ozton_scene::replay::Frame::at(session, time);
        let truth = frame.truth();
        let pieces = if data.layout == Some(layout) {
            frame.pieces()
        } else {
            None
        };
        if follow && (truth.is_none() || pieces.is_none()) {
            return;
        }
        let cfg = &geometry.cfg;
        let robot = geometry.robot();
        let trail = scene::Trail::new(time, true, false);
        let gizmos = scene::Gizmos {
            layers: [!follow, false, false, false, false],
            ..scene::Gizmos::simulation()
        };
        self.viewport.submit(
            scenes,
            target,
            [if follow { 528 } else { 296 }; 2],
            1.,
            p.deep,
            || {
                render3d::set_camera(
                    &camera,
                    Effects {
                        detail: true,
                        ..Default::default()
                    },
                );
                if let Some(truth) = truth {
                    let score = crate::sim_events::sim_score_at(session, time);
                    scene::draw_sim(
                        (!follow).then_some(session),
                        cfg,
                        trail,
                        gizmos,
                        Some(assets),
                        robot,
                        layout,
                        pieces.as_deref(),
                        Some(truth.pose),
                        scene::registered_estimate(session, time),
                        frame.bodies().as_ref(),
                        score.as_ref(),
                        truth.colliding,
                    );
                } else {
                    scene::draw(
                        session,
                        data.session.as_deref(),
                        cfg,
                        trail,
                        gizmos,
                        Some(assets),
                        robot,
                        layout,
                    );
                }
            },
        );
        self.revision = Some(revision);
    }
}
