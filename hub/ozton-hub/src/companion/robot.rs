//! Companion view requests carry camera controls only. All CAD, picking and materials stay in Hub.
use std::sync::{
    atomic::{AtomicU64, Ordering},
    Arc,
};

use axum::http::StatusCode;
use serde::Deserialize;

mod display;
mod inspection {
    use axum::{
        extract::{Path, State},
        http::{header, StatusCode},
        response::{IntoResponse, Response},
        Json,
    };

    use super::{Rendered, ViewRequest, SIZE};
    use crate::companion::http::Connection;

    pub(in crate::companion) async fn render(
        State(state): State<Connection>,
        Path(revision): Path<u64>,
        Json(request): Json<ViewRequest>,
    ) -> Result<Response, StatusCode> {
        if request.session.is_some() || !request.valid() {
            return Err(StatusCode::BAD_REQUEST);
        }
        let permit = tokio::time::timeout(
            std::time::Duration::from_millis(500),
            state.renders.acquire_owned(),
        )
        .await
        .map_err(|_| StatusCode::TOO_MANY_REQUESTS)?
        .map_err(|_| StatusCode::SERVICE_UNAVAILABLE)?;
        let (view, dir) = {
            let data = state.data.lock().unwrap();
            (
                data.robot
                    .clone()
                    .filter(|v| v.revision == revision)
                    .ok_or(StatusCode::NOT_FOUND)?,
                data.project_root.clone(),
            )
        };
        let live = if let (Some(id), Some(index)) = (&request.job, request.worker) {
            let root = dir.as_deref().ok_or(StatusCode::NOT_FOUND)?;
            Some(
                ozton_simulation_runner::batch::jobs::watch(root, id, index)
                    .ok_or(StatusCode::NOT_FOUND)?,
            )
        } else {
            None
        };
        tokio::task::spawn_blocking(move || {
            let _permit = permit;
            match request.render(view, live, None, SIZE)? {
                Rendered::Hit(hit) => Ok(Json(hit).into_response()),
                Rendered::Frame { projection, jpeg } => {
                    let matrix = serde_json::to_string(&projection)
                        .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
                    Ok((
                        [
                            (header::CONTENT_TYPE, "image/jpeg"),
                            (header::CACHE_CONTROL, "no-store"),
                            (
                                axum::http::HeaderName::from_static("x-ozton-projection"),
                                matrix.as_str(),
                            ),
                        ],
                        jpeg,
                    )
                        .into_response())
                }
            }
        })
        .await
        .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
    }
}
pub(super) use inspection::render;

use crate::{
    geometry::Geometry,
    models,
    render3d::{self, Camera, Camera3D, Effects, Remote},
    scene,
};

pub(crate) const SIZE: u32 = 768;
static NEXT_REVISION: AtomicU64 = AtomicU64::new(1);

#[derive(Clone)]
pub(crate) struct RobotView {
    pub revision: u64,
    pub model: Arc<models::RobotModel>,
    pub field: Option<Arc<models::Assets>>,
    pub effects: Effects,
    pub renderer: Remote,
}

impl RobotView {
    pub fn new(
        geometry: &Geometry,
        effects: Effects,
        scenes: &mut render3d::Scenes,
    ) -> Option<Self> {
        Some(Self {
            revision: 0,
            model: geometry.shared_robot()?,
            field: geometry.assets.clone(),
            effects,
            renderer: scenes.remote()?,
        })
    }

    pub(super) fn publish(&mut self, prior: Option<&Self>) {
        self.revision = prior
            .filter(|old| {
                Arc::ptr_eq(&self.model, &old.model)
                    && self.effects == old.effects
                    && match (&self.field, &old.field) {
                        (Some(a), Some(b)) => Arc::ptr_eq(a, b),
                        (None, None) => true,
                        _ => false,
                    }
            })
            .map_or_else(
                || NEXT_REVISION.fetch_add(1, Ordering::Relaxed),
                |view| view.revision,
            );
    }
}

#[derive(Clone, Deserialize, PartialEq)]
pub(super) struct ViewRequest {
    #[serde(default)]
    pub(super) motion: bool,
    #[serde(default)]
    pub(super) compact: bool,
    pub(super) reuse: Option<String>,
    yaw: f32,
    pitch: f32,
    zoom: f32,
    pub(super) pose: Option<[f32; 3]>,
    #[serde(default)]
    follow: bool,
    pub(super) pick: Option<[f32; 2]>,
    pub(super) session: Option<u64>,
    pub(super) job: Option<String>,
    pub(super) worker: Option<usize>,
}

impl ViewRequest {
    pub(super) fn valid(&self) -> bool {
        self.job.is_some() == self.worker.is_some()
            && (self.job.is_none() || self.pick.is_none())
            && self.yaw.is_finite()
            && (-1.57..=1.57).contains(&self.pitch)
            && (0.5..=5.).contains(&self.zoom)
            && self
                .pose
                .is_none_or(|pose| pose.iter().all(|x| x.abs() < 1e6))
            && self
                .pick
                .is_none_or(|point| self.pose.is_none() && point.iter().all(|x| x.abs() <= 1.))
    }

    pub(super) fn render(
        self,
        view: RobotView,
        live: Option<Arc<ozton_simulator::protocol::LiveScene>>,
        recording: Option<(&crate::log::Session, f64)>,
        size: u32,
    ) -> Result<Rendered, StatusCode> {
        let input = recording.map(|(s, seconds)| {
            (
                Some(s),
                super::FieldSnapshot {
                    entity: self.session.unwrap_or_default(),
                    seconds,
                    duration: s.duration,
                    pose: self.pose,
                    source: None,
                    policy: Default::default(),
                    clockwise: false,
                    layout: scene::FieldLayout::Empty,
                },
            )
        });
        self.render_frame(view, live, input, size)
    }

    pub(super) fn render_frame(
        mut self,
        view: RobotView,
        live: Option<Arc<ozton_simulator::protocol::LiveScene>>,
        recording: Option<(Option<&crate::log::Session>, super::FieldSnapshot)>,
        size: u32,
    ) -> Result<Rendered, StatusCode> {
        let display = view.resolve(
            live.as_deref(),
            recording.and_then(|r| r.0),
            recording.map(|r| r.1),
            self.pose,
        );
        if let Ok(primary) = &display.scene.primary {
            let p = primary.value;
            self.pose = Some([p.x, p.y, p.h]);
        }
        let (min, max) = view.model.bounds();
        let transform = display.world.unwrap_or(glam::Mat4::IDENTITY);
        let field_view = self.session.is_some() || self.pose.is_some();
        let (target, radius) = if field_view && (!self.follow || self.pose.is_none()) {
            (
                glam::Vec3::ZERO,
                crate::field_map::field_map().gps.inner_wall_m as f32 * std::f32::consts::SQRT_2,
            )
        } else {
            (
                transform.transform_point3((min + max) * 0.5),
                (min.distance(max) * 0.5).max(0.05),
            )
        };
        let (s, c) = self.yaw.sin_cos();
        let (up, flat) = self.pitch.sin_cos();
        let distance = radius / (Camera3D::default().fovy * 0.5).sin() / self.zoom;
        let camera = Camera3D {
            position: target + glam::vec3(s * flat, up, c * flat) * distance,
            target,
            aspect: Some(1.),
            z_near: (distance * 0.01).min(0.08),
            ..Default::default()
        };
        render3d::set_camera(&camera, view.effects);
        if self.session.is_none() || display.world.is_some() {
            view.model.draw_resolved(transform, &display.scene);
        }
        if let Some(point) = self.pick {
            let hit = Remote::pick(SIZE, point.into()).map(|v| [v.x, -v.z, v.y]);
            return Ok(Rendered::Hit(hit));
        }
        if let Some(field) = view.field.as_ref().filter(|_| field_view) {
            scene::FieldState::new(&display.scene, display.layout).draw(field);
        } else {
            render3d::draw_robot_grid();
        }
        let projection = (camera.matrix() * transform).to_cols_array();
        let jpeg = view.renderer.jpeg(size).map_err(|error| {
            crate::app::journal::event(
                "WARN",
                "companion",
                format!("Robot render failed: {error}"),
            );
            StatusCode::SERVICE_UNAVAILABLE
        })?;
        Ok(Rendered::Frame { projection, jpeg })
    }
}

pub(super) enum Rendered {
    Frame {
        projection: [f32; 16],
        jpeg: Vec<u8>,
    },
    Hit(Option<[f32; 3]>),
}
