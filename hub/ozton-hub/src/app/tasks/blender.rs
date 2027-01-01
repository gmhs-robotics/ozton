//! Assemble a native Blender scene in a background recording job.
mod cli;
mod display {
    //! Tile the recorded LCD frames into packable images. A Blender image
    //! sequence would leave external files behind when staging is removed.
    use std::path::Path;

    use glam::Mat4;
    use image::RgbaImage;
    use serde::Serialize;

    use crate::{log::Session, scene, sim_events as events, HubError};

    const SIDE: u32 = 8;

    #[derive(Default, Serialize)]
    pub(super) struct Display {
        ends: Vec<(u32, f64)>,
        transforms: Vec<(f64, [[f32; 4]; 4])>,
        images: Vec<(f64, u32, u32)>,
        #[serde(skip)]
        atlas: Option<RgbaImage>,
        #[serde(skip)]
        index: u32,
        #[serde(skip)]
        slot: u32,
    }

    impl Display {
        pub fn sample(
            &mut self,
            session: &Session,
            t: f64,
            seconds: f64,
            folder: &Path,
            changed: bool,
        ) -> Result<(), HubError> {
            let Some(plane) = events::screen_plane_at(session, t) else {
                return Ok(());
            };
            let Some(truth) = events::sim_truth_at(session, t) else {
                return Ok(());
            };
            let point = |[x, y, z]: [f32; 3]| scene::ground(x, y, z);
            let right = point(plane.right);
            let up = -point(plane.down);
            let basis = Mat4::from_cols(
                right.extend(0.),
                up.extend(0.),
                right.cross(up).normalize().extend(0.),
                point(plane.center).extend(1.),
            );
            let local = truth.pose.world_transform().inverse() * basis;
            self.transforms.push((seconds, local.to_cols_array_2d()));
            if !changed {
                return Ok(());
            }
            let Some((w, h, rgba)) =
                events::display_chunks_at(session, t).and_then(events::decode_display_chunks)
            else {
                return Ok(());
            };
            use ozton_simulator::protocol::{DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH};
            if w != DISPLAY_WIDTH || h != DISPLAY_LCD_HEIGHT {
                return Err("Unsupported LCD dimensions".into());
            }
            let (w, h) = (u32::from(w), u32::from(h));
            if self.slot == SIDE * SIDE
                || self
                    .atlas
                    .as_ref()
                    .is_some_and(|a| a.dimensions() != (SIDE * w, SIDE * h))
            {
                self.flush(folder)?;
            }
            let atlas = self
                .atlas
                .get_or_insert_with(|| RgbaImage::new(SIDE * w, SIDE * h));
            let frame = RgbaImage::from_raw(w, h, rgba).ok_or("Invalid LCD frame")?;
            image::imageops::replace(
                atlas,
                &frame,
                ((self.slot % SIDE) * w).into(),
                ((self.slot / SIDE) * h).into(),
            );
            self.images.push((seconds, self.index, self.slot));
            self.slot += 1;
            Ok(())
        }

        pub fn close_session(&mut self, folder: &Path, time: f64) -> Result<(), HubError> {
            if self.atlas.is_some() {
                self.ends.push((self.index, time));
            }
            self.flush(folder)
        }

        pub fn flush(&mut self, folder: &Path) -> Result<(), HubError> {
            if let Some(image) = self.atlas.take() {
                image
                    .save(folder.join(format!("lcd-{}.png", self.index)))
                    .map_err(|error| error.to_string())?;
                self.index += 1;
                self.slot = 0;
            }
            Ok(())
        }
    }
}
mod finish {
    //! Resolve temporary GPU slots before crossing the Blender process boundary.
    use ozton_scene::{
        materials::{library, Finish},
        texture::Surface,
    };
    use serde::Serialize;

    #[derive(Serialize)]
    pub(super) struct Material {
        name: &'static str,
        rgba: [f32; 4],
        metal: f32,
        rough: f32,
        transmission: f32,
        ior: f32,
        surface: Surface,
        axis: usize,
        repeat_m: f32,
        variation: (f32, f32, f32),
        unlit: bool,
    }

    impl Material {
        fn catalog(name: &'static str, f: Finish, axis: usize) -> Self {
            Self {
                name,
                rgba: f.srgb(),
                metal: f.metal,
                rough: f.rough,
                transmission: f.transmission,
                ior: f.ior,
                surface: f.surface,
                axis,
                repeat_m: f.surface.repeat_m(),
                variation: f.surface.variation(),
                unlit: f.unlit,
            }
        }

        pub fn stage() -> Result<Self, crate::HubError> {
            Ok(Self::catalog("stage", library()?.get("stage")?, 0))
        }

        pub fn resolve(
            [r, g, b, a, metal, rough, packed]: [f32; 7],
        ) -> Result<Self, crate::HubError> {
            let bits = packed as u32;
            if let Some(index) = (bits >> 5).checked_sub(1) {
                let (name, finish) = library()?
                    .by_index(index.try_into().map_err(|_| "Invalid finish slot")?)
                    .ok_or("Unknown scene finish")?;
                return Ok(Self::catalog(name, finish, ((bits >> 3) & 3) as usize));
            }
            // User geometry without a catalog binding retains its imported PBR factors.
            Ok(Self {
                name: "CAD",
                rgba: [r, g, b, a].map(|v| v.clamp(0., 1.)),
                metal: metal.clamp(0., 1.),
                rough: rough.clamp(0., 1.),
                transmission: 0.,
                ior: 1.5,
                surface: Surface::Smooth,
                axis: 0,
                repeat_m: 1.,
                variation: (0., 0., 0.),
                unlit: false,
            })
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        #[test]
        fn export_preserves_catalog_optics_and_grain() -> Result<(), crate::HubError> {
            for name in [
                "clear",
                "polycarbonate_frosted",
                "aluminum",
                "tile",
                "tagDark",
            ] {
                let f = library()?.get(name)?;
                for axis in 0..3 {
                    let [metal, rough, packed, _] = crate::render3d::surface_params(f, axis);
                    let m = Material::resolve([0., 0., 0., 1., metal, rough, packed])?;
                    assert_eq!((m.name, m.axis, m.surface), (name, axis, f.surface));
                    assert_eq!(
                        (m.ior, m.transmission, m.unlit),
                        (f.ior, f.transmission, f.unlit)
                    );
                    assert_eq!(m.rgba, f.srgb());
                }
            }
            let raw = Material::resolve([0.2, 0.3, 0.4, 0.5, 0.9, 0.32, 0.])?;
            assert_eq!(raw.rgba, [0.2, 0.3, 0.4, 0.5]);
            Ok(())
        }
    }
}
mod mesh;
mod motion;
mod sample;
mod settings {
    use std::path::PathBuf;

    use emath::{pos2, vec2, Rect};
    use serde_json::{json, Value};

    use crate::{
        render3d::{Camera3D, Projection, Vec3, World},
        replay::Replay,
    };

    pub(super) const FPS: usize = 60;
    const ASPECT: f32 = 16. / 9.;

    pub(super) struct Settings {
        pub blender: PathBuf,
        lighting: World,
        viewport: Camera3D,
    }

    impl Settings {
        pub fn new(replay: &Replay, target: Vec3, world: World) -> Self {
            let frame = Rect::from_min_size(pos2(0., 0.), vec2(100. * ASPECT, 100.));
            Self {
                blender: default_blender(),
                lighting: match world {
                    World::Flat => World::Studio,
                    world => world,
                },
                viewport: replay.build_camera(frame, target, 1., true),
            }
        }

        pub fn render(&self, movie: &str) -> Value {
            json!({
                "fps": FPS, "movie": movie,
                "lighting": self.lighting, "rig": self.lighting.rig(),
            })
        }

        pub fn camera(&self) -> Value {
            let camera = self.viewport;
            json!({
                "eye": camera.position.to_array(),
                "target": camera.target.to_array(),
                "up": camera.up.to_array(),
                "shift": [-camera.lens_shift.x * ASPECT / 2., -camera.lens_shift.y / 2.],
                "fovy": camera.fovy,
                "orthographic": matches!(camera.projection, Projection::Orthographics),
            })
        }
    }

    fn default_blender() -> PathBuf {
        if let Some(path) = std::env::var_os("OZTON_BLENDER").filter(|p| !p.is_empty()) {
            return path.into();
        }
        let mac = PathBuf::from("/Applications/Blender.app/Contents/MacOS/Blender");
        if cfg!(target_os = "macos") && mac.is_file() {
            return mac;
        }
        PathBuf::from(if cfg!(windows) {
            "blender.exe"
        } else {
            "blender"
        })
    }
}
mod timeline {
    //! Merge chunked observation batches once per timestamp, preserving subframes.
    use crate::{log::Session, sim_events as events};

    pub(super) struct Tick {
        pub time: f64,
        pub robot: bool,
        pub field: bool,
        pub display: bool,
    }

    pub(super) fn ticks(session: &Session, from: f64, to: f64) -> impl Iterator<Item = Tick> + '_ {
        let mut times = vec![from, to];
        let has_bodies = session.streams.contains_key(events::BODY_POSES);
        for (name, indices) in &session.streams {
            if matches!(
                name.as_str(),
                events::FIELD_OBJECTS
                    | events::FIELD_SCORE
                    | events::BODY_POSES
                    | events::DISPLAY_FRAME
            ) || (!has_bodies && ozton_scene::reconstruction::relevant(name))
            {
                times.extend(
                    indices
                        .iter()
                        .filter_map(|&i| session.rows[i].time)
                        .filter(|&t| t > from && t < to),
                );
            }
        }
        // Sparse commands continue to move the mechanism between packets.
        if !has_bodies
            && session
                .streams
                .keys()
                .any(|k| k == ozton_log::shaft::KIND || k.starts_with("MOTOR ["))
        {
            let step = ozton_log::shaft::PERIOD.as_secs_f64();
            times.extend((1..((to - from) / step).ceil() as usize).map(|i| from + i as f64 * step));
        }
        times.sort_unstable_by(f64::total_cmp);
        times.dedup();
        times.into_iter().map(move |time| {
            let changed = |stream| session.latest(stream, time).and_then(|r| r.time) == Some(time);
            let edge = time == from || time == to;
            Tick {
                time,
                robot: edge || !has_bodies || changed(events::BODY_POSES),
                field: edge || changed(events::FIELD_OBJECTS) || changed(events::FIELD_SCORE),
                display: time == from || changed(events::DISPLAY_FRAME),
            }
        })
    }
}
mod tracks;

use std::{
    fs::File,
    io::{self, BufWriter, Write},
    path::Path,
    sync::Arc,
};

use serde_json::json;
use settings::Settings;
use tempfile::{tempdir, NamedTempFile};

use crate::{
    log::Session,
    render3d::{capture_geometry, MeshDraw},
    scene,
    workspaces::field::{Tab, Telemetry},
};

pub(crate) struct Export {
    settings: Settings,
    sessions: Vec<Arc<Session>>,
    duration: f64,
    cfg: scene::Config,
    assets: Arc<crate::models::Assets>,
    layout: scene::FieldLayout,
    field: Vec<MeshDraw>,
    robot: Option<Arc<crate::models::RobotModel>>,
}

impl Export {
    pub fn snapshot(tab: &Tab, world: crate::render3d::World) -> Result<Self, crate::HubError> {
        let data = tab
            .telemetry()
            .ok_or("Open a recording or simulation first")?;
        let target = camera_target(tab, &data);
        let sessions = match &tab.source {
            crate::workspaces::field::Source::Replay { run, .. } => run.sessions.clone(),
            _ => vec![data.session.ok_or("No recording available yet")?],
        };
        let duration: f64 = sessions.iter().map(|session| session.duration).sum();
        if !duration.is_finite() || duration <= 0. {
            return Err("The recording has no duration".into());
        }
        if (duration * settings::FPS as f64).ceil() >= 1_048_574. {
            return Err("This recording exceeds Blender’s frame limit at 60 fps".into());
        }
        let geometry = &tab.geometry;
        if geometry.robot_loading() {
            return Err("Wait for the scene geometry to finish loading".into());
        }
        let cfg = &geometry.cfg;
        let layout = tab.replay.field_layout();
        let assets = geometry
            .assets
            .clone()
            .ok_or("Wait for the field geometry to finish loading")?;
        let field = capture_geometry(|| {
            if layout == scene::FieldLayout::Empty {
                assets.draw_field(layout);
            } else {
                assets.draw_field_dynamic(&[]);
            }
            scene::draw_obstacles(cfg);
        });
        Ok(Self {
            settings: Settings::new(&tab.replay, target, world),
            sessions,
            duration,
            cfg: cfg.clone(),
            field,
            assets,
            layout,
            robot: geometry.shared_robot(),
        })
    }

    pub(super) fn save(self, path: &Path) -> Result<String, crate::HubError> {
        let movie = cli::movie_path(path)?;
        let profile = self.write_scene(
            path,
            movie
                .file_name()
                .and_then(|s| s.to_str())
                .ok_or("Choose a UTF-8 filename")?,
        )?;
        cli::render(&self.settings.blender, path)
            .map_err(|err| format!("Saved {} but could not open Blender ({err}). Open the file and choose Render Animation.", path.display()))?;
        Ok(format!(
            "Launching Blender to render {} · {profile}",
            movie.display()
        ))
    }

    fn write_scene(&self, path: &Path, movie: &str) -> Result<String, crate::HubError> {
        let range = [0., self.duration];
        let motion = motion::Motion::recording(&self.sessions, self.cfg.clockwise_heading, range)?;
        let staging = tempdir()?;
        let folder = staging.path();
        let mut geometry = mesh::Geometry::default();
        let mut buffer = BufWriter::new(File::create(folder.join("geometry.bin"))?);
        let field = geometry.group(&self.field, &mut buffer)?;
        let tracks = self.sample(range, &mut geometry, &mut buffer, folder)?;
        buffer.flush()?;
        let size = ozton_scene::texture::WEAR_SIZE;
        image::save_buffer(
            folder.join("tyre-wear.png"),
            &ozton_scene::FIELD_WEAR[..size * size],
            size as u32,
            size as u32,
            image::ColorType::L8,
        )
        .map_err(|err| format!("Could not write field wear: {err}"))?;
        let manifest = json!({
            "wear_span": ozton_scene::texture::WEAR_SPAN_M,
            "meshes": geometry.meshes,
            "finishes": geometry.finishes,
            "stage": finish::Material::stage()?,
            "field": field,
            "tracks": tracks,
            "field_size": [self.cfg.width_m,self.cfg.length_m],
            "robot_name": if self.robot.is_some() { "Robot CAD" } else { "Robot footprint" },
            "motion": motion,
            "duration": self.duration,
            "render": self.settings.render(movie),
            "camera": self.settings.camera(),
        });
        let data = File::create(folder.join("scene.json"))?;
        let mut data = BufWriter::new(data);
        serde_json::to_writer(&mut data, &manifest)?;
        data.flush()?;
        cli::build(&self.settings.blender, folder)?;
        let profile = std::fs::read_to_string(folder.join("cycles.txt"))?;
        let generated = folder.join("scene.blend");
        let mut blend =
            File::open(generated).map_err(|e| format!("Blender produced no scene file ({e})"))?;
        let mut file = NamedTempFile::new_in(path.parent().unwrap_or(Path::new(".")))?;
        io::copy(&mut blend, file.as_file_mut())?;
        file.as_file().sync_all()?;
        file.persist_noclobber(path).map_err(|e| {
            if e.error.kind() == io::ErrorKind::AlreadyExists {
                "Choose a new filename to keep the existing file".to_string()
            } else {
                e.error.to_string()
            }
        })?;
        Ok(profile)
    }
}

fn camera_target(tab: &Tab, data: &Telemetry) -> crate::render3d::Vec3 {
    let replay = &tab.replay;
    let robot = replay
        .follow
        .then(|| {
            let frame = data
                .scene_session(replay.follow_live)
                .map(|session| ozton_scene::replay::Frame::at(session, replay.t));
            let truth = data
                .sample_viewport(replay)
                .map(|live| scene::TruthPose3D::from(live.truth))
                .or_else(|| frame?.truth().map(|truth| truth.pose));
            if let Some(pose) = truth {
                return Some(scene::ground(pose.x, pose.y, pose.z));
            }
            frame
                .and_then(|frame| frame.estimate())
                .map(|pose| scene::ground(pose.x, pose.y, 0.))
                .or_else(|| data.fallback_pose.map(|[x, y, _]| scene::ground(x, y, 0.)))
        })
        .flatten();
    replay.field_camera_target(robot)
}
