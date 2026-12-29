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
        use ozton_simulator::protocol::{DISPLAY_HEIGHT, DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH};
        if w != DISPLAY_WIDTH || !matches!(h, DISPLAY_HEIGHT | DISPLAY_LCD_HEIGHT) {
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
