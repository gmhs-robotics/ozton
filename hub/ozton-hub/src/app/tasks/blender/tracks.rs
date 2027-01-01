//! Keep one set of shared meshes per rigid assembly. Store only changes
//! between equal poses, with separate visibility intervals for respawns.
use std::{collections::HashMap, io::Write};

use glam::{Mat4, Quat, Vec3};
use serde::Serialize;

use super::mesh::{Geometry, Instance};
use crate::{render3d::MeshDraw, HubError};

#[derive(Default, Serialize)]
pub(super) struct Tracks {
    objects: Vec<Object>,
    pub scores: Vec<f64>,
    pub display: super::display::Display,
    #[serde(skip)]
    active: HashMap<String, usize>,
}

#[derive(Serialize)]
struct Object {
    name: String,
    robot: bool,
    parts: Vec<Instance>,
    start: f64,
    end: Option<f64>,
    shapes: Vec<(f64, usize)>,
    #[serde(skip)]
    keys: Vec<(f64, Vec3, Quat)>,
    offset: usize,
    count: usize,
    #[serde(skip)]
    seen: bool,
    #[serde(skip)]
    members: Vec<(u64, Mat4)>,
}

impl Tracks {
    pub fn frame<'a>(
        &'a mut self,
        geometry: &'a mut Geometry,
        output: &'a mut dyn Write,
        seconds: f64,
        robot: bool,
    ) -> Snapshot<'a> {
        Snapshot {
            tracks: self,
            geometry,
            output,
            seconds,
            robot,
        }
    }

    /// Each row is eight little-endian floats. Time, XYZ and quaternion XYZW.
    pub fn finish(&mut self, mut out: impl Write) -> Result<(), HubError> {
        let mut offset = 0;
        for object in &mut self.objects {
            object.offset = offset;
            object.count = object.keys.len();
            for (t, pos, q) in object.keys.drain(..) {
                for x in [t as f32]
                    .into_iter()
                    .chain(pos.to_array())
                    .chain(q.to_array())
                {
                    out.write_all(&x.to_le_bytes())?;
                    offset += 4;
                }
            }
        }
        out.flush()?;
        Ok(())
    }
}

pub(super) struct Snapshot<'a> {
    tracks: &'a mut Tracks,
    geometry: &'a mut Geometry,
    output: &'a mut dyn Write,
    seconds: f64,
    robot: bool,
}

impl Snapshot<'_> {
    pub fn add(&mut self, name: String, pose: Mat4, parts: &[MeshDraw]) -> Result<(), HubError> {
        if parts.is_empty() {
            return Ok(());
        }
        if !pose.is_finite() || pose.determinant().abs() < f32::EPSILON {
            return Err(format!("Invalid transform for {name}").into());
        }
        let (_, rotation, pos) = pose.to_scale_rotation_translation();
        let mut q = rotation.normalize();
        let tracks = &mut self.tracks;
        // A compressed tread switches from rigid geometry to the deforming
        // surface stream. Split the assembly if its membership changes.
        if let Some(&i) = tracks.active.get(&name) {
            let obj = &mut tracks.objects[i];
            if obj.shapes.is_empty()
                && !obj
                    .members
                    .iter()
                    .copied()
                    .eq(parts.iter().map(|(mesh, m, _)| (mesh.id, *m)))
            {
                obj.end = Some(self.seconds);
                tracks.active.remove(&name);
            }
        }
        let index = if let Some(index) = tracks.active.get(&name) {
            *index
        } else {
            let index = tracks.objects.len();
            let members = parts.iter().map(|(mesh, m, _)| (mesh.id, *m)).collect();
            let parts = self.geometry.group(parts, &mut self.output)?;
            tracks.active.insert(name.clone(), index);
            tracks.objects.push(Object {
                members,
                name,
                parts,
                robot: self.robot,
                start: self.seconds,
                end: None,
                shapes: vec![],
                keys: vec![],
                offset: 0,
                count: 0,
                seen: false,
            });
            index
        };
        let obj = &mut tracks.objects[index];
        obj.seen = true;
        if let Some((_, _, previous)) = obj.keys.last() {
            if previous.dot(q) < 0. {
                q = -q;
            }
        }
        // Retain both ends of a hold, so a later movement starts on time.
        let len = obj.keys.len();
        if len >= 2
            && obj.keys[len - 2..]
                .iter()
                .all(|(_, p, r)| *p == pos && *r == q)
        {
            obj.keys.pop();
        }
        obj.keys.push((self.seconds, pos, q));
        Ok(())
    }

    pub fn flexible(&mut self, draw: &MeshDraw) -> Result<(), HubError> {
        let vertices = &draw.0.vertices;
        let name = format!("Flexible surfaces · {} vertices", vertices.len());
        self.add(name.clone(), Mat4::IDENTITY, std::slice::from_ref(draw))?;
        let obj = &mut self.tracks.objects[self.tracks.active[&name]];
        let offset = self.geometry.positions(vertices, &mut self.output)?;
        obj.shapes.push((self.seconds, offset));
        Ok(())
    }

    pub fn finish(self, boundary: bool) {
        let objects = &mut self.tracks.objects;
        self.tracks.active.retain(|_, index| {
            let obj = &mut objects[*index];
            if obj.robot != self.robot {
                return true;
            }
            if !obj.seen || boundary {
                obj.end = Some(self.seconds);
                return false;
            }
            obj.seen = false;
            true
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render3d::{capture_geometry, draw_cube, Color};

    #[test]
    fn holds_and_respawns_keep_their_timing_and_share_meshes() -> Result<(), HubError> {
        let cube =
            capture_geometry(|| draw_cube(Vec3::ZERO, Vec3::ONE, None, Color::new(1., 0., 0., 1.)));
        let mut tracks = Tracks::default();
        let mut geometry = Geometry::default();
        let mut bytes = vec![];
        for time in 0..7 {
            let mut frame = tracks.frame(&mut geometry, &mut bytes, f64::from(time), false);
            if time != 4 {
                let x = if time < 3 { 0. } else { 1. };
                frame.add("Piece 3".into(), Mat4::from_translation(Vec3::X * x), &cube)?;
            }
            frame.finish(false);
        }
        assert_eq!(geometry.meshes.len(), 1);
        assert_eq!(tracks.objects.len(), 2);
        assert_eq!(tracks.objects[0].end, Some(4.));
        assert_eq!(tracks.objects[1].start, 5.);
        assert_eq!(
            tracks.objects[0]
                .keys
                .iter()
                .map(|k| k.0)
                .collect::<Vec<_>>(),
            [0., 2., 3.]
        );
        let mut poses = vec![];
        tracks.finish(&mut poses)?;
        assert_eq!(tracks.objects[1].offset, 3 * 32);
        assert_eq!(poses.len(), 5 * 32);
        Ok(())
    }
}
