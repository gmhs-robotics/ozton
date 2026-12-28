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
