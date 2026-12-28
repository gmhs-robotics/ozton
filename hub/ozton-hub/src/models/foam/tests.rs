use ozton_scene::field::Layout;

use super::*;
use crate::models::Model;

#[test]
fn worn_tiles_keep_their_footprint_and_have_sparse_recesses() -> Result<(), crate::HubError> {
    let layout = Layout::default();
    let model = Model::bundled(layout.base_model().1)?;
    let tile = model.instance(&layout, "tile", Some("tile"))?;
    let area = |mesh: &Mesh| -> f64 {
        mesh.indices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|face| {
                let [a, b, c] = face.map(|i| mesh.vertices[i as usize].position);
                (b - a).cross(c - a).y.abs() as f64
            })
            .sum()
    };
    let mut count = 0;
    let mut total = 0;
    for piece in layout.base(3.6, 3.6).iter().filter(|p| p.root == "tile") {
        total += 1;
        if let Some(worn) = chipped(&tile, piece.transform) {
            count += 1;
            assert!((area(&worn[0]) - area(&tile[0])).abs() < 1e-6);
            let extra = &worn[0].vertices[tile[0].vertices.len()..];
            assert!(extra
                .iter()
                .all(|v| v.position.is_finite() && Vec3::from_array(v.normal).is_normalized()));
            assert!(extra.iter().any(|v| v.position.y > 0.0005));
        }
    }
    assert!(count > 0 && count < total / 2);
    Ok(())
}
