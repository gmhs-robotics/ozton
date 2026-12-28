use super::measure_mesh;
use crate::components::polycarbonate::{DENSITY_KG_M3, Polycarbonate, THICKNESS_0_070_IN_M};

type Triangle = [[f64; 3]; 3];

// Extrude a counterclockwise cross section, fan-triangulated from its first point.
fn extrude(profile: &[[f64; 2]], width: f64) -> Vec<Triangle> {
    let point = |i: usize, z| [profile[i][0], profile[i][1], z];
    let mut triangles = Vec::new();
    for i in 0..profile.len() {
        let j = (i + 1) % profile.len();
        let [a, b, c, d] = [
            point(i, 0.0),
            point(j, 0.0),
            point(j, width),
            point(i, width),
        ];
        triangles.extend([[a, b, c], [a, c, d]]);
        if i != 0 && j != 0 {
            triangles.extend([[point(0, 0.0), b, a], [point(0, width), d, c]]);
        }
    }
    triangles
}

#[test]
fn folded_sheet_uses_developed_area_and_preserves_mass() {
    let t = THICKNESS_0_070_IN_M;
    let profile = [
        [0., 0.],
        [0.12, 0.],
        [0.12, t],
        [t, t],
        [t, 0.08],
        [0., 0.08],
    ];
    let mesh = measure_mesh(extrude(&profile, 0.06));
    let sheet = mesh.sheet.unwrap();
    let area = (0.12 + 0.08 - t) * 0.06;
    assert!((sheet.thickness_m - t).abs() < 1e-12);
    assert!((sheet.area_m2 - area).abs() < 1e-12);
    let mut component = Polycarbonate {
        thickness_m: sheet.thickness_m,
        area_m2: Some(sheet.area_m2),
        baseline_mass_kg: Some(mesh.volume_m3 * DENSITY_KG_M3),
        ..Default::default()
    };
    assert!(component.mass_delta_kg().abs() < 1e-12);
    component.thickness_m *= 2.;
    assert!((component.mass_delta_kg() - area * t * DENSITY_KG_M3).abs() < 1e-12);
}

#[test]
fn rotated_flat_sheet_keeps_nonstandard_gauge_and_reversed_winding() {
    let t = 0.0023;
    let mut triangles = extrude(&[[0., 0.], [0.1, 0.], [0.1, t], [0., t]], 0.06);
    for tri in &mut triangles {
        tri.swap(0, 1);
        for [x, y, _] in tri {
            (*x, *y) = (3. + 0.8 * *x - 0.6 * *y, 5. + 0.6 * *x + 0.8 * *y);
        }
    }
    let sheet = measure_mesh(triangles).sheet.unwrap();
    assert!((sheet.thickness_m - t).abs() < 1e-12);
    assert!((sheet.area_m2 - 0.006).abs() < 1e-12);
}

#[test]
fn no_gauge_for_blocks_or_open_surfaces() {
    let block = extrude(&[[0., 0.], [1., 0.], [1., 1.], [0., 1.]], 1.);
    assert!(measure_mesh(block).sheet.is_none());
    let mut open = extrude(&[[0., 0.], [0.1, 0.], [0.1, 0.001], [0., 0.001]], 0.06);
    open.pop();
    assert!(measure_mesh(open).sheet.is_none());
    assert!(measure_mesh([[[0.; 3]; 3]]).sheet.is_none());
}
