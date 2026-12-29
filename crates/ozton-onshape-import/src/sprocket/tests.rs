use super::*;

fn rim(count: usize, depth: f64) -> Vec<[V; 3]> {
    let at = |i: usize, z: f64| {
        let angle = TAU * i as f64 / count as f64;
        let radius = if i.is_multiple_of(2) {
            0.025
        } else {
            0.025 - depth
        };
        [radius * angle.cos(), radius * angle.sin(), z]
    };
    (0..count)
        .flat_map(|i| {
            let [a, b, c, d] = [
                at(i, -0.003),
                at(i + 1, -0.003),
                at(i + 1, 0.003),
                at(i, 0.003),
            ];
            [[a, b, c], [c, d, a]]
        })
        .collect()
}

#[test]
fn groove_measurement_rejects_convex_facets_and_odd_teeth() {
    assert!(Sprocket::measure(rim(24, 0.).into_iter(), ID).is_none());
    assert!(Sprocket::measure(rim(22, 0.004).into_iter(), ID).is_none());
    let mesh = rim(24, 0.004);
    let a = Sprocket::measure(mesh.iter().copied(), ID).unwrap();
    let b = Sprocket::measure(mesh.iter().rev().copied(), ID).unwrap();
    assert_eq!(a.teeth, 12);
    assert!((norm(a.radial) - 0.021).abs() < 1e-9);
    assert!((a.half_width - 0.003).abs() < 1e-9);
    assert_eq!(
        a.guides(&["a/b".into()], "body", true),
        b.guides(&["a/b".into()], "body", true)
    );
}
