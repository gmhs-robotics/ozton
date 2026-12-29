use glam::Vec3;
use ozton_robot_model::ColliderShape;

pub(super) fn box_edges(lo: Vec3, hi: Vec3, mut line: impl FnMut(Vec3, Vec3)) {
    let point = |i: usize| {
        Vec3::from_array(std::array::from_fn(|axis| {
            if i & (1 << axis) == 0 {
                lo[axis]
            } else {
                hi[axis]
            }
        }))
    };
    for i in 0..8 {
        for bit in [1, 2, 4] {
            if i & bit == 0 {
                line(point(i), point(i | bit));
            }
        }
    }
}
pub(super) fn outline(shape: &ColliderShape, mut line: impl FnMut(Vec3, Vec3)) {
    let v = |p: [f64; 3]| Vec3::from(p.map(|x| x as f32));
    match shape {
        ColliderShape::Box { half_extents_m: h } => box_edges(-v(*h), v(*h), line),
        ColliderShape::ConvexPoints { points_m } => {
            let (lo, hi) = points_m.iter().fold(
                (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
                |(lo, hi), p| (lo.min(v(*p)), hi.max(v(*p))),
            );
            box_edges(lo, hi, line);
        }
        ColliderShape::Cylinder {
            radius_m,
            half_height_m,
        } => {
            let h = Vec3::Z * *half_height_m as f32;
            for i in 0..16 {
                let at = |k: f32| {
                    let (s, c) = (k * std::f32::consts::TAU / 16.).sin_cos();
                    Vec3::new(c, s, 0.) * *radius_m as f32
                };
                let a = at(i as f32);
                let b = at((i + 1) as f32);
                line(a - h, b - h);
                line(a + h, b + h);
                if i % 4 == 0 {
                    line(a - h, a + h);
                }
            }
        }
        ColliderShape::Sphere { radius_m } => {
            let r = Vec3::splat(*radius_m as f32);
            box_edges(-r, r, line);
        }
    }
}
