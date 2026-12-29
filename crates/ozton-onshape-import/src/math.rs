//! Rigid transforms in the row-major convention of Onshape occurrences.
pub use onshape_api::models::{ID, Matrix, V};
pub const X: V = [1., 0., 0.];
pub const Y: V = [0., 1., 0.];
pub const Z: V = [0., 0., 1.];
pub fn add(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] + b[i])
}
pub fn sub(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] - b[i])
}
pub fn scale(a: V, k: f64) -> V {
    a.map(|v| v * k)
}
pub fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub fn norm(a: V) -> f64 {
    dot(a, a).sqrt()
}
pub fn unit(a: V) -> V {
    let n = norm(a);
    if n > 1e-12 { scale(a, 1. / n) } else { Z }
}
pub fn pos(t: Matrix) -> V {
    [t[3], t[7], t[11]]
}
pub fn rot(t: Matrix, a: V) -> V {
    std::array::from_fn(|i| (0..3).map(|j| t[4 * i + j] * a[j]).sum())
}
pub fn point(t: Matrix, a: V) -> V {
    add(pos(t), rot(t, a))
}
pub fn mul(a: Matrix, b: Matrix) -> Matrix {
    std::array::from_fn(|i| (0..4).map(|k| a[i / 4 * 4 + k] * b[k * 4 + i % 4]).sum())
}
pub fn frame(x: V, y: V, z: V, p: V) -> Matrix {
    let mut t = ID;
    for (j, c) in [x, y, z, p].iter().enumerate() {
        for i in 0..3 {
            t[4 * i + j] = c[i];
        }
    }
    t
}
pub fn translate(p: V) -> Matrix {
    frame(X, Y, Z, p)
}
pub fn inverse(t: Matrix) -> Matrix {
    let mut out = std::array::from_fn(|i| t[i % 4 * 4 + i / 4]);
    out[12..15].fill(0.);
    let p = rot(out, scale(pos(t), -1.));
    for i in 0..3 {
        out[4 * i + 3] = p[i];
    }
    out
}
pub fn rpy(t: Matrix) -> V {
    let pitch = (-t[8]).atan2(t[0].hypot(t[4]));
    if t[0].hypot(t[4]) < 1e-10 {
        [0., pitch, (-t[1]).atan2(t[5])]
    } else {
        [t[9].atan2(t[10]), pitch, t[4].atan2(t[0])]
    }
}
pub fn quat(t: Matrix) -> [f64; 4] {
    // Choose the largest component to avoid cancellation near a half turn.
    let tr = t[0] + t[5] + t[10];
    if tr > 0. {
        let s = 2. * (1. + tr).sqrt();
        return [
            (t[9] - t[6]) / s,
            (t[2] - t[8]) / s,
            (t[4] - t[1]) / s,
            s / 4.,
        ];
    }
    let i = (0..3).max_by(|a, b| t[5 * a].total_cmp(&t[5 * b])).unwrap();
    let (j, k) = ((i + 1) % 3, (i + 2) % 3);
    let s = 2. * (1. + 2. * t[5 * i] - tr).sqrt();
    let mut q = [0.; 4];
    q[i] = s / 4.;
    q[j] = (t[4 * i + j] + t[4 * j + i]) / s;
    q[k] = (t[4 * i + k] + t[4 * k + i]) / s;
    q[3] = (t[4 * k + j] - t[4 * j + k]) / s;
    q
}

pub(crate) fn connector_axis(connector: &crate::MateConnector) -> V {
    if norm(connector.z_axis) > 1e-9 {
        unit(connector.z_axis)
    } else {
        unit(cross(connector.x_axis, connector.y_axis))
    }
}
