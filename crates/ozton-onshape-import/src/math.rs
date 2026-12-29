//! Rigid transforms in the row-major convention of Onshape occurrences.
pub use onshape_api::models::{ID, Matrix, V};
pub const X: V = [1., 0., 0.];
pub const Y: V = [0., 1., 0.];
pub const Z: V = [0., 0., 1.];
use glam::{DMat3, DMat4, DQuat, DVec3, EulerRot};
fn matrix(t: Matrix) -> DMat4 {
    DMat4::from_cols_array(&t).transpose()
}
fn rows(t: DMat4) -> Matrix {
    t.transpose().to_cols_array()
}
pub fn add(a: V, b: V) -> V {
    (DVec3::from(a) + DVec3::from(b)).to_array()
}
pub fn sub(a: V, b: V) -> V {
    (DVec3::from(a) - DVec3::from(b)).to_array()
}
pub fn scale(a: V, k: f64) -> V {
    (DVec3::from(a) * k).to_array()
}
pub fn dot(a: V, b: V) -> f64 {
    DVec3::from(a).dot(b.into())
}
pub fn cross(a: V, b: V) -> V {
    DVec3::from(a).cross(b.into()).to_array()
}
pub fn norm(a: V) -> f64 {
    DVec3::from(a).length()
}
pub fn unit(a: V) -> V {
    if norm(a) > 1e-12 {
        DVec3::from(a).normalize().to_array()
    } else {
        Z
    }
}
pub fn pos(t: Matrix) -> V {
    matrix(t).w_axis.truncate().to_array()
}
pub fn rot(t: Matrix, a: V) -> V {
    matrix(t).transform_vector3(a.into()).to_array()
}
pub fn point(t: Matrix, a: V) -> V {
    matrix(t).transform_point3(a.into()).to_array()
}
pub fn mul(a: Matrix, b: Matrix) -> Matrix {
    rows(matrix(a) * matrix(b))
}
pub fn frame(x: V, y: V, z: V, p: V) -> Matrix {
    rows(DMat4::from_cols(
        DVec3::from(x).extend(0.),
        DVec3::from(y).extend(0.),
        DVec3::from(z).extend(0.),
        DVec3::from(p).extend(1.),
    ))
}
pub fn translate(p: V) -> Matrix {
    rows(DMat4::from_translation(p.into()))
}
pub fn inverse(t: Matrix) -> Matrix {
    // Orthogonal Onshape frames may include a reflection.
    let basis = DMat3::from_mat4(matrix(t)).transpose();
    let mut out = DMat4::from_mat3(basis);
    out.w_axis = (-basis * DVec3::from(pos(t))).extend(1.);
    rows(out)
}
pub fn rpy(t: Matrix) -> V {
    let (yaw, pitch, roll) = DMat3::from_mat4(matrix(t)).to_euler(EulerRot::ZYX);
    [roll, pitch, yaw]
}
pub fn quat(t: Matrix) -> [f64; 4] {
    DQuat::from_mat3(&DMat3::from_mat4(matrix(t)))
        .normalize()
        .to_array()
}

pub(crate) fn connector_axis(connector: &crate::MateConnector) -> V {
    if norm(connector.z_axis) > 1e-9 {
        unit(connector.z_axis)
    } else {
        unit(cross(connector.x_axis, connector.y_axis))
    }
}

#[test]
fn inverse_preserves_reflections_and_half_turns() {
    for x in [X, scale(X, -1.)] {
        let t = frame(x, scale(Y, -1.), Z, [1., 2., 3.]);
        assert_eq!(mul(t, inverse(t)), ID);
    }
    let q = DQuat::from_array(quat(frame(scale(X, -1.), scale(Y, -1.), Z, X)));
    assert!((q * DVec3::X + DVec3::X).length() < 1e-12);
}
