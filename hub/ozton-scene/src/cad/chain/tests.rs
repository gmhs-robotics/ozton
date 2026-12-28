use std::f32::consts::TAU;

use glam::{Vec3, vec3};

use super::*;

fn pins() -> Vec<Vec3> {
    // Two straight runs around 12-tooth sprockets.
    let pitch = 0.00974;
    let radius = pitch / (2. * (TAU / 24.).sin());
    let mut points = Vec::new();
    for side in [1., -1.] {
        for i in 0..11 {
            points.push(vec3((i as f32 - 5.5) * pitch, 0., radius) * side);
        }
        for i in 0..6 {
            let (s, c) = (TAU * i as f32 / 12.).sin_cos();
            points.push(vec3(5.5 * pitch + radius * s, 0., radius * c) * side);
        }
    }
    points
}

fn triangles(pins: &[Vec3]) -> impl Iterator<Item = [(Vec3, Vec3); 3]> {
    pins.iter().flat_map(|&pin| {
        let rim = |normal: Vec3, sign: f32| {
            (
                pin + normal * ROLLER_RADIUS + Vec3::Y * sign * HALF_SPAN,
                normal,
            )
        };
        [
            [rim(Vec3::X, 1.), rim(Vec3::X, -1.), rim(Vec3::Z, 1.)],
            [rim(Vec3::Z, -1.), rim(Vec3::X, -1.), rim(Vec3::Z, 1.)],
        ]
    })
}

const MAX: Vec3 = vec3(0.08, 0.00727, 0.025);

#[test]
fn recovers_rollers_in_any_triangle_order_and_builds_outward_faces() {
    let mut pins = pins();
    pins.reverse();
    pins.swap(0, 13);
    let mesh = recover(-MAX, MAX, triangles(&pins)).unwrap().mesh();
    for pin in pins {
        let center = pin + Vec3::Y * HALF_SPAN;
        assert!(mesh.vertices.iter().any(|(p, _)| {
            (p.y - center.y).abs() < FIT_TOLERANCE
                && (p.distance(center) - ROLLER_RADIUS).abs() < FIT_TOLERANCE
        }));
    }
    for tri in mesh.indices.as_chunks::<3>().0 {
        let [(a, n), (b, _), (c, _)] = tri.map(|i| mesh.vertices[i as usize]);
        assert!(n.is_normalized());
        assert!((b - a).cross(c - a).dot(n) > 0.);
    }
}

#[test]
fn closes_odd_length_run_and_rejects_two_separate_cycles() {
    let radius = 0.00974 / (2. * (TAU / 70.).sin());
    let mut pins: Vec<_> = (0..35)
        .map(|i| {
            let (s, c) = (TAU * i as f32 / 35.).sin_cos();
            vec3(s, 0., c) * radius
        })
        .collect();
    assert_eq!(closed_route(&pins, Vec3::Y).unwrap().len(), 35);
    pins.extend((0..35).map(|i| {
        let (s, c) = (TAU * i as f32 / 35.).sin_cos();
        vec3(s, 0., c) * radius + Vec3::X
    }));
    assert!(closed_route(&pins, Vec3::Y).is_none());
}

#[test]
fn falls_back_on_open_ambiguous_or_non_roller_geometry() {
    let mut pins = pins();
    assert!(recover(-MAX, MAX, triangles(&pins[1..])).is_none());
    pins.push(pins[0] + Vec3::Z * 0.00974);
    assert!(recover(-MAX, MAX, triangles(&pins)).is_none());
    pins.pop();
    let slab = [(Vec3::Y, Vec3::X), (-Vec3::Y, Vec3::X), (Vec3::Z, Vec3::X)];
    assert!(recover(-MAX, MAX, triangles(&pins).chain([slab])).is_none());
}

#[test]
fn duplicate_chain_instances_share_geometry_but_retain_occurrences_and_poses() {
    let gltf = serde_json::json!({
        "asset": {"version":"2.0"},
        "scenes": [{"nodes":[0,1]}],
        "nodes": [
            {"mesh":0, "translation":[1,0,0], "extensions":{"PTC_onshape_metadata":{"id":["a"]}}},
            {"mesh":0, "translation":[2,0,0], "extensions":{"PTC_onshape_metadata":{"id":["b"]}}}
        ],
        "meshes": [{"name":"35\u{200f} Link High Strength Chain (276-2172)", "primitives":[{"attributes":{"POSITION":0}}]}],
        "buffers": [{"byteLength":36}],
        "bufferViews": [{"buffer":0, "byteLength":36}],
        "accessors": [{"bufferView":0,"componentType":5126,"type":"VEC3","count":3,"min":[0,0,0],"max":[1,1,1]}]
    });
    let doc = gltf::Gltf::from_slice(&serde_json::to_vec(&gltf).unwrap()).unwrap();
    let assembly = super::super::resolve(&doc, &[], &Default::default()).unwrap();
    assert_eq!(assembly.variants.len(), 1);
    assert!(assembly.variants[0].high_strength_chain);
    assert_eq!(assembly.instances.len(), 2);
    for (id, x) in [("a", 1.), ("b", 2.)] {
        let instance = assembly.instances.iter().find(|i| i.path == [id]).unwrap();
        assert_eq!(instance.mesh, 0);
        assert_eq!(instance.transform.transform_point3(Vec3::ZERO), Vec3::X * x);
    }
}

#[test]
fn advance_one_link_per_tooth_and_keep_pins_connected_in_reverse() {
    let route = recover(-MAX, MAX, triangles(&pins())).unwrap();
    let end = Vec3::X * 5.5 * route.pitch();
    assert!(route.wraps(-end, -Vec3::Y, 12));
    assert!(!route.wraps(end, Vec3::Z, 12));
    assert!(!route.wraps(end + Vec3::Y * 0.005, Vec3::Y, 12));
    let drive = route.drive([-end, end], 12).unwrap();
    let links = |angle| drive.transforms(angle, Vec3::NEG_Z).collect::<Vec<_>>();
    let rest = links(0.);
    for teeth in [-1., -0.5, 1.] {
        let moving = links(teeth * TAU / 12.);
        for (i, link) in moving.iter().enumerate() {
            let next = moving[(i + 1) % moving.len()].w_axis.truncate();
            assert!(
                link.transform_point3(Vec3::X * route.pitch())
                    .distance(next)
                    < 1e-6
            );
            if teeth != -0.5 {
                let j = (i as isize + teeth as isize).rem_euclid(rest.len() as isize);
                assert!(link.w_axis.distance(rest[j as usize].w_axis) < 1e-6);
            } else {
                assert!(link.w_axis.distance(rest[i].w_axis) > 0.004);
            }
        }
    }
}
