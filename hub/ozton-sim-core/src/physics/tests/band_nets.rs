use rapier3d_f64::prelude::{ColliderBuilder, RigidBodyBuilder, RigidBodyType, Rotation, Vector};

use super::*;
use crate::{
    CadConnector, CadModelSpec, ContactMaterial,
    components::mechanical::rubber_band::{
        RubberBandModel,
        net::{RubberBandNet, SprocketGrooves},
    },
};

fn fixture() -> (RubberBandNet, [CadConnector; 4]) {
    let anchors = std::array::from_fn(|i| CadConnector {
        id: i.to_string(),
        name: i.to_string(),
        owner: (i / 2).to_string(),
        body_id: "rotor".into(),
        position_body_m: [
            if i % 2 == 0 { 0.04 } else { -0.04 },
            0.0,
            (i / 2) as f64 * 0.13,
        ],
    });
    let net = RubberBandNet {
        sprockets: [
            SprocketGrooves {
                grooves: ["0".into(), "1".into()],
                teeth: 16,
            },
            SprocketGrooves {
                grooves: ["2".into(), "3".into()],
                teeth: 16,
            },
        ],
        model: RubberBandModel::OfficeDepot64Crepe,
        count: 3,
        shaft_clearance_m: 0.005,
    };
    (net, anchors)
}

#[test]
fn each_loop_uses_opposite_grooves_and_has_gripping_return_strips() {
    let (net, anchors) = fixture();
    let geometry = net.geometry_from_connectors(&anchors).unwrap();
    assert_eq!(geometry.strips.len(), usize::from(net.count) * 8);
    let pitch = std::f64::consts::TAU / 16.0;
    for (strips, tooth) in geometry.strips.as_chunks::<8>().0.iter().zip([0., 3., 5.]) {
        let a = Vector::from(strips[0].local_pos_m);
        let b = Vector::from(strips[4].local_pos_m);
        assert!((a + b - Vector::Z * 0.13).length() < 1e-12);
        assert!((a.y.atan2(a.x) - pitch * tooth).abs() < 1e-12);
        for strip in strips {
            assert_eq!(strip.contact_material(), ContactMaterial::TRACTION_RUBBER);
            assert!(!strip.is_sensor);
        }
    }
    assert!(net.validate_installation(&geometry).is_ok());
    let generated = net.generate_bands(&anchors).unwrap();
    assert_eq!(generated.len(), 3);
    for (i, band) in generated.iter().enumerate() {
        let route = band.route.as_ref().unwrap();
        assert!(route.validate_connectors(&anchors, net.model).is_ok());
        assert_eq!(
            generated
                .iter()
                .filter(|other| route.overlaps(other.route.as_ref().unwrap()))
                .count(),
            1,
            "band {i}"
        );
    }
}

#[test]
fn rejects_misaligned_or_unequal_sprockets_and_slack_bands() {
    let (mut net, mut anchors) = fixture();
    net.sprockets[1].teeth = 18;
    assert!(net.geometry_from_connectors(&anchors).is_err());
    net.sprockets[1].teeth = 16;
    let rotation = Rotation::from_rotation_z(0.1);
    for anchor in &mut anchors[2..] {
        anchor.position_body_m = (rotation * Vector::from(anchor.position_body_m)).into();
    }
    assert!(net.geometry_from_connectors(&anchors).is_err());
    for anchor in &mut anchors[2..] {
        anchor.position_body_m = (rotation.inverse() * Vector::from(anchor.position_body_m)).into();
        anchor.position_body_m[2] = 0.05;
    }
    net.model = RubberBandModel::OfficeDepot117BCrepe;
    let geometry = net.geometry_from_connectors(&anchors).unwrap();
    assert!(net.validate_installation(&geometry).is_err());
}

#[test]
fn an_installed_band_grips_a_sliding_object() {
    use super::super::{contact_materials::collider_material, world::PIECE};

    let (mut net, mut anchors) = fixture();
    net.count = 1;
    for anchor in &mut anchors {
        let [radial, _, axial] = anchor.position_body_m;
        anchor.body_id = "chassis".into();
        anchor.position_body_m = [axial - 0.065, 0.0, 0.5 + radial];
    }
    let mut spec = build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());
    spec.cad = Some(CadModelSpec {
        glb_path: "rotor.glb".into(),
        metres_per_unit: 1.0,
        translation_m: [0.0; 3],
        rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
        body_occurrences: BTreeMap::new(),
        component_occurrences: BTreeMap::new(),
        connectors: anchors.into(),
        onshape_assembly: None,
    });
    let slide = |spec| {
        let mut world = PhysicsWorld::new(spec, "empty", (0., 0., 0.), 1).unwrap();
        let sim = &mut world.engine.sim;
        sim.bodies[world.robot_physics.chassis].set_body_type(RigidBodyType::Fixed, true);
        let block = sim.insert_body(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(0.0, 0.0, 0.552))
                .linvel(Vector::new(0.4, 0.0, 0.0))
                .lock_rotations(),
        );
        sim.insert_collider(
            collider_material(
                ColliderBuilder::cuboid(0.01, 0.008, 0.01),
                PIECE,
                ContactMaterial::ACRYLIC,
                false,
            ),
            Some(block),
        );
        world.step(0.08, true);
        world.engine.sim.bodies[block].linvel().x
    };
    let without_band = slide(spec.clone());
    let mut legacy = spec.clone();
    legacy
        .components
        .rubber_band_nets
        .insert("Intake".into(), net.clone());
    let with_legacy = slide(legacy);
    let bands = net
        .generate_bands(spec.cad.as_ref().unwrap().connectors.as_slice())
        .unwrap();
    assert_eq!(bands.len(), 1);
    spec.components
        .rubber_bands
        .insert("Band 1".into(), bands.into_iter().next().unwrap());
    let with_generated = slide(spec);
    assert!((without_band - 0.4).abs() < 0.01, "{without_band}");
    assert!(with_legacy < 0.2, "{with_legacy}");
    assert!((with_generated - with_legacy).abs() < 1e-9);
}
