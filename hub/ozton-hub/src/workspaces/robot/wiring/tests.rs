use std::path::Path;

use super::*;

fn robot() -> RobotCadBundle {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a/robot.ozton");
    RobotCadBundle::load_file(&path, None).unwrap()
}

#[test]
fn cancel_discards_port_and_field_and_delete_keeps_physical_wiring() {
    let mut bundle = robot();
    assert!(candidates(&bundle, DeviceKind::Motor).is_empty());
    Target::Drive.remove(&mut bundle);
    let motors = candidates(&bundle, DeviceKind::Motor);
    assert_eq!(motors.len(), 6);
    let (id, _, before) = motors.first().unwrap();
    let Page::Configure(mut draft) = Draft::component(&bundle, 0, id.clone(), DeviceKind::Motor)
    else {
        unreachable!()
    };
    assert!(!draft.bundle.can_assign_cad_port(id, 10));
    draft.bundle.wire_cad_component(id, Some(18));
    assert_eq!(draft.bundle.hardware.components[id].smart_port, Some(18));
    drop(draft);
    assert_eq!(bundle.hardware.components[id].smart_port, *before);
    assert!(!bundle
        .hardware
        .wiring
        .as_ref()
        .unwrap()
        .devices
        .contains_key(id));

    let Page::Configure(mut draft) = Draft::component(&bundle, 0, id.clone(), DeviceKind::Motor)
    else {
        unreachable!()
    };
    draft.bundle.wire_cad_component(id, Some(18));
    draft.apply(&mut bundle, None).unwrap();
    assert_eq!(candidates(&bundle, DeviceKind::Motor).len(), 5);
    assert!(drive::available(&bundle.hardware, drive::Step::Left, 18).is_none());
    draft.target.remove(&mut bundle);
    assert_eq!(bundle.hardware.components[id].smart_port, Some(18));
    assert_eq!(candidates(&bundle, DeviceKind::Motor).len(), 6);
}

#[test]
fn drive_ports_are_exclusive_and_invalid_edits_are_atomic() {
    let mut bundle = robot();
    let hardware = &bundle.hardware;
    for port in 1..=6 {
        assert_eq!(
            drive::available(hardware, drive::Step::Left, port).is_some(),
            port <= 3
        );
        assert_eq!(
            drive::available(hardware, drive::Step::Right, port).is_some(),
            port > 3
        );
        assert!(drive::available(hardware, drive::Step::Tracking, port).is_none());
    }
    assert!(drive::available(hardware, drive::Step::Tracking, 10).is_some());
    assert!(drive::available(hardware, drive::Step::Left, 10).is_none());
    let mut draft = Draft::create(&bundle, 1, Target::Drive, false);
    draft.bundle.hardware.drivetrain.as_mut().unwrap().name = "controller".into();
    assert!(draft.apply(&mut bundle, None).is_err());
    assert_eq!(
        bundle.hardware.drivetrain.as_ref().unwrap().name,
        "drivetrain"
    );
    draft.bundle.hardware.drivetrain.as_mut().unwrap().name = "drive".into();
    draft.apply(&mut bundle, None).unwrap();
    assert_eq!(bundle.hardware.drivetrain.as_ref().unwrap().name, "drive");
}

#[test]
fn three_wire_devices_share_banks_but_reserve_both_ports_of_a_pair() {
    use ozton_robot::wiring::AdiDevice;
    let mut bundle = robot();
    let encoder = AccessoryKind::Adi {
        port: 3,
        expander: Some(14),
        device: AdiDevice::Encoder { ticks: 360 },
    };
    let Page::Configure(mut draft) = Draft::accessory(&bundle, 0, encoder) else {
        unreachable!()
    };
    draft.apply(&mut bundle, None).unwrap();
    for (bank, port, expected) in [
        (Some(14), 4, false),
        (Some(14), 5, true),
        (None, 4, true),
        (Some(1), 1, false),
    ] {
        let digital = AccessoryKind::Adi {
            port,
            expander: bank,
            device: AdiDevice::DigitalIn,
        };
        let Page::Configure(mut draft) = Draft::accessory(&bundle, 1, digital) else {
            unreachable!()
        };
        assert_eq!(draft.apply(&mut bundle, None).is_ok(), expected);
    }
    let Page::Configure(mut draft) =
        Draft::accessory(&bundle, 2, AccessoryKind::Optical { port: 14 })
    else {
        unreachable!()
    };
    assert!(draft.apply(&mut bundle, None).is_err());
}
