use std::path::Path;

use super::*;

#[test]
fn selects_two_named_connectors_without_saving_an_empty_force_curve() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let mut bundle = RobotCadBundle::load_from_project(&root).unwrap();
    bundle.constraints.connectors = ["Frame Hook", "Pod Hook"]
        .into_iter()
        .zip(&bundle.constraints.bodies)
        .map(|(name, body)| CadConnector {
            id: name.to_owned(),
            name: name.to_owned(),
            owner: "Mount".into(),
            body_id: body.id.clone(),
            position_body_m: [0.0; 3],
        })
        .collect();
    let anchors = &bundle.constraints.connectors;
    let band = RubberBand {
        route: None,
        anchors: ["Frame Hook".into(), "Pod Hook".into()],
        spec: None,
        tension_curve: vec![TensionSample::default(); 2],
    };
    assert_eq!(
        anchor_label(anchors, &band.anchors[0]),
        "Frame Hook · Mount"
    );
    assert!(band.validate_curve().is_err());
    assert_eq!(validate(anchors, &band), band.validate_curve());
}
