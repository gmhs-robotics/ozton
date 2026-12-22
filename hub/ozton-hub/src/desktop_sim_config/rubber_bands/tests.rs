use std::path::Path;

use super::*;

// Exercise the rendered controls with pointer events, without a desktop window or Onshape login.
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
    let ctx = eg::Context::default();
    let mut editor = Editor::default();
    let mut frame = |events| {
        ctx.run(
            eg::RawInput {
                screen_rect: Some(eg::Rect::from_min_size(
                    eg::Pos2::ZERO,
                    eg::vec2(860.0, 680.0),
                )),
                events,
                ..Default::default()
            },
            |ctx| {
                eg::CentralPanel::default().show(ctx, |ui| {
                    editor.show(ui, &mut bundle, Palette::from_ui(ui));
                });
            },
        )
    };
    let mut click = |label: &str| {
        let output = frame(Vec::new());
        let pos = output
            .shapes
            .iter()
            .find_map(|shape| match &shape.shape {
                eg::Shape::Text(text) if text.galley.text() == label => {
                    Some(text.visual_bounding_rect().center())
                }
                _ => None,
            })
            .unwrap_or_else(|| panic!("missing control {label}"));
        let button = |pressed| eg::Event::PointerButton {
            pos,
            button: eg::PointerButton::Primary,
            pressed,
            modifiers: eg::Modifiers::NONE,
        };
        frame(vec![eg::Event::PointerMoved(pos), button(true)]);
        frame(vec![button(false)]);
    };

    click("Rubber bands");
    click("Add rubber band");
    // Both drop-downs start with this label. The first rendered one is the first anchor.
    click("Choose a mate connector");
    click("Frame Hook · Mount");
    click("Choose a mate connector");
    click("Pod Hook · Mount");
    click("Keep band");

    let (_, band) = editor.draft.as_ref().expect("open rubber band draft");
    assert_eq!(band.anchors, ["Frame Hook", "Pod Hook"]);
    assert!(band.validate_curve().is_err());
    assert!(bundle.overrides.components.rubber_bands.is_empty());
}
