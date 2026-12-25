use super::*;

#[test]
fn connected_stacks_release_in_order_once_in_the_selected_phase() {
    let doc = library(json!([
        {"id":"release","inputs":["driver","second"],"op":{"type":"action","count":0,"interval_s":0.1,"timeout_s":0}},
        {"id":"second","inputs":["first"],"op":{"type":"stack","item":{"pin":"blue","loader":"south"}}},
        {"id":"driver","op":{"type":"during","phase":"driver"}},
        {"id":"first","op":{"type":"stack","item":{"pin":"red","cup":true,"pin_below":true,"color_up":true}}}
    ]));
    let mut w = PhysicsWorld::new(robot(), "skills", (0., 0., 0.), 5).unwrap();
    let mut r = Runner::new(&doc, "skills", 5, false).unwrap();
    let n = w.pieces.len();
    w.set_competition(competition::AUTONOMOUS, None);
    run(&mut r, &mut w, 0.);
    assert_eq!(w.pieces.len(), n);
    w.set_competition(competition::DRIVER, None);
    let events = run(&mut r, &mut w, 1.);
    assert_eq!(w.pieces.len(), n + 2, "{events:?}");
    assert!(w.pieces[n].pos_m[1] > 0.);
    run(&mut r, &mut w, 1.09);
    assert_eq!(w.pieces.len(), n + 2);
    let events = run(&mut r, &mut w, 1.1);
    assert_eq!(w.pieces.len(), n + 3, "{events:?}");
    assert!(w.pieces[n + 2].pos_m[1] < 0.);
    assert!(!run(&mut r, &mut w, 1.2).iter().any(|e| e.kind == "release"));
}

#[test]
fn legacy_single_phase_profiles_round_trip_as_explicit_conditions() {
    let mut json = serde_json::to_value(library(json!([
        {"id":"Phase 1","op":{"type":"elapsed","seconds":0}},
        {"id":"stop","inputs":["Phase 1"],"op":{"type":"fail","message":"driver only"}}
    ])))
    .unwrap();
    json["profiles"]["operator"]["phases"] = json!(["driver"]);
    let doc: Library = serde_json::from_value(json).unwrap();
    doc.validate().unwrap();
    let saved = serde_json::to_value(&doc).unwrap();
    assert!(saved["profiles"]["operator"].get("phases").is_none());
    assert_eq!(doc, serde_json::from_value(saved).unwrap());
    let mut w = PhysicsWorld::new(robot(), "skills", (0., 0., 0.), 5).unwrap();
    let mut r = Runner::new(&doc, "skills", 5, false).unwrap();
    w.set_competition(competition::AUTONOMOUS, None);
    run(&mut r, &mut w, 0.);
    w.set_competition(competition::DRIVER, None);
    let mut report = Report::default();
    for event in run(&mut r, &mut w, 1.) {
        report.push(event)
    }
    assert_eq!(report.failures.len(), 1);
}
