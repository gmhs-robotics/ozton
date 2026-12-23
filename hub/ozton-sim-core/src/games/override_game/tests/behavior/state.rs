use super::*;

#[test]
fn groups_import_only_conditions_and_restart_timers_each_phase() {
    let mut doc = library(json!([
    {"id":"ready","op":{"type":"group","profile":"common","output":"stable"}}
    ]));
    doc.profiles
        .insert("common".into(), feed().profiles.remove("operator").unwrap());
    let mut w = PhysicsWorld::new(robot(), "skills", (-1.62, 1.36, 0.), 5).unwrap();
    let mut r = Runner::new(&doc, "skills", 5, false).unwrap();
    let n = w.pieces.len();
    for (t, phase) in [(0., competition::AUTONOMOUS), (1., competition::DRIVER)] {
        w.set_competition(phase, None);
        let ready = |e: &Event| e.node == "ready" && e.kind == "on";
        assert!(!run(&mut r, &mut w, t).iter().any(ready));
        assert!(run(&mut r, &mut w, t + 0.1).iter().any(ready));
        assert_eq!(w.pieces.len(), n);
    }
    doc.profiles.get_mut("operator").unwrap().nodes[0].op = Op::Group {
        profile: "common".into(),
        output: "feed".into(),
    };
    assert!(doc.validate().is_err());
}

#[test]
fn reentry_during_cooldown_fires_once_if_still_in_zone() {
    let doc = library(json!([
        {"id":"in","op":{"type":"near","point_m":[0,0],"radius_m":0.1}},
        {"id":"items","op":{"type":"sequence","items":[{"pin":"red"},{"pin":"red","loader":"south"}]}},
        {"id":"feed","inputs":["in","items"],"op":{"type":"action","count":3,"interval_s":1,"timeout_s":0,"per_entry":true}}
    ]));
    let mut w = PhysicsWorld::new(robot(), "skills", (0., 0., 0.), 5).unwrap();
    w.set_competition(competition::DRIVER, None);
    let mut r = Runner::new(&doc, "skills", 5, false).unwrap();
    for (t, x, expected) in [
        (0., 0., true),
        (0.1, 0.3, false),
        (0.2, 0., false),
        (1., 0., true),
        (2., 0., false),
    ] {
        w.chassis.x_m = x;
        let events = run(&mut r, &mut w, t);
        assert!(!events.iter().any(|e| e.kind == "failure"), "{events:?}");
        assert_eq!(events.iter().any(|e| e.kind == "release"), expected);
    }
}

#[test]
fn partner_output_is_exclusive_and_driver_only() {
    let mut doc = library(json!([
        {"id":"start","op":{"type":"elapsed","seconds":0.1}},
        {"id":"pad","inputs":["start"],"op":{"type":"partner","axes":[0,75,0,0],"buttons":1}}
    ]));
    assert!(doc.validate().is_err());
    doc.profiles.get_mut("operator").unwrap().phases = vec![crate::field::judging::Phase::Driver];
    let mut w = PhysicsWorld::new(robot(), "skills", (0., 0., 0.), 5).unwrap();
    let mut r = Runner::new(&doc, "skills", 5, false).unwrap();
    let mut pad = None;
    w.set_competition(competition::DRIVER, None);
    r.tick(&mut w, &mut pad);
    assert_eq!(pad.unwrap().buttons, 0);
    w.sim_time_s = 0.1;
    r.tick(&mut w, &mut pad);
    assert_eq!(pad.unwrap().left_y, 75);
    assert_eq!(pad.unwrap().buttons, 1);
    w.set_competition(competition::AUTONOMOUS, None);
    r.tick(&mut w, &mut pad);
    assert!(pad.is_none());
    doc.profiles
        .insert("second".into(), doc.profiles["operator"].clone());
    doc.routes.get_mut("skills").unwrap().push("second".into());
    assert!(doc.validate().is_err());
}
