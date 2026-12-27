mod chain;
mod state;

use serde_json::json;

use super::*;
use crate::behavior::*;

fn library(nodes: serde_json::Value) -> Library {
    serde_json::from_value(json!({"version":1,"profiles":{"operator":{"phases":["autonomous","driver"],"nodes":nodes}},"routes":{"skills":["operator"]}})).unwrap()
}
fn feed() -> Library {
    library(json!([
    {"id":"feed","inputs":["stable","items"],"op":{"type":"action","count":100,"interval_s":0.1,"timeout_s":0.2}},
    {"id":"items","op":{"type":"sequence","items":[{"pin":"red"},{"cup":true}]}},
    {"id":"stable","inputs":["in"],"op":{"type":"stable","seconds":0.1}},
    {"id":"in","op":{"type":"region","zone":"load_west_north","inside":true}}
    ]))
}
fn run(r: &mut Runner, w: &mut PhysicsWorld, t: f64) -> Vec<Event> {
    w.sim_time_s = t;
    r.tick(w, &mut None);
    r.drain().collect()
}
#[test]
fn graph_validation_and_project_storage() {
    let dir = tempfile::tempdir().unwrap();
    let mut doc = feed();
    doc.save(dir.path(), &Library::default()).unwrap();
    assert_eq!(doc, Library::load(dir.path()).unwrap());
    assert!(doc.save(dir.path(), &Library::default()).is_err());
    let nodes = &mut doc.profiles.get_mut("operator").unwrap().nodes;
    nodes[0].inputs.swap(0, 1);
    assert!(doc.validate().is_err());
    let mut cyclic = feed();
    cyclic.profiles.get_mut("operator").unwrap().nodes[2].inputs = vec!["feed".into()];
    assert!(cyclic.validate().is_err());
    let example = Library::load(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a"),
    )
    .unwrap();
    assert!(example.profiles.contains_key("100 pins"));
}
#[test]
fn geometry_and_both_skills_phases_gate_release() {
    let doc = feed();
    for flags in [competition::AUTONOMOUS, competition::DRIVER] {
        let mut w = PhysicsWorld::new(robot(), "skills", (-1.53, 1.38, 0.), 5).unwrap();
        let mut r = Runner::new(&doc, "skills", 5, false).unwrap();
        let n = w.pieces.len();
        let mut op = doc.profiles["operator"].nodes[3].op.clone();
        assert!(!w.check_region(&op).unwrap());
        if let Op::Region { inside, .. } = &mut op {
            *inside = false
        }
        assert!(w.check_region(&op).unwrap());
        w.reset_pose(-1.62, 1.36, 0.);
        w.set_competition(flags, None);
        run(&mut r, &mut w, 0.);
        run(&mut r, &mut w, 0.09);
        assert_eq!(w.pieces.len(), n);
        let e = run(&mut r, &mut w, 0.1);
        assert_eq!(w.pieces.len(), n + 1, "{e:?}");
        w.set_competition(competition::DISABLED, None);
        run(&mut r, &mut w, 0.2);
        assert_eq!(w.pieces.len(), n + 1);
    }
}
#[test]
fn stress_preserves_physical_checks_and_regulation_stock() {
    let mut w = PhysicsWorld::new(robot(), "skills", (0., 0., 0.), 5).unwrap();
    let pin = json!({"pin":"red"});
    assert!(w.behavior_action(&pin, None, true).is_err());
    w.set_competition(competition::DRIVER, None);
    assert!(w.behavior_action(&pin, Some([0., 0., -0.5]), true).is_err());
    w.behavior_action(&pin, None, true).unwrap();
    assert!(w.behavior_action(&pin, None, true).is_err());
    let c = details(&w.evaluate_score(false).unwrap())
        .loaders
        .unwrap()
        .controls
        .unwrap();
    assert!(c.pins.contains(&(loaders::Pin::Red, 3)));
}
#[test]
fn blocked_back_release_cannot_escape_a_closed_gate() {
    let mut w = PhysicsWorld::new(robot(), "skills", (0., 0., 0.), 5).unwrap();
    w.set_competition(competition::DRIVER, None);
    let n = w.pieces.len();
    assert!(
        w.behavior_action(&json!({"pin":"red","entry":"back"}), None, false)
            .is_err()
    );
    for _ in 0..65 {
        w.step(0.01, false)
    }
    assert_eq!(w.pieces.len(), n);
}
#[test]
fn assert_timeout_and_no_route_assignment() {
    let doc = library(json!([
    {"id":"arrival","op":{"type":"near","point_m":[1.,1.],"radius_m":0.1}},
    {"id":"deadline","inputs":["arrival"],"op":{"type":"assert","timeout_s":0.3,"message":"miss"}}
    ]));
    let mut w = PhysicsWorld::new(robot(), "skills", (0., 0., 0.), 5).unwrap();
    w.set_competition(competition::AUTONOMOUS, None);
    for route in ["other", "skills"] {
        let mut r = Runner::new(&doc, route, 5, false).unwrap();
        let mut report = Report::default();
        for time in [0., 0.29, 0.3, 0.4] {
            for event in run(&mut r, &mut w, time) {
                report.push(event)
            }
        }
        assert_eq!(report.failures.len(), usize::from(route == "skills"));
        assert!(report.pending.is_empty());
    }
}
#[test]
fn ballistic_points_fit_one_initial_velocity() {
    let v = [0.1, -0.2, 0.3];
    let samples = [0.02, 0.1, 0.15].map(|t| Point {
        time_s: t,
        offset_m: trajectory(v, t),
    });
    for (a, b) in fit(&samples).unwrap().into_iter().zip(v) {
        assert!((a - b).abs() < 1e-10)
    }
    assert!(fit(&[]).is_err());
}

#[test]
fn captured_parts_must_remain_in_the_box_for_the_full_dwell() {
    let doc = library(json!([
    {"id":"start","op":{"type":"elapsed","seconds":0}},
    {"id":"items","op":{"type":"sequence","items":[{"pin":"red","cup":true}]}},
    {"id":"drop","inputs":["start","items"],"op":{"type":"action","count":1,"interval_s":1,"timeout_s":0}},
    {"id":"catch","inputs":["drop"],"op":{"type":"capture","center_m":[0,0,0],"half_m":[2,2,2],"dwell_s":0.1}},
    {"id":"check","inputs":["drop","catch"],"op":{"type":"assert","timeout_s":0.5,"message":"miss"}}
    ]));
    let mut w = PhysicsWorld::new(robot(), "skills", (0., 0., 0.), 5).unwrap();
    w.set_competition(competition::DRIVER, None);
    let n = w.pieces.len();
    let mut r = Runner::new(&doc, "skills", 5, false).unwrap();
    run(&mut r, &mut w, 0.);
    assert_eq!(w.pieces.len(), n + 2);
    let x = w.pieces[n].pos_m[0];
    w.pieces[n].pos_m[0] = 5.;
    run(&mut r, &mut w, 0.05);
    w.pieces[n].pos_m[0] = x;
    for t in [0.1, 0.15] {
        assert!(!run(&mut r, &mut w, t).iter().any(|e| e.kind == "capture"))
    }
    let events = run(&mut r, &mut w, 0.2);
    assert!(events.iter().any(|e| e.kind == "capture"));
    assert!(events.iter().any(|e| e.kind == "passed"));
}

#[test]
fn live_draft_update_keeps_the_phase_clock_and_unchanged_profiles() {
    let mut draft = library(json!([
        {"id":"Timer","op":{"type":"elapsed","seconds":3.0}}
    ]));
    let unchanged = library(json!([
        {"id":"Already active","op":{"type":"elapsed","seconds":0.0}}
    ]));
    draft
        .profiles
        .insert("Unchanged".into(), unchanged.profiles["operator"].clone());
    draft
        .routes
        .get_mut("skills")
        .unwrap()
        .push("Unchanged".into());

    let mut world = PhysicsWorld::new(robot(), "skills", (0., 0., 0.), 5).unwrap();
    world.set_competition(competition::DRIVER, None);
    let mut runner = Runner::new(&draft, "skills", 5, false).unwrap();
    assert!(
        run(&mut runner, &mut world, 1.)
            .iter()
            .any(|event| event.node == "Already active" && event.kind == "on")
    );
    assert!(run(&mut runner, &mut world, 1.8).is_empty());

    draft.profiles.get_mut("operator").unwrap().nodes[0].op = Op::Elapsed { seconds: 0.5 };
    runner.replace(Runner::new(&draft, "skills", 5, false).unwrap(), 1.8);
    let events = run(&mut runner, &mut world, 1.8);
    assert_eq!(events.len(), 1);
    assert_eq!(events[0].node, "Timer");
    assert_eq!(events[0].kind, "on");
}
