use super::*;

fn editor() -> Editor {
    let mut editor = Editor {
        name: "Demo".into(),
        ..Editor::default()
    };
    editor
        .draft
        .profiles
        .insert(editor.name.clone(), Profile { nodes: vec![] });
    editor.view.bounds.size = gpui::size(gpui::px(800.), gpui::px(580.));
    editor
}

#[test]
fn resizing_refits_until_manual_navigation() {
    let mut e = editor();
    e.add("Start", Op::Elapsed { seconds: 0. });
    e.fit();
    let wide = e.view.bounds;
    let fitted = e.view.zoom;
    let mut narrow = wide;
    narrow.size.width = gpui::px(180.);
    assert!(e.set_canvas_bounds(narrow));
    assert!(e.view.zoom < fitted);
    e.view.zoom_at(Vec2::splat(15.), 1.5);
    let zoom = e.view.zoom;
    let focus = e.view.world(e.view.size() * 0.5);
    e.set_canvas_bounds(wide);
    assert_eq!(zoom, e.view.zoom);
    assert!(focus.abs_diff_eq(e.view.world(e.view.size() * 0.5), 0.001));
    e.fit();
    assert_eq!(fitted, e.view.zoom);
}

#[test]
fn drag_rewire_disconnect_and_reject_cycles() {
    let mut e = editor();
    e.add("Start", Op::Elapsed { seconds: 0. });
    e.add("Invert", Op::Not);
    e.add("Edge", Op::Edge);
    e.arrange();
    let port = |i: usize, s| e.view.screen(endpoint(&e.nodes()[i], s));
    let start = port(0, Socket::Out);
    let input = port(1, Socket::In(0));
    let out = port(1, Socket::Out);
    let edge = port(2, Socket::In(0));
    let back = port(2, Socket::Out);
    for (a, b) in [(input, start), (start, edge), (out, edge), (back, input)] {
        e.down(a, false, false);
        assert!(e.motion(b));
        e.release(b);
        assert!(e.view.wire().is_none());
    }
    assert!(e.view.hint.contains("cycle"));
    assert_eq!(e.nodes()[1].inputs, ["Start 1"]);
    assert_eq!(e.nodes()[2].inputs, ["Invert 1"]);
    e.draft.validate().unwrap();
    e.down(input, false, true);
    assert_eq!(e.nodes()[1].inputs, ["Start 1"]);
    e.unlink();
    assert!(e.nodes()[1].inputs.is_empty());
    e.selected = "Invert 1".into();
    e.remove();
    assert!(e.nodes()[1].inputs.is_empty());
}

#[test]
fn zoom_and_drag_use_canvas_coordinates_and_persist() {
    let dir = tempfile::tempdir().unwrap();
    let mut e = editor();
    e.root = Some(dir.path().to_owned());
    e.add("Start", Op::Elapsed { seconds: 0. });
    e.checkpoint();
    let start = position(&e.nodes()[0]);
    let cursor = e.view.screen(start + Vec2::splat(15.));
    e.view.zoom_at(cursor, 1.5);
    assert!(e
        .view
        .world(cursor)
        .abs_diff_eq(start + Vec2::splat(15.), 0.001));
    e.down(cursor, false, false);
    let end = cursor + Vec2::new(75., -45.);
    e.motion((cursor + end) * 0.5);
    e.checkpoint();
    e.motion(end);
    e.release(end);
    e.undo();
    assert_eq!(position(&e.nodes()[0]), start);
    e.redo();
    assert!(position(&e.nodes()[0]).abs_diff_eq(start + Vec2::new(50., -30.), 0.001));
    e.assign("Demo", "Skills");
    e.save().unwrap();
    assert!(!e.dirty(), "{}", e.notice);
    let saved = Library::load(dir.path()).unwrap();
    assert_eq!(saved.profiles["Demo"].nodes[0].xy, e.nodes()[0].xy);
    assert_eq!(saved.assigned("Skills"), ["Demo"]);
    e.selected = e.nodes()[0].id.clone();
    e.duplicate();
    e.undo();
    assert!(!e.dirty());
    e.redo();
    assert_eq!(e.nodes().len(), 2);
    e.remove();
    e.undo();
    assert_eq!(e.nodes().len(), 2);
    e.undo();
    assert!(!e.dirty());
    e.down(Vec2::ZERO, false, false);
    e.motion(Vec2::splat(60.));
    e.release(Vec2::splat(60.));
    assert!(!e.dirty());
}

#[test]
fn optional_and_required_inputs_keep_their_roles() {
    let mut e = editor();
    for (label, op) in palette(Default::default(), false) {
        if matches!(
            label,
            "Elapsed" | "Assert" | "Release" | "Curve" | "Sequence"
        ) {
            e.add(label, op);
        }
    }
    let nodes = &mut e.draft.profiles.get_mut("Demo").unwrap().nodes;
    let connect = ports::connect;
    assert!(connect(nodes, "Sequence 1", "Release 1", 0).is_err());
    connect(nodes, "Curve 1", "Release 1", 2).unwrap();
    connect(nodes, "Sequence 1", "Release 1", 1).unwrap();
    connect(nodes, "Elapsed 1", "Release 1", 0).unwrap();
    let release = nodes.iter_mut().find(|n| n.id == "Release 1").unwrap();
    ports::disconnect(release, 1);
    assert_eq!(release.inputs, ["Elapsed 1", "", "Curve 1"]);
    ports::disconnect(release, 2);
    assert_eq!(release.inputs, ["Elapsed 1"]);
    connect(nodes, "Elapsed 1", "Assert 1", 1).unwrap();
    let check = nodes.iter().find(|n| n.id == "Assert 1").unwrap();
    assert_eq!(ports::socket_index(check, 0), 1);
    connect(nodes, "Release 1", "Assert 1", 0).unwrap();
    let check = nodes.iter_mut().find(|n| n.id == "Assert 1").unwrap();
    assert_eq!(check.inputs, ["Release 1", "Elapsed 1"]);
    ports::disconnect(check, 0);
    assert_eq!(check.inputs, ["Elapsed 1"]);
    assert_eq!(ports::socket_index(check, 0), 1);
}

#[test]
fn deleting_a_source_with_unfilled_earlier_inputs() {
    let mut e = editor();
    e.add("Switch", Op::Branch);
    e.add("Start", Op::Elapsed { seconds: 0. });
    let nodes = &mut e.draft.profiles.get_mut("Demo").unwrap().nodes;
    ports::connect(nodes, "Start 1", "Switch 1", 2).unwrap();
    e.remove();
    assert!(e.nodes()[0].inputs.is_empty());
}

#[test]
fn starter_is_a_valid_connected_graph() {
    let mut e = editor();
    e.starter();
    e.draft.validate().unwrap();
    let descriptor = e.game.item_node().unwrap();
    let items = (descriptor.starter)(e.preview.west);
    let nodes = e.nodes();
    assert_eq!(nodes.len(), items.len() + 2);
    for (i, expected) in items.iter().enumerate() {
        assert!(matches!(&nodes[i+1].op,Op::GameItem{item} if item==expected));
        if i > 0 {
            assert_eq!(nodes[i + 1].inputs, [nodes[i].id.as_str()]);
        }
    }
    assert_eq!(nodes[0].xy[0], nodes[2].xy[0]);
    assert_eq!(
        nodes.last().unwrap().inputs,
        [nodes[0].id.as_str(), nodes[items.len()].id.as_str()]
    );
}

#[test]
fn add_at_cursor_and_link_items_after_zoom() {
    let mut e = editor();
    let at = Vec2::new(120., 85.);
    e.view.zoom_at(Vec2::splat(50.), 1.5);
    e.view.open_menu(at);
    let node = e.game.item_node().unwrap();
    let mut expected = (node.default_item)(true);
    let item = Op::GameItem {
        item: expected.clone(),
    };
    e.add(node.label, item.clone());
    assert!(e
        .view
        .screen(position(&e.nodes()[0]) + Vec2::new(20., 14.))
        .abs_diff_eq(at, 0.001));
    let first = e.nodes()[0].id.clone();
    for &action in node.adjustments.iter().take(2) {
        e.quick(&first, Adjustment::Game(action));
        (node.adjust)(&mut expected, action);
    }
    assert!(matches!(&e.nodes()[0].op,Op::GameItem{item} if *item==expected));
    e.add(node.label, item);
    let second = e.nodes()[1].id.clone();
    let nodes = &mut e.draft.profiles.get_mut("Demo").unwrap().nodes;
    ports::connect(nodes, &first, &second, 0).unwrap();
    assert!(ports::connect(nodes, &second, &first, 0).is_err());
    e.draft.validate().unwrap();
}
