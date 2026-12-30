use super::*;
use crate::workspaces::field::Telemetry;

#[test]
fn attach_is_explicit_and_does_not_stretch_or_extrapolate_history() {
    let mut sessions = Sessions::default();
    sessions.insert(1);
    sessions.insert(2);
    assert_ne!(sessions.inputs[&1].session, sessions.inputs[&2].session);
    sessions.join(1, 2);
    let other = sessions.inputs[&2];
    assert_eq!(sessions.inputs[&1].session, other.session);
    assert_ne!(sessions.inputs[&1].entity, other.entity);
    assert!(other.clock.is_none());
    let map = anchor(500_000, 2_000_000);
    let history = crate::log::Session {
        duration: 1.,
        ..Default::default()
    };
    assert_eq!(alignment::in_range(map, 1_499_999, &history), None);
    assert_eq!(alignment::in_range(map, 2_000_000, &history), Some(0.5));
    assert_eq!(alignment::in_range(map, 2_500_001, &history), None);
    sessions.remove(1);
    assert!(sessions.inputs[&2].clock.is_some());
}

#[test]
fn split_moves_the_only_adapter_without_sharing_the_cursor() {
    let mut field = Workspace::default();
    let first = field.add(Source::Usb(Default::default()));
    let history = Arc::new(crate::log::Session {
        duration: 5.,
        ..Default::default()
    });
    field.tab_mut(first).unwrap().data = Some(Data::Telemetry(Telemetry::camera(history.clone())));
    let second = field.new_view_of(first).unwrap();
    field.tab_mut(second).unwrap().replay.seek(2.);
    field.update_views(0.);
    assert_eq!(field.sessions.inputs.len(), 1);
    assert!(Arc::ptr_eq(
        &field.tab_mut(second).unwrap().history().unwrap(),
        &history
    ));
    assert!(field.tab_mut(first).unwrap().replay.follow_live);
    field.close(first);
    let tab = field.tab_mut(second).unwrap();
    assert_eq!(tab.replay.t, 2.);
    assert!(matches!(tab.source, Source::Usb(_)));
    field.keep_running(second);
    assert!(field.visible().is_empty());
    field.focus(second);
    assert_eq!(field.visible(), [second]);
    field.close(second);
    assert!(field.sessions.inputs.is_empty());
}

#[test]
fn registered_layouts_are_required_to_agree() {
    use crate::scene::FieldLayout;
    let mut field = Workspace::default();
    for layout in [FieldLayout::Match, FieldLayout::Skills] {
        let view = field.attach(Source::Simulation(Default::default()));
        let mut telemetry = Telemetry::default();
        telemetry.layout = Some(layout);
        field.tab_mut(view).unwrap().data = Some(Data::Telemetry(telemetry));
    }
    assert!(!field.tabs[0].compatible(&field.tabs[1]));
    assert!(field.tabs[0].simulated());
    field.begin_live();
    let id = field.attach(Source::Usb(Default::default()));
    assert_ne!(
        field.sessions.inputs[&id].session,
        field.sessions.inputs[&1].session
    );
}
