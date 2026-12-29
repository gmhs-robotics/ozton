use super::*;
use crate::app::tasks::Loaded;

fn replay(field: &mut Workspace) -> u64 {
    field.add(Source::Replay {
        run: Arc::new(Loaded::placeholder("test run #1.log".into())),
        index: 0,
        loader: None,
    })
}

#[test]
fn selecting_tabs_and_rotating_the_split_preserves_each_group() {
    let mut field = Workspace::default();
    let a = replay(&mut field);
    let b = replay(&mut field);
    let c = replay(&mut field);
    field.set_split(Some(b), SplitMode::SplitRight);
    assert_eq!(field.visible(), [c, b]);
    let d = replay(&mut field);
    assert_eq!(field.visible(), [c, d]);
    field.focus(a);
    field.focus(b);
    field.set_split(None, SplitMode::SplitBelow);
    assert_eq!(field.visible(), [a, b]);
    field.close(a);
    assert_eq!(field.visible(), [c, b]);
    field.close(b);
    assert_eq!(field.visible(), [c, d]);
    field.close(d);
    assert_eq!(field.visible(), [c]);
    assert_eq!(field.split_mode(), SplitMode::Single);
}

#[test]
fn detached_tabs_cannot_replace_the_main_selection() {
    let mut field = Workspace::default();
    let a = replay(&mut field);
    let b = replay(&mut field);
    field.set_split(Some(b), SplitMode::SplitBelow);
    field.set_detached(b, true);
    field.focus(b);
    assert_eq!(field.active, Some(a));
    assert_eq!(field.last_replay, Some(a));
    assert_eq!(field.visible(), [a]);
    assert_eq!(field.attached().count(), 1);
    field.set_detached(a, true);
    assert!(field.visible().is_empty());
    assert!(field.active.is_none());
    field.set_detached(b, false);
    field.close(a);
    assert_eq!(field.visible(), [b]);
    assert_eq!(field.active, Some(b));
}

#[test]
fn splitting_a_lone_replay_keeps_its_position_and_shares_the_recording() {
    let mut field = Workspace::default();
    let a = replay(&mut field);
    field.tab_mut(a).unwrap().replay.seek(4.5);
    field.set_split(Some(a), SplitMode::SplitBelow);
    let b = field.active.unwrap();
    assert_eq!(field.split_mode(), SplitMode::SplitBelow);
    assert_eq!(field.visible(), [a, b]);
    assert_eq!(field.tabs[1].replay.t, 4.5);
    let run = |id| match &field.tabs.iter().find(|tab| tab.id == id).unwrap().source {
        Source::Replay { run, .. } => Arc::clone(run),
        _ => unreachable!(),
    };
    assert!(Arc::ptr_eq(&run(a), &run(b)));
    let c = field.new_view_of(b).unwrap();
    assert_eq!(field.visible(), [c, b]);
    field.set_split(Some(a), SplitMode::Single);
    assert_eq!(field.visible(), [a]);
    assert_eq!(field.attached().count(), 3);
}

#[test]
fn detached_controller_selection_does_not_change_the_main_pane() {
    let mut field = Workspace::default();
    let main = replay(&mut field);
    let sim = field.add(Source::Simulation(Default::default()));
    field.set_detached(sim, true);
    field.select_simulation(sim);
    assert_eq!(field.input_target(), Some(sim));
    assert_eq!(field.visible(), [main]);
    field.focus(main);
    assert_eq!(field.input_target(), Some(main));
}
