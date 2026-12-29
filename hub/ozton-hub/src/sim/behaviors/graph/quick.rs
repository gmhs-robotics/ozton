use super::*;

impl Editor {
    pub fn starter(&mut self) {
        if self.name.is_empty() || !self.nodes().is_empty() {
            return;
        }
        let Some(node) = self.game.item_node() else {
            return;
        };
        let (zone, item) = (node.starter)(self.preview.west);
        self.view.cancel();
        self.preview.start = false;
        let Some(profile) = self.draft.profiles.get_mut(&self.name) else {
            return;
        };
        let mut add = |id: &str, op, inputs: &[&str]| {
            profile.nodes.push(Node {
                id: id.into(),
                op,
                inputs: inputs.iter().map(|s| (*s).into()).collect(),
                xy: [0.; 2],
            });
        };
        add(
            "Driver",
            Op::During {
                phase: Phase::Driver,
            },
            &[],
        );
        add(
            "Zone",
            Op::Region {
                zone: zone.into(),
                link: String::new(),
                inside: false,
            },
            &[],
        );
        add(
            "Stopped",
            Op::Stationary {
                mps: 0.01,
                deg_s: 2.,
            },
            &[],
        );
        add("Ready", Op::All, &["Driver", "Zone", "Stopped"]);
        add(
            "Stable",
            Op::Stable {
                seconds: 0.3,
                jitter_s: 0.,
            },
            &["Ready"],
        );
        add(node.label, Op::GameItem { item }, &[]);
        add(
            "Release",
            Op::Action {
                count: 1,
                interval_s: 1.,
                timeout_s: 2.,
                per_entry: true,
            },
            &["Stable", node.label],
        );
        self.selected = node.label.into();
        self.arrange();
        self.view.arrange_when_measured = true;
    }
}

#[test]
fn starter_builds_an_editable_driver_release_for_the_selected_wall() {
    use ozton_simulator::games::override_game::loaders::DropPlan;
    for (west, zone) in [(false, "load_east_north"), (true, "load_west_north")] {
        let mut editor = Editor::default();
        editor.new_tab(false);
        editor.preview.west = west;
        editor.starter();
        let nodes = editor.nodes();
        assert!(nodes
            .iter()
            .any(|n| matches!(&n.op, Op::Region { zone: z, .. } if z == zone)));
        assert!(nodes.iter().any(|n| matches!(&n.op, Op::GameItem { item }
            if item == &serde_json::json!(DropPlan::side_feed(west)))));
        editor.draft.validate().unwrap();
    }
}
