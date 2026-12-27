use super::*;

impl Editor {
    pub fn starter(&mut self) {
        if self.name.is_empty() || !self.nodes().is_empty() {
            return;
        }
        let Some(node) = self.game.item_node() else {
            return;
        };
        let items = (node.starter)(self.preview.west);
        if items.is_empty() {
            return;
        }
        self.view.cancel();
        self.add(
            "Phase",
            Op::During {
                phase: Phase::Driver,
            },
        );
        for item in items {
            self.add(node.label, Op::GameItem { item });
        }
        self.add(
            "Release",
            Op::Action {
                count: 0,
                interval_s: 1.,
                timeout_s: 2.,
                per_entry: false,
            },
        );
        let nodes = &mut self.draft.profiles.get_mut(&self.name).unwrap().nodes;
        let end = nodes.len() - 1;
        for i in 2..end {
            nodes[i].inputs = vec![nodes[i - 1].id.clone()];
        }
        nodes[end].inputs = vec![nodes[0].id.clone(), nodes[end - 1].id.clone()];
        self.selected = nodes[1].id.clone();
        self.arrange();
        self.view.arrange_when_measured = true;
    }
}
