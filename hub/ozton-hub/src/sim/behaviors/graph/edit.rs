use super::*;

impl Editor {
    pub fn add(&mut self, label: &str, op: Op) {
        self.preview.start = false;
        let anchor = self.view.menu.map(|m| m.at);
        self.view.cancel();
        let Some(p) = self.draft.profiles.get_mut(&self.name) else {
            return;
        };
        let id = (1..)
            .map(|i| format!("{label} {i}"))
            .find(|s| !p.nodes.iter().any(|n| n.id == *s))
            .unwrap();
        let mut n = Node {
            id: id.clone(),
            xy: [0.; 2],
            inputs: vec![],
            op,
        };
        let center = self.view.size() * 0.5;
        let mut at = self.view.world(center) - Vec2::new(WIDTH, height(&n)) * 0.5;
        if let Some(pt) = anchor {
            at = self.view.world(pt) - Vec2::new(20., 14.);
        }
        while anchor.is_none()
            && p.nodes.iter().any(|other| {
                let delta = at - position(other);
                delta.x.abs() < WIDTH + 12.
                    && delta.y < self.view.card_height(other) + 12.
                    && delta.y > -height(&n) - 12.
            })
        {
            at.y += height(&n) + 16.;
        }
        n.xy = (at / 1000.).to_array();
        if anchor.is_none()
            && self.view.screen(at).y + height(&n) * self.view.zoom > self.view.size().y
        {
            self.view.auto_fit = false;
            self.view.offset = center - (at + Vec2::new(WIDTH, height(&n)) * 0.5) * self.view.zoom;
        }
        self.selected = id;
        p.nodes.push(n);
    }
    pub fn remove(&mut self) {
        if self.selected.is_empty() {
            return;
        }
        let Some(p) = self.draft.profiles.get_mut(&self.name) else {
            return;
        };
        p.nodes.retain(|n| n.id != self.selected);
        for n in &mut p.nodes {
            while let Some(i) = n.inputs.iter().rposition(|id| *id == self.selected) {
                ports::disconnect(n, i)
            }
        }
        self.selected.clear();
        self.view.cancel();
    }
}
