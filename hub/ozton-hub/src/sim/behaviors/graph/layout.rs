use super::*;
impl Editor {
    /// Keep fitted profiles in frame. After manual navigation preserve the world point at center.
    pub fn set_canvas_bounds(&mut self, bounds: gpui::Bounds<gpui::Pixels>) -> bool {
        let old = self.view.size();
        self.view.bounds = bounds;
        let size = self.view.size();
        if size == old {
            return false;
        }
        if self.view.auto_fit {
            self.fit();
        } else {
            self.view.offset += (size - old) * 0.5;
        }
        true
    }

    pub fn fit(&mut self) {
        let mut lo = Vec2::splat(f32::INFINITY);
        let mut hi = -lo;
        for n in self.nodes() {
            lo = lo.min(position(n));
            hi = hi.max(position(n) + Vec2::new(WIDTH, height(n)));
        }
        let size = self.view.size();
        if size.min_element() <= 0. {
            return;
        }
        if self.nodes().is_empty() {
            self.view.zoom = 1.;
            self.view.offset = size * 0.5;
        } else {
            self.view.zoom = ((size - Vec2::splat(64.)) / (hi - lo))
                .min_element()
                .clamp(0.08, 1.1);
            self.view.offset = (size - (lo + hi) * self.view.zoom) * 0.5;
        }
        self.view.auto_fit = true;
    }
    pub fn arrange(&mut self) {
        let Some(p) = self.draft.profiles.get_mut(&self.name) else {
            return;
        };
        let mut depths = std::collections::HashMap::new();
        let mut order = Vec::new();
        for _ in 0..p.nodes.len() {
            let before = depths.len();
            for n in &p.nodes {
                if depths.contains_key(&n.id) {
                    continue;
                }
                let mut depth = 0usize;
                if n.inputs.iter().filter(|id| !id.is_empty()).all(|id| {
                    depths.get(id).is_some_and(|d: &usize| {
                        depth = depth.max(d + 1);
                        true
                    })
                }) {
                    order.push(n);
                    depths.insert(n.id.clone(), depth);
                }
            }
            if before == depths.len() {
                break;
            }
        }
        // Keep short branches beside their first consumer so a wire does not
        // disappear behind a longer branch (e.g. Phase beside the last item).
        let mut next = std::collections::HashMap::new();
        for n in order.into_iter().rev() {
            let depth = next.get(&n.id).copied().unwrap_or(depths[&n.id]);
            depths.insert(n.id.clone(), depth);
            for input in n.inputs.iter().filter(|id| !id.is_empty()) {
                next.entry(input)
                    .and_modify(|d: &mut usize| *d = (*d).min(depth - 1))
                    .or_insert(depth - 1);
            }
        }
        let mut y = vec![0.; p.nodes.len() + 1];
        for n in &p.nodes {
            y[*depths.get(&n.id).unwrap_or(&0)] -= (height(n) + 32.) * 0.5
        }
        for n in &mut p.nodes {
            let depth = *depths.get(&n.id).unwrap_or(&0);
            n.xy = [depth as f32 * (WIDTH + 96.) / 1000., y[depth] / 1000.];
            y[depth] += height(n) + 32.;
        }
        self.fit()
    }
}
