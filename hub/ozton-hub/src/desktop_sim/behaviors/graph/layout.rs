use super::*;
impl Editor {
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
        self.view.fitted = true;
    }
    pub fn arrange(&mut self) {
        let Some(p) = self.draft.profiles.get_mut(&self.name) else {
            return;
        };
        let mut depths = std::collections::HashMap::new();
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
                    depths.insert(n.id.clone(), depth);
                }
            }
            if before == depths.len() {
                break;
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
