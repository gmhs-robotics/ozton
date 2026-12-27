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
            hi = hi.max(position(n) + Vec2::new(WIDTH, self.view.card_height(n)));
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
        let columns = p.layout_columns();
        let mut y = vec![0.; p.nodes.len() + 1];
        for (n, &column) in p.nodes.iter().zip(&columns) {
            y[column] -= (self.view.card_height(n) + 32.) * 0.5;
        }
        for (n, depth) in p.nodes.iter_mut().zip(columns) {
            n.xy = [depth as f32 * (WIDTH + 96.) / 1000., y[depth] / 1000.];
            y[depth] += self.view.card_height(n) + 32.;
        }
        self.fit()
    }
}
