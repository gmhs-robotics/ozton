//! Graph coordinates stay independent of window size and zoom.
use super::*;
mod interaction;
mod layout;
pub(crate) mod ports;
#[cfg(test)]
mod tests;
use glam::Vec2;
pub(crate) use ports::{Kind, Socket};
pub const WIDTH: f32 = 184.;
pub const ROW: f32 = 23.;
pub const OUTPUT: f32 = 66.;
pub fn position(n: &Node) -> Vec2 {
    Vec2::from(n.xy) * 1000.
}
pub fn height(n: &Node) -> f32 {
    OUTPUT + ROW * ports::inputs(n).len() as f32 + 17.
}
pub fn endpoint(n: &Node, port: Socket) -> Vec2 {
    position(n)
        + match port {
            Socket::Out => Vec2::new(WIDTH, OUTPUT),
            Socket::In(i) => Vec2::new(0., OUTPUT + ROW * (i + 1) as f32),
        }
}

#[derive(Clone)]
enum Drag {
    Pan(Vec2),
    Move(Vec2),
    Wire(String, Socket, Vec2),
}
pub struct View {
    pub bounds: gpui::Bounds<gpui::Pixels>,
    pub offset: Vec2,
    pub zoom: f32,
    pub menu: bool,
    pub fitted: bool,
    drag: Option<Drag>,
    pub hint: String,
}
impl Default for View {
    fn default() -> Self {
        Self {
            bounds: Default::default(),
            offset: Vec2::ZERO,
            zoom: 1.,
            menu: false,
            fitted: false,
            drag: None,
            hint: String::new(),
        }
    }
}
impl View {
    pub fn size(&self) -> Vec2 {
        Vec2::new(
            self.bounds.size.width.into(),
            self.bounds.size.height.into(),
        )
    }
    pub fn local(&self, pt: gpui::Point<gpui::Pixels>) -> Vec2 {
        let delta = pt - self.bounds.origin;
        Vec2::new(delta.x.into(), delta.y.into())
    }
    pub fn screen(&self, v: Vec2) -> Vec2 {
        v * self.zoom + self.offset
    }
    pub fn world(&self, v: Vec2) -> Vec2 {
        (v - self.offset) / self.zoom
    }
    pub fn zoom_at(&mut self, pt: Vec2, factor: f32) {
        let pivot = self.world(pt);
        self.zoom = (self.zoom * factor).clamp(0.08, 2.5);
        self.offset = pt - pivot * self.zoom;
    }
    pub fn wire(&self) -> Option<(&str, Socket, Vec2)> {
        if let Some(Drag::Wire(name, port, pos)) = &self.drag {
            Some((name, *port, *pos))
        } else {
            None
        }
    }
    pub fn stop_drag(&mut self) {
        self.drag = None
    }
    pub fn cancel(&mut self) {
        self.drag = None;
        self.menu = false;
    }
}
impl Editor {
    pub fn add(&mut self, label: &str, op: Op) {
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
        while p.nodes.iter().any(|other| {
            let delta = at - position(other);
            delta.x.abs() < WIDTH + 12.
                && delta.y < height(other) + 12.
                && delta.y > -height(&n) - 12.
        }) {
            at.y += height(&n) + 16.;
        }
        n.xy = (at / 1000.).to_array();
        if self.view.screen(at).y + height(&n) * self.view.zoom > self.view.size().y {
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
    pub(super) fn properties(&mut self, ui: &mut Form) {
        let sources = self
            .draft
            .profiles
            .iter()
            .filter(|(name, _)| **name != self.name)
            .flat_map(|(name, p)| {
                p.nodes
                    .iter()
                    .filter(|n| n.op.group_condition())
                    .map(move |n| (name.clone(), n.id.clone()))
            })
            .collect::<Vec<_>>();
        let Some(n) = self
            .draft
            .profiles
            .get_mut(&self.name)
            .and_then(|p| p.nodes.iter_mut().find(|n| n.id == self.selected))
        else {
            ui.weak("Select a node to edit its settings.");
            return;
        };
        ui.strong(&n.id);
        ui.scope(&n.id, |ui| {
            inspector::edit(
                ui,
                &mut n.op,
                self.field.as_ref().map(|(_, f)| f),
                &self.links,
                &sources,
            )
        });
        if ui.button("Remove node") {
            self.remove()
        }
    }
}
