//! Graph coordinates stay independent of window size and zoom.
use super::*;
mod edit;
mod interaction;
mod layout;
mod quick;
pub use quick::controls;
#[cfg(test)]
use quick::Adjustment;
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
    OUTPUT
        + ROW * ports::inputs(n).len() as f32
        + 17.
        + if !matches!(
            n.op,
            Op::GameItem { .. }
                | Op::During { .. }
                | Op::Action { .. }
                | Op::Elapsed { .. }
                | Op::Near { .. }
        ) {
            0.
        } else {
            30.
        }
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
#[derive(Clone, Copy)]
pub struct Menu {
    pub at: Vec2,
    pub context: bool,
    pub tab: bool,
    pub socket: Option<Socket>,
    pub category: Option<&'static str>,
}
pub struct View {
    pub bounds: gpui::Bounds<gpui::Pixels>,
    pub offset: Vec2,
    pub zoom: f32,
    pub menu: Option<Menu>,
    auto_fit: bool,
    drag: Option<Drag>,
    pub hint: String,
}
impl Default for View {
    fn default() -> Self {
        Self {
            bounds: Default::default(),
            offset: Vec2::ZERO,
            zoom: 1.,
            menu: None,
            auto_fit: true,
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
        self.auto_fit = false;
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
    pub fn dragging(&self) -> bool {
        self.drag.is_some()
    }
    pub fn stop_drag(&mut self) {
        self.drag = None
    }
    pub fn open_menu(&mut self, pt: Vec2) {
        self.stop_drag();
        let size = self.size();
        let at = if pt.cmpge(Vec2::ZERO).all() && pt.cmple(size).all() {
            pt
        } else {
            size * 0.5
        };
        self.menu = Some(Menu {
            at,
            tab: false,
            context: false,
            socket: None,
            category: None,
        });
    }
    pub fn cancel(&mut self) {
        self.drag = None;
        self.menu = None;
    }
}
