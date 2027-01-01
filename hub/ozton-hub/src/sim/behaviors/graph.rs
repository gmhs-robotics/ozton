//! Graph coordinates stay independent of window size and zoom.
use super::*;
mod forms {
    use std::collections::HashMap;

    use gpui::{Context, Div, Window};

    use super::*;
    use crate::{shell::Hub, theme::Palette, ui::form::Fields};

    impl Editor {
        pub(crate) fn node_forms(
            &mut self,
            palette: Palette,
            fields: &mut Fields,
            window: &mut Window,
            cx: &mut Context<Hub>,
        ) -> HashMap<String, Div> {
            let sources = self
                .draft
                .profiles
                .iter()
                .filter(|(name, _)| **name != self.name)
                .flat_map(|(name, profile)| {
                    profile
                        .nodes
                        .iter()
                        .filter(|node| node.op.group_condition())
                        .map(move |node| (name.clone(), node.id.clone()))
                })
                .collect::<Vec<_>>();
            let Some(profile) = self.draft.profiles.get_mut(&self.name) else {
                return HashMap::new();
            };
            let field = self.field.as_ref().map(|(_, field)| field);
            let mut inactive_preview = preview::Preview::default();
            inactive_preview.west = self.preview.west;
            inactive_preview
                .top
                .image
                .clone_from(&self.preview.top.image);
            profile
                .nodes
                .iter_mut()
                .map(|node| {
                    let preview = if node.id == self.selected {
                        &mut self.preview
                    } else {
                        &mut inactive_preview
                    };
                    let scope = ("behavior-node", &self.name, &node.id);
                    let mut form = Form::new(scope, palette, fields, window, cx);
                    inspector::edit(
                        self.game,
                        &mut form,
                        &mut node.op,
                        field,
                        &self.links,
                        &sources,
                        preview,
                    );
                    (node.id.clone(), form.finish())
                })
                .collect()
        }

        pub(crate) fn set_card_height(&mut self, id: String, height: f32) -> bool {
            if self
                .view
                .card_heights
                .get(&id)
                .is_some_and(|old| (*old - height).abs() < 0.5)
            {
                return false;
            }
            self.view.card_heights.insert(id, height);
            if self.view.arrange_when_measured
                && self
                    .nodes()
                    .iter()
                    .all(|node| self.view.card_heights.contains_key(&node.id))
            {
                self.view.arrange_when_measured = false;
                self.arrange();
            } else if self.view.auto_fit && !self.view.dragging() {
                self.fit();
            }
            true
        }
    }
}
pub(crate) mod ports;
mod quick {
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
}
use glam::Vec2;
pub(crate) use ports::{Kind, Socket};
pub const WIDTH: f32 = 250.;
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
#[derive(Clone, Copy)]
pub struct Menu {
    pub at: Vec2,
    pub context: bool,
    pub socket: Option<Socket>,
}
pub struct View {
    pub bounds: gpui::Bounds<gpui::Pixels>,
    pub offset: Vec2,
    pub zoom: f32,
    pub menu: Option<Menu>,
    auto_fit: bool,
    card_heights: std::collections::HashMap<String, f32>,
    arrange_when_measured: bool,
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
            card_heights: Default::default(),
            arrange_when_measured: false,
            drag: None,
            hint: String::new(),
        }
    }
}
impl View {
    pub fn card_height(&self, n: &Node) -> f32 {
        self.card_heights
            .get(&n.id)
            .copied()
            .unwrap_or_else(|| height(n))
    }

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
            context: false,
            socket: None,
        });
    }
    pub fn cancel(&mut self) {
        self.drag = None;
        self.menu = None;
    }
}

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

impl Editor {
    pub fn ordered(&self) -> impl DoubleEndedIterator<Item = &Node> {
        self.nodes()
            .iter()
            .filter(|n| n.id != self.selected)
            .chain(self.nodes().iter().filter(|n| n.id == self.selected))
    }
    fn hit(&self, pt: Vec2) -> Option<(&Node, Option<Socket>)> {
        let at = self.view.world(pt);
        let radius = (10. / self.view.zoom).clamp(8., 16.);
        for n in self.ordered().rev() {
            let local = at - position(n);
            if local.x < -radius
                || local.x > WIDTH + radius
                || local.y < 0.
                || local.y > self.view.card_height(n)
            {
                continue;
            }
            let inputs = ports::inputs(n);
            for socket in ports::output(n)
                .map(|_| Socket::Out)
                .into_iter()
                .chain((0..inputs.len()).map(Socket::In))
            {
                if at.distance(endpoint(n, socket)) <= radius {
                    return Some((n, Some(socket)));
                }
            }
            if (0. ..=WIDTH).contains(&local.x) {
                return Some((n, None));
            }
        }
        None
    }
    pub fn down(&mut self, pt: Vec2, pan: bool, right: bool) {
        self.view.hint.clear();
        let hit = self.hit(pt).map(|(n, s)| (n.id.clone(), s, position(n)));
        if !pan && !right {
            if let (Some((_, from, _)), Some((_, Some(to), _))) = (self.view.wire(), &hit) {
                if matches!(
                    (from, to),
                    (Socket::Out, Socket::In(_)) | (Socket::In(_), Socket::Out)
                ) {
                    self.release(pt);
                    return;
                }
            }
        }
        self.view.cancel();
        if right {
            if !self.name.is_empty() {
                self.view.open_menu(pt);
                let menu = self.view.menu.as_mut().unwrap();
                menu.context = true;
                if let Some((id, socket, _)) = hit {
                    self.selected = id;
                    menu.socket = socket;
                } else {
                    self.selected.clear();
                }
            }
            return;
        }
        if !pan && hit.is_some() {
            self.preview.start = false;
        }
        if pan || hit.is_none() {
            if !pan {
                self.selected.clear()
            }
            self.view.drag = Some(Drag::Pan(pt - self.view.offset));
        } else if let Some((id, socket, at)) = hit {
            self.selected = id.clone();
            self.view.drag = Some(match socket {
                Some(s) => Drag::Wire(id, s, pt),
                None => Drag::Move(self.view.world(pt) - at),
            });
        }
    }
    pub fn motion(&mut self, pt: Vec2) -> bool {
        match self.view.drag.clone() {
            Some(Drag::Pan(delta)) => {
                self.view.auto_fit = false;
                self.view.offset = pt - delta;
            }
            Some(Drag::Move(delta)) => {
                if let Some(n) = self
                    .draft
                    .profiles
                    .get_mut(&self.name)
                    .and_then(|p| p.nodes.iter_mut().find(|n| n.id == self.selected))
                {
                    n.xy = ((self.view.world(pt) - delta) / 1000.).to_array()
                }
            }
            Some(Drag::Wire(id, port, _)) => self.view.drag = Some(Drag::Wire(id, port, pt)),
            None => return false,
        }
        true
    }
    pub fn release(&mut self, pt: Vec2) {
        let Some(Drag::Wire(id, port, cursor)) = self.view.drag.take() else {
            return;
        };
        let Some((n, Some(other))) = self.hit(pt) else {
            return;
        };
        if n.id == id && other == port {
            self.view.drag = Some(Drag::Wire(id, port, cursor));
            return;
        }
        let (from, to, i) = match (port, other) {
            (Socket::Out, Socket::In(i)) => (id, n.id.clone(), i),
            (Socket::In(i), Socket::Out) => (n.id.clone(), id, i),
            _ => return,
        };
        if let Some(p) = self.draft.profiles.get_mut(&self.name) {
            match ports::connect(&mut p.nodes, &from, &to, i) {
                Ok(()) => self.selected = to,
                Err(e) => self.view.hint = e.to_string(),
            }
        }
    }
}

impl Editor {
    pub fn unlink(&mut self) {
        let port = self.view.menu.and_then(|m| m.socket);
        self.view.cancel();
        let Some(p) = self.draft.profiles.get_mut(&self.name) else {
            return;
        };
        for n in &mut p.nodes {
            if n.id == self.selected && port != Some(Socket::Out) {
                if let Some(socket) = port {
                    if let Some(i) = (0..n.inputs.len())
                        .find(|&i| socket == Socket::In(ports::socket_index(n, i)))
                    {
                        ports::disconnect(n, i);
                    }
                } else {
                    n.inputs.clear()
                }
            } else if !matches!(port, Some(Socket::In(_))) {
                while let Some(i) = n.inputs.iter().rposition(|id| *id == self.selected) {
                    ports::disconnect(n, i)
                }
            }
        }
    }
    pub fn duplicate(&mut self) {
        let Some(node) = self.nodes().iter().find(|n| n.id == self.selected).cloned() else {
            return;
        };
        self.view.cancel();
        let dest = self
            .view
            .screen(position(&node) + Vec2::new(WIDTH + 44., 28.));
        self.view.open_menu(dest);
        self.add(
            node.id
                .rsplit_once(' ')
                .map_or(&node.id, |(label, _)| label),
            node.op,
        );
        self.draft
            .profiles
            .get_mut(&self.name)
            .unwrap()
            .nodes
            .last_mut()
            .unwrap()
            .inputs = node.inputs;
    }
}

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
