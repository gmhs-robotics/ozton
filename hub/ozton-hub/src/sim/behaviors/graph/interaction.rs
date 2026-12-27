use super::*;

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sockets_connect_by_click_or_drag_in_either_direction() {
        for (click, reverse) in [(true, false), (true, true), (false, false), (false, true)] {
            let mut editor = Editor {
                name: "Test".into(),
                ..Editor::default()
            };
            let source = Node {
                id: "Source".into(),
                inputs: vec![],
                xy: [0., 0.],
                op: Op::Elapsed { seconds: 1. },
            };
            let target = Node {
                id: "Target".into(),
                inputs: vec![],
                xy: [0.6, 0.],
                op: Op::Not,
            };
            let out = endpoint(&source, Socket::Out);
            let input = endpoint(&target, Socket::In(0));
            editor.draft.profiles.insert(
                editor.name.clone(),
                ozton_sim_core::behavior::Profile {
                    nodes: vec![source, target],
                },
            );
            let (start, end) = if reverse { (input, out) } else { (out, input) };
            editor.down(start, false, false);
            if click {
                editor.release(start);
                assert!(editor.view.wire().is_some());
                editor.motion(end);
                editor.down(end, false, false);
            }
            editor.release(end);
            assert!(editor.view.wire().is_none());
            assert_eq!(editor.nodes()[1].inputs, ["Source"]);
        }
    }
}
