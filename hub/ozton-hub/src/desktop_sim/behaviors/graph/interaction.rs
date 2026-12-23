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
            if local.x < -radius || local.x > WIDTH + radius || local.y < 0. || local.y > height(n)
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
        self.view.cancel();
        self.view.hint.clear();
        let hit = self.hit(pt).map(|(n, s)| (n.id.clone(), s, position(n)));
        if right {
            if let Some((id, Some(Socket::In(i)), _)) = hit {
                if let Some(n) = self
                    .draft
                    .profiles
                    .get_mut(&self.name)
                    .and_then(|p| p.nodes.iter_mut().find(|n| n.id == id))
                {
                    if let Some(index) =
                        (0..n.inputs.len()).find(|&idx| ports::socket_index(n, idx) == i)
                    {
                        ports::disconnect(n, index)
                    }
                }
            } else if !self.name.is_empty() {
                self.view.menu = true
            }
            return;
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
            Some(Drag::Pan(delta)) => self.view.offset = pt - delta,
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
        let Some(Drag::Wire(id, port, _)) = self.view.drag.take() else {
            return;
        };
        let Some((n, Some(other))) = self.hit(pt) else {
            return;
        };
        let (from, to, i) = match (port, other) {
            (Socket::Out, Socket::In(i)) => (id, n.id.clone(), i),
            (Socket::In(i), Socket::Out) => (n.id.clone(), id, i),
            _ => return,
        };
        if let Some(p) = self.draft.profiles.get_mut(&self.name) {
            match ports::connect(&mut p.nodes, &from, &to, i) {
                Ok(()) => self.selected = to,
                Err(e) => self.view.hint = e.into(),
            }
        }
    }
}
