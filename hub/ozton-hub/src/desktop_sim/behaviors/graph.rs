use super::*;
impl Editor {
    pub(super) fn graph(&mut self, ui: &mut Form) {
        let sources: Vec<_> = self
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
            .collect();
        let profile = self.draft.profiles.get_mut(&self.name).unwrap();
        ui.row(|ui| {
            for phase in [Phase::Autonomous, Phase::Driver] {
                let mut enabled = profile.phases.contains(&phase);
                if ui.toggle(&mut enabled, format!("{phase:?}")) {
                    if enabled {
                        profile.phases.push(phase)
                    } else {
                        profile.phases.retain(|p| *p != phase)
                    }
                }
            }
        });
        let nodes = &mut profile.nodes;
        ui.menu("Add node", |ui| {
            for (label, op) in palette::palette() {
                if ui.button(label) {
                    let id = (1..)
                        .map(|i| format!("{label} {i}"))
                        .find(|s| !nodes.iter().any(|n| n.id == *s))
                        .unwrap();
                    let xy = [
                        0.04 + 0.49 * (nodes.len() % 2) as f32,
                        0.04 + 0.12 * ((nodes.len() / 2) % 8) as f32,
                    ];
                    self.selected = id.clone();
                    nodes.push(Node {
                        id,
                        inputs: vec![],
                        xy,
                        op,
                    });
                }
            }
        });
        if nodes.is_empty() {
            ui.weak("Add a condition or a sequence to get started.");
            return;
        }
        let active = self.report.active.get(&self.name);
        let mut lines = vec![];
        let mut labels = vec![];
        for n in nodes.iter() {
            let live = active.is_some_and(|v| v.contains(&n.id));
            let color = if self.selected == n.id {
                ui.p.accent
            } else if live {
                ui.p.green
            } else {
                ui.p.outline
            };
            labels.push((
                n.xy,
                format!("{}{}", if live { "● " } else { "" }, n.id),
                color,
            ));
            for source in &n.inputs {
                if let Some(parent) = nodes.iter().find(|k| k.id == *source) {
                    let [x, y] = parent.xy;
                    let [a, b] = n.xy;
                    let mid = (x + a) * 0.5;
                    lines.push((
                        vec![
                            [x, y + 0.03],
                            [mid, y + 0.03],
                            [mid, b + 0.03],
                            [a, b + 0.03],
                        ],
                        if active.is_some_and(|v| v.contains(source)) {
                            ui.p.green
                        } else {
                            ui.p.outline
                        },
                    ));
                }
            }
        }
        if let Some([x, y]) = ui.diagram(360., lines, labels) {
            if self.drag.is_none() {
                if let Some(n) = nodes.iter().rev().find(|n| {
                    x >= n.xy[0] && x < n.xy[0] + 0.33 && y >= n.xy[1] && y < n.xy[1] + 0.075
                }) {
                    self.selected = n.id.clone();
                    self.drag = Some((n.id.clone(), [x - n.xy[0], y - n.xy[1]]));
                    if let Some(from) = self.wire.take().filter(|from| *from != self.selected) {
                        nodes
                            .iter_mut()
                            .find(|n| n.id == self.selected)
                            .unwrap()
                            .inputs
                            .push(from);
                    }
                }
            } else if let Some((id, [dx, dy])) = &self.drag {
                if let Some(n) = nodes.iter_mut().find(|n| n.id == *id) {
                    n.xy = [(x - dx).clamp(0., 0.8), (y - dy).clamp(0., 0.92)];
                }
            }
        } else {
            self.drag = None
        }
        ui.weak("Drag nodes to move them. Connect an output, then select its destination.");
        ui.menu("Select node", |ui| {
            for n in nodes.iter_mut() {
                if ui.choice(&mut self.selected, n.id.clone(), &n.id) {
                    if let Some(from) = self.wire.take().filter(|from| *from != n.id) {
                        n.inputs.push(from);
                    }
                }
            }
        });
        let Some(idx) = nodes.iter().position(|n| n.id == self.selected) else {
            return;
        };
        if let Some(from) = &self.wire {
            if ui.button(format!("Cancel connection from {from}")) {
                self.wire = None
            }
        } else if ui.button(format!("Connect from {}", self.selected)) {
            self.wire = Some(self.selected.clone())
        }
        if ui.button("Remove node") {
            nodes.remove(idx);
            for n in nodes {
                n.inputs.retain(|i| i != &self.selected)
            }
            self.wire = None;
            return;
        }
        let n = &mut nodes[idx];
        ui.strong(&n.id);
        let mut remove = None;
        for (i, id) in n.inputs.iter().enumerate() {
            if ui.button(format!("Disconnect input {} · {id}", i + 1)) {
                remove = Some(i)
            }
        }
        if let Some(i) = remove {
            n.inputs.remove(i);
        }
        ui.scope(&n.id, |ui| {
            inspector::edit(
                ui,
                &mut n.op,
                self.field.as_ref().map(|(_, f)| f),
                &self.links,
                &sources,
            )
        });
    }
}
