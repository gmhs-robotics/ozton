use super::*;
impl Editor {
    pub fn names(&self) -> impl Iterator<Item = &String> {
        self.draft.profiles.keys()
    }
    pub fn new_tab(&mut self, copy: bool) {
        let base = if copy {
            format!("{} copy", self.name)
        } else {
            "Profile".into()
        };
        let name = (1..)
            .map(|i| format!("{base} {i}"))
            .find(|s| !self.draft.profiles.contains_key(s))
            .unwrap();
        let profile = if copy {
            self.draft.profiles[&self.name].clone()
        } else {
            Profile::default()
        };
        self.draft.profiles.insert(name.clone(), profile);
        self.select(name);
        self.begin_rename();
    }
    pub fn begin_rename(&mut self) {
        self.renaming = true;
        self.new_name = self.name.clone();
    }
    pub fn rename_form(&mut self, ui: &mut Form) {
        ui.scope(self.name.clone(), |ui| {
            ui.row(|ui| {
                ui.text(&mut self.new_name, "Profile name");
                let name = self.new_name.trim().to_owned();
                if ui.enabled_action(
                    !name.is_empty()
                        && !name.contains('/')
                        && (!self.draft.profiles.contains_key(&name) || self.name == name),
                    "Done",
                ) {
                    let profile = self.draft.profiles.remove(&self.name).unwrap();
                    self.draft.profiles.insert(name.clone(), profile);
                    for names in self.draft.routes.values_mut() {
                        for n in names.iter_mut().filter(|n| **n == self.name) {
                            *n = name.clone()
                        }
                    }
                    for node in self.draft.profiles.values_mut().flat_map(|p| &mut p.nodes) {
                        if let Op::Group { profile, .. } = &mut node.op {
                            if *profile == self.name {
                                *profile = name.clone()
                            }
                        }
                    }
                    self.name = name;
                    self.renaming = false;
                    self.view.cancel();
                }
                if ui.button("Cancel") {
                    self.renaming = false;
                }
            })
        });
    }
    pub fn delete_tab(&mut self) {
        self.draft.profiles.remove(&self.name);
        for names in self.draft.routes.values_mut() {
            names.retain(|n| n != &self.name)
        }
        self.select(
            self.draft
                .profiles
                .keys()
                .next()
                .cloned()
                .unwrap_or_default(),
        );
    }
    pub fn layout(&self) -> &'static ozton_sim_core::games::Layout {
        let game = ozton_sim_core::games::ProjectGame::default();
        let start = self
            .starts
            .get(&self.route)
            .and_then(|s| s.field_id.as_deref());
        game.resolve(&self.route, None, start)
            .unwrap_or_else(|_| game.for_route(&self.route))
    }
    pub fn set_field(&mut self, id: &str) {
        if self.field.as_ref().is_none_or(|(old, _)| old != id) {
            self.field = FieldRegistry::resolve(id)
                .ok()
                .map(|(_, spec)| (id.to_owned(), spec));
        }
    }
    pub fn sidebar(&mut self, ui: &mut Form) {
        if !self.notice.is_empty() {
            ui.colored_label(ui.p.danger, &self.notice)
        }
        if self.name.is_empty() {
            return;
        }
        ui.scope(self.name.clone(), |ui| {
            let route = self.route.clone();
            ui.menu(format!("Route · {route}"), |ui| {
                for r in &self.routes {
                    ui.choice(&mut self.route, r.clone(), r);
                }
            });
            let assigned = self.draft.assigned(&self.route).contains(&self.name);
            if ui.action(
                true,
                assigned,
                if assigned {
                    "✓ Assigned to route"
                } else {
                    "Assign to route"
                },
            ) {
                self.assign(&self.name.clone(), &self.route.clone());
            }
            ui.separator();
            self.properties(ui);
            if !self.nodes().is_empty() {
                if let Err(e) = self.draft.validate() {
                    ui.colored_label(ui.p.danger, e)
                }
            }
        });
    }
}
