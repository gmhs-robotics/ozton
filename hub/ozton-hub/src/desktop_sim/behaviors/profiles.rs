use super::{super::field_display_name, *};
impl Editor {
    pub fn sidebar(&mut self, ui: &mut Form, sim_field: Option<&str>) {
        ui.strong("Profiles");
        ui.row(|ui| {
            let mut choose = None;
            for name in self.draft.profiles.keys() {
                if ui.action(true, self.name == *name, name) {
                    choose = Some(name.clone())
                }
            }
            if let Some(name) = choose {
                self.select(name)
            }
        });
        ui.text(&mut self.new_name, "Profile name");
        ui.row(|ui| {
            let name = self.new_name.trim().to_string();
            let available =
                !name.is_empty() && !name.contains('/') && !self.draft.profiles.contains_key(&name);
            let add = ui.enabled_action(available, "Create");
            let copy = ui.enabled_action(available && !self.name.is_empty(), "Duplicate");
            if add || copy {
                let p = if copy {
                    self.draft.profiles[&self.name].clone()
                } else {
                    Profile {
                        phases: vec![Phase::Autonomous, Phase::Driver],
                        nodes: vec![],
                    }
                };
                self.draft.profiles.insert(name.clone(), p);
                self.select(name);
                self.new_name.clear();
            }
            if ui.button("Reload") {
                self.load()
            }
        });
        if !self.notice.is_empty() {
            ui.colored_label(ui.p.danger, &self.notice)
        }
        if self.name.is_empty() {
            return;
        }
        ui.scope(self.name.clone(), |ui| {
            ui.row(|ui| {
                let profile = self.draft.profiles.get_mut(&self.name).unwrap();
                for phase in [Phase::Autonomous, Phase::Driver] {
                    let mut on = profile.phases.contains(&phase);
                    if ui.toggle(&mut on, format!("{phase:?}")) {
                        if on {
                            profile.phases.push(phase)
                        } else {
                            profile.phases.retain(|p| *p != phase)
                        }
                    }
                }
            });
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
            if self.field_id.is_empty() {
                self.field_id = sim_field
                    .filter(|id| *id != "empty")
                    .unwrap_or("override_skills")
                    .into();
            }
            ui.menu(
                format!("Field · {}", field_display_name(&self.field_id)),
                |ui| {
                    for &id in FieldRegistry::list_ids() {
                        ui.choice(&mut self.field_id, id.to_owned(), field_display_name(id));
                    }
                },
            );
            if self
                .field
                .as_ref()
                .is_none_or(|(id, _)| *id != self.field_id)
            {
                self.field = FieldRegistry::resolve(&self.field_id)
                    .ok()
                    .map(|(_, spec)| (self.field_id.clone(), spec));
            }
            ui.separator();
            self.properties(ui);
            if !self.nodes().is_empty() {
                if let Err(e) = self.draft.validate() {
                    ui.colored_label(ui.p.danger, e)
                }
            }
            ui.section("Manage profile", false, |ui| {
                if ui.button("Remove profile") {
                    self.draft.profiles.remove(&self.name);
                    for names in self.draft.routes.values_mut() {
                        names.retain(|k| k != &self.name)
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
            });
        });
    }
}
