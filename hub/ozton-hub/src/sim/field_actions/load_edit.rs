use ozton_simulator::games::override_game::loaders::Pin;

use super::{
    current_drop_plan, loader_id_for, plan_summary, station_name, DropPlan, FieldActionOutcome,
    Loader, LoaderId, Sim,
};

#[derive(Clone, Copy)]
pub(crate) enum LoadEdit {
    Pin(Pin),
    Cup,
    ColorUp,
    GrayUp,
    PinFirst(bool),
}

impl LoadEdit {
    fn apply(self, plan: &mut DropPlan) {
        match self {
            Self::Pin(pin) => plan.select_pieces((plan.pin != Some(pin)).then_some(pin), plan.cup),
            Self::Cup => plan.select_pieces(plan.pin, !plan.cup),
            Self::ColorUp => plan.color_up = !plan.color_up,
            Self::GrayUp => plan.gray_up = !plan.gray_up,
            Self::PinFirst(pin_first) => plan.pin_below = pin_first,
        }
    }
}

impl Sim {
    pub(crate) fn edit_override_load(
        &mut self,
        station: LoaderId,
        edit: LoadEdit,
    ) -> FieldActionOutcome {
        let details = self.latest_override_details();
        let controls = details
            .as_ref()
            .and_then(|d| d.loaders.as_ref()?.controls.as_ref());
        let Some(c) = controls else {
            return FieldActionOutcome::Blocked("Match loading is closed this period.".into());
        };
        let loader = match station {
            LoaderId::WestNorth | LoaderId::EastNorth => Loader::North,
            LoaderId::WestSouth | LoaderId::EastSouth => Loader::South,
        };
        if loader_id_for(loader, c.west) != station {
            return FieldActionOutcome::Blocked("Opponent station is read-only.".into());
        }
        if c.pending[loader as usize] > 0 {
            return FieldActionOutcome::Blocked(
                "Cancel pending drops before editing the load.".into(),
            );
        }
        let mut plan = current_drop_plan(&self.load_plan, Some(c));
        plan.loader = loader;
        edit.apply(&mut plan);
        self.load_plan = serde_json::json!(plan);
        let label = if plan.pin.is_some() || plan.cup {
            format!(
                "Selected {} for {}",
                plan_summary(&plan),
                station_name(loader, c.west)
            )
        } else {
            format!("Cleared load for {}", station_name(loader, c.west))
        };
        FieldActionOutcome::Selected { loader, label }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::field_actions::{drop_current_plan_command, Controls, Lift, Status};

    #[test]
    fn the_first_selected_piece_enters_first() {
        let mut plan = DropPlan::default();
        LoadEdit::Cup.apply(&mut plan);
        LoadEdit::Pin(Pin::Red).apply(&mut plan);
        assert!(!plan.pin_below);
        assert_eq!(plan_summary(&plan), "Cup → Red pin");
        let cup_first = plan.raised_preview(true, 0.0);
        assert!(cup_first.pieces[0].pos_m[2] < cup_first.pieces[1].pos_m[2]);
        LoadEdit::PinFirst(true).apply(&mut plan);
        assert!(plan.pin_below);
        assert_eq!(plan_summary(&plan), "Red pin → Cup");
        let pin_first = plan.raised_preview(true, 0.0);
        assert!(pin_first.pieces[1].pos_m[2] < pin_first.pieces[0].pos_m[2]);
        LoadEdit::PinFirst(false).apply(&mut plan);
        assert!(!plan.pin_below);
    }

    #[test]
    fn pin_and_cup_edits_become_one_drop_plan() {
        let mut draft = DropPlan::default();
        LoadEdit::Pin(Pin::Red).apply(&mut draft);
        LoadEdit::Cup.apply(&mut draft);
        LoadEdit::Pin(Pin::Yellow).apply(&mut draft);

        let status = Status {
            heights_m: [0.; 4],
            controls: Some(Controls {
                lifts: [Lift::Auto; 2],
                pending: [0; 2],
                pending_back: [false; 2],
                revisions: [0; 2],
                pins: vec![(Pin::Red, 1), (Pin::Yellow, 1)],
                cups: 1,
                west: true,
            }),
        };
        let mut saved = serde_json::json!(draft);
        let FieldActionOutcome::Command { payload, .. } =
            drop_current_plan_command(&mut saved, Some(Loader::South), &status)
        else {
            panic!("the selected combination should be ready to drop");
        };
        let sent: DropPlan = serde_json::from_str(&payload).unwrap();
        assert_eq!(sent.loader, Loader::South);
        assert_eq!(sent.pin, Some(Pin::Yellow));
        assert!(sent.cup && sent.pin_below);
        assert_eq!(sent.quantity, 1);

        LoadEdit::Pin(Pin::Yellow).apply(&mut draft);
        assert!(draft.pin.is_none() && draft.cup);
    }
}
