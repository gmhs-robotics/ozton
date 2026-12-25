mod initial;

pub(super) use ozton_field::catalog::initial::NESTED_PIN_OFFSET_M;

/// Pin color variants matching `ozton-hub`'s GPU mesh table.
pub(super) const PIN_VAR_YELLOW: u8 = 0; // (YELLOW, YELLOW)
pub(super) const PIN_VAR_BLUE_YELLOW: u8 = 1; // (BLUE, YELLOW)
pub(super) const PIN_VAR_RED_YELLOW: u8 = 2; // (RED, YELLOW)
pub(super) const PIN_VAR_BLUE_RED: u8 = 3; // (BLUE, RED)
pub(super) const PIN_VAR_RED_BLUE: u8 = 4; // (RED, BLUE)

use ozton_field::override_game::{Goal, LoaderId, MIDFIELD_TAPE_POLYGON, OverrideField, ToggleId};
use rapier3d_f64::math::Rotation;

use crate::{
    engineering::{field, toggle},
    field::{
        Alliance, FieldSpec, GamePieceKind, GamePieceSpec, GoalSpec, PinHalfColor, ToggleSpec,
        ToggleState, ZoneSpec,
    },
};

pub(super) fn populate(field: &mut FieldSpec, layout: OverrideField) {
    for goal in layout.goals() {
        let id = goal.id.as_str();
        let alliance = goal.kind.alliance().map(|team| match team {
            ozton_field::Alliance::Blue => Alliance::Blue,
            ozton_field::Alliance::Red => Alliance::Red,
        });
        field.goals.push(GoalSpec {
            id: id.into(),
            name: id.replace('_', " "),
            quadrant: goal.id.quadrant().map(str::to_owned),
            alliance,
            center_m: goal.center.to_array(),
            riser_m: goal.kind.riser_height().value,
            top_m: goal.kind.height().value,
            housing_half_m: Goal::HOUSING_WIDTH.value * 0.5,
            upper_half_m: Goal::UPPER_WIDTH.value * 0.5,
            opening_radius_m: field::GOAL_OPENING_RADIUS_M,
        });
    }
    for id in ToggleId::ALL {
        let [x, y] = id.normal().to_array();
        field.toggles.push(ToggleSpec {
            id: id.as_str().into(),
            quadrant: id.quadrant().into(),
            center_m: id.axle(),
            length_m: toggle::LENGTH_M,
            face_width_m: super::toggle::FACE_WIDTH_M,
            hinge_axis: [y, -x, 0.],
            initial_state: ToggleState::Neutral,
        });
    }
    field.zones.push(ZoneSpec {
        id: "midfield".into(),
        name: "Midfield".into(),
        polygon_xy_m: MIDFIELD_TAPE_POLYGON.to_vec(),
    });
    for id in [
        LoaderId::EastNorth,
        LoaderId::EastSouth,
        LoaderId::WestNorth,
        LoaderId::WestSouth,
    ] {
        let name = id.zone_id();
        field.zones.push(ZoneSpec {
            id: name.into(),
            name: name.replacen("load", "Load", 1).replace('_', " "),
            polygon_xy_m: id.loading_zone(field.half_extents_m).to_vec(),
        });
    }
    initial::populate(field, layout.setup == ozton_field::Setup::Skills);
}
pub(super) fn pin(
    id: usize,
    pos_m: [f64; 3],
    q: Rotation,
    variant: u8,
    nested_in: Option<usize>,
) -> GamePieceSpec {
    use PinHalfColor::*;
    let colors = match variant {
        PIN_VAR_BLUE_YELLOW => [Blue, Yellow],
        PIN_VAR_RED_YELLOW => [Red, Yellow],
        PIN_VAR_BLUE_RED => [Blue, Red],
        PIN_VAR_RED_BLUE => [Red, Blue],
        _ => [Yellow, Yellow],
    };
    GamePieceSpec {
        id: format!("pin_{id}"),
        kind: GamePieceKind::Pin,
        variant,
        shape: None,
        static_body: false,
        pos_m,
        quat_xyzw: q.to_array(),
        mass_kg: field::PIN_MASS_KG,
        radius_m: field::PIN_RADIUS_M,
        half_len_m: field::PIN_HALF_LENGTH_M,
        pin_halves: Some(colors),
        cup_top_opaque: false,
        nested_in,
    }
}

pub(super) fn cup(id: usize, pos_m: [f64; 3], q: Rotation, gray_up: bool) -> GamePieceSpec {
    GamePieceSpec {
        id: format!("cup_{id}"),
        kind: GamePieceKind::Cup,
        variant: u8::from(gray_up),
        shape: None,
        static_body: false,
        pos_m,
        quat_xyzw: q.to_array(),
        mass_kg: field::CUP_MASS_KG,
        radius_m: field::CUP_RADIUS_M,
        half_len_m: field::CUP_HALF_LENGTH_M,
        pin_halves: None,
        cup_top_opaque: gray_up,
        nested_in: None,
    }
}
