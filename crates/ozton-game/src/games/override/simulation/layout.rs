mod initial;

use rapier3d_f64::math::Rotation;

use crate::{
    catalog::{field, stack, toggle},
    override_game::{Goal, LoaderId, MIDFIELD_TAPE_POLYGON, OverrideField, ToggleId},
    simulation::field::{
        FieldSpec, GamePieceKind, GamePieceSpec, GoalSpec, PinHalfColor, ToggleSpec, ToggleState,
        ZoneSpec,
    },
};

pub(super) fn populate(field: &mut FieldSpec, layout: OverrideField) {
    for goal in layout.goals() {
        let id = goal.id.as_str();
        let alliance = goal.kind.alliance();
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
    initial::populate(field, layout.setup == crate::Setup::Skills);
}
pub(super) fn preload(item: &str) -> Option<GamePieceSpec> {
    let variant = match item {
        "blue_yellow_pin" => stack::PIN_BLUE_YELLOW,
        "red_yellow_pin" => stack::PIN_RED_YELLOW,
        _ => return None,
    };
    let mut piece = pin(0, [0.; 3], Rotation::IDENTITY, variant, None);
    piece.id = "preload".into();
    Some(piece)
}

pub(super) fn pin(
    id: usize,
    pos_m: [f64; 3],
    q: Rotation,
    variant: u8,
    nested_in: Option<usize>,
) -> GamePieceSpec {
    use PinHalfColor::*;
    const HALVES: [[PinHalfColor; 2]; stack::PIN_VARIANTS] = stack::pin_halves(Yellow, Blue, Red);
    GamePieceSpec {
        id: format!("pin_{id}"),
        kind: GamePieceKind::Pin,
        variant,
        shape: None,
        static_body: false,
        pos_m,
        quat_xyzw: q.to_array(),
        mass_kg: field::PIN_MASS_KG,
        radius_m: stack::PIN_RADIUS_M,
        half_len_m: stack::PIN_HALF_LENGTH_M,
        pin_halves: Some(HALVES[usize::from(variant)]),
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
        radius_m: stack::CUP_RADIUS_M,
        half_len_m: stack::CUP_HALF_LENGTH_M,
        pin_halves: None,
        cup_top_opaque: gray_up,
        nested_in: None,
    }
}
