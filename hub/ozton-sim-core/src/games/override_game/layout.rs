mod initial;
/// Pin color variants matching `ozton-hub`'s GPU mesh table.
pub(super) const PIN_VAR_YELLOW: u8 = 0; // (YELLOW, YELLOW)
pub(super) const PIN_VAR_BLUE_YELLOW: u8 = 1; // (BLUE, YELLOW)
pub(super) const PIN_VAR_RED_YELLOW: u8 = 2; // (RED, YELLOW)
pub(super) const PIN_VAR_BLUE_RED: u8 = 3; // (BLUE, RED)
pub(super) const PIN_VAR_RED_BLUE: u8 = 4; // (RED, BLUE)

use rapier3d_f64::math::Rotation;

use crate::field::{
    Alliance, FieldSpec, GamePieceKind, GamePieceSpec, GoalSpec, PinHalfColor, ToggleSpec,
    ToggleState, ZoneSpec,
};

const TOGGLE_OFFSET: f64 = 0.0318;
const WALL: f64 = 1.7832;
const NORTH_Q: &str = "blue_north";
const EAST_Q: &str = "blue_east";
const SOUTH_Q: &str = "red_south";
const WEST_Q: &str = "red_west";

pub(super) fn populate(field: &mut FieldSpec, skills: bool) {
    // Each triangular quadrant runs along one wall. Its two goals share a toggle.
    let a = 0.5981;
    let b = 1.1961;
    for (id, x, y, quadrant, alliance) in [
        ("north_west", -a, b, Some(NORTH_Q), None),
        ("north_east", a, b, Some(NORTH_Q), Some(Alliance::Blue)),
        ("west_north", -b, a, Some(WEST_Q), None),
        ("east_north", b, a, Some(EAST_Q), Some(Alliance::Blue)),
        ("midfield", 0., 0., None, None),
        ("west_south", -b, -a, Some(WEST_Q), Some(Alliance::Red)),
        ("east_south", b, -a, Some(EAST_Q), None),
        ("south_west", -a, -b, Some(SOUTH_Q), Some(Alliance::Red)),
        ("south_east", a, -b, Some(SOUTH_Q), None),
    ] {
        let (riser_m, top_m) = if quadrant.is_none() {
            (0.1402, 0.2227)
        } else if alliance.is_none() {
            (0.064, 0.1465)
        } else {
            (0., 0.0825)
        };
        field.goals.push(GoalSpec {
            id: id.into(),
            name: id.replace('_', " "),
            quadrant: quadrant.map(str::to_owned),
            alliance,
            center_m: [x, y],
            riser_m,
            top_m,
            housing_half_m: 0.07125,
            upper_half_m: 0.057825,
            opening_radius_m: 0.040,
        });
    }
    for (id, quadrant, x, y) in [
        ("north", NORTH_Q, 0., 1.),
        ("south", SOUTH_Q, 0., -1.),
        ("east", EAST_Q, 1., 0.),
        ("west", WEST_Q, -1., 0.),
    ] {
        field.toggles.push(ToggleSpec {
            id: id.into(),
            quadrant: quadrant.into(),
            center_m: [
                x * (WALL + TOGGLE_OFFSET),
                y * (WALL + TOGGLE_OFFSET),
                // Override v2.2, Appendix A p. 136, tile surface to axle.
                0.3353,
            ],
            length_m: 0.6562,
            face_width_m: super::toggle::FACE_WIDTH_M,
            hinge_axis: [y, -x, 0.],
            initial_state: ToggleState::Neutral,
        });
    }
    // Inner white tape and outer colored tape edges measured in override.glb.
    let m = 0.584677;
    field.zones.push(ZoneSpec {
        id: "midfield".into(),
        name: "Midfield".into(),
        polygon_xy_m: vec![[m, 0.], [0., m], [-m, 0.], [0., -m]],
    });
    for (name, x, y) in [
        ("east_north", 1., 1.),
        ("east_south", 1., -1.),
        ("west_north", -1., 1.),
        ("west_south", -1., -1.),
    ] {
        let (u, v) = (x * 1.495273, y * 1.167067);
        field.zones.push(ZoneSpec {
            id: format!("load_{name}"),
            name: format!("Load {}", name.replace('_', " ")),
            polygon_xy_m: vec![[u, v], [x * WALL, v], [x * WALL, y * WALL], [u, y * WALL]],
        });
    }
    initial::populate(field, skills);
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
        mass_kg: 0.085,
        radius_m: 0.020,
        half_len_m: 0.0825,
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
        mass_kg: 0.115,
        radius_m: 0.0398,
        half_len_m: 0.0825,
        pin_halves: None,
        cup_top_opaque: gray_up,
        nested_in: None,
    }
}
