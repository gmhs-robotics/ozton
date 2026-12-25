use super::*;
#[derive(Clone, Copy, Debug)]
pub struct Piece {
    /// Original slot in the simulation snapshot, including inactive pieces.
    pub index: usize,
    pub is_cup: bool,
    pub variant: u8,
    pub x_m: f32,
    pub y_m: f32,
    pub z_m: f32,
    /// Rotation in glTF coordinates, XYZW.
    pub q: [f32; 4],
}
impl Piece {
    pub fn transform(self) -> Mat4 {
        Mat4::from_rotation_translation(
            Quat::from_array(self.q).normalize(),
            vec3(self.x_m, self.z_m, -self.y_m),
        )
    }
}

pub fn pieces(skills: bool) -> Vec<Piece> {
    let mode = if skills {
        MatchMode::DriverSkills
    } else {
        MatchMode::HeadToHead
    };
    OverrideCompetitionField
        .build_spec(mode)
        .pieces
        .into_iter()
        .enumerate()
        .map(|(index, p)| Piece::from_spec(index, &p))
        .collect()
}
impl Piece {
    pub fn from_spec(index: usize, p: &ozton_sim_core::field::GamePieceSpec) -> Self {
        let [x_m, y_m, z_m] = p.pos_m.map(|v| v as f32);
        let [x, y, z, w] = p.quat_xyzw.map(|v| v as f32);
        Piece {
            index,
            is_cup: p.kind == GamePieceKind::Cup,
            variant: p.variant,
            x_m,
            y_m,
            z_m,
            q: [x, z, -y, w],
        }
    }
}

#[test]
fn half_finishes_match_recorded_variant_order() {
    let layout = Layout::load().unwrap();
    assert_eq!(
        layout.pins,
        [
            ["yellow", "yellow"],
            ["blue", "yellow"],
            ["red", "yellow"],
            ["blue", "red"],
            ["red", "blue"],
        ]
    );
    assert_eq!(layout.cups, [["grey", "clear"], ["clear", "grey"]]);
}
