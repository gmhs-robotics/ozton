use super::{FIELD_HALF_M, Replay, SceneView, Vec3};
use crate::scene;

#[derive(Clone, Copy)]
pub(crate) enum DriverSide {
    West,
    East,
    South,
    North,
}

impl DriverSide {
    pub(crate) const ALL: [Self; 4] = [Self::West, Self::East, Self::South, Self::North];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::West => "Red driver (west)",
            Self::East => "Blue driver (east)",
            Self::South => "Red driver (south)",
            Self::North => "Blue driver (north)",
        }
    }

    fn eye(self) -> Vec3 {
        // Standing eye height and clearance outside the field perimeter, in meters.
        let offset = FIELD_HALF_M + 0.52;
        let [x, y] = match self {
            Self::West => [-offset, 0.],
            Self::East => [offset, 0.],
            Self::South => [0., -offset],
            Self::North => [0., offset],
        };
        scene::ground(x, y, 1.6)
    }
}

impl Replay {
    pub(crate) fn field_overview(&mut self) {
        self.scene_view = Some(SceneView::Field);
        self.reset_camera();
    }

    pub(crate) fn driver_view(&mut self, side: DriverSide) {
        self.scene_view = Some(SceneView::Field);
        self.follow = false;
        let eye = side.eye();
        self.orbit_from_camera(eye, -eye.normalize());
    }

    pub(crate) fn toggle_robot_follow(&mut self) {
        let follow = !self.follow;
        self.field_overview();
        self.follow = follow;
        if follow {
            // Frame the robot and its immediate surroundings.
            self.distance = 2.6;
            self.user_adjusted = true;
        }
    }

    pub(super) fn field_camera_target(&self, robot: Option<Vec3>) -> Vec3 {
        self.pan
            + if self.follow {
                robot.unwrap_or_default()
            } else {
                Vec3::ZERO
            }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render3d::Projection;

    #[test]
    fn driver_sides_use_fixed_eyes_facing_the_field() {
        let mut replay = Replay::default();
        replay.toggle_robot_follow();
        let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(800., 600.));
        let offset = FIELD_HALF_M + 0.52;
        for (side, expected_eye) in DriverSide::ALL.into_iter().zip([
            Vec3::new(-offset, 1.6, 0.),
            Vec3::new(offset, 1.6, 0.),
            Vec3::new(0., 1.6, offset),
            Vec3::new(0., 1.6, -offset),
        ]) {
            replay.driver_view(side);
            let target = replay.field_camera_target(Some(Vec3::X));
            let camera = replay.build_camera(rect, target, 1., true);
            assert!(camera.position.abs_diff_eq(expected_eye, 1e-5));
            assert!(camera.target.abs_diff_eq(Vec3::ZERO, 1e-5));
            assert!(matches!(camera.projection, Projection::Perspective));
        }
    }

    #[test]
    fn follow_tracks_pose_and_toggling_it_off_restores_overview() {
        let mut replay = Replay::default();
        replay.driver_view(DriverSide::West);
        replay.toggle_robot_follow();
        assert_eq!(replay.field_camera_target(Some(Vec3::X)), Vec3::X);
        assert_eq!(replay.field_camera_target(Some(Vec3::Z)), Vec3::Z);
        assert_eq!(replay.field_camera_target(None), Vec3::ZERO);
        replay.toggle_robot_follow();
        assert_eq!(replay.field_camera_target(Some(Vec3::X)), Vec3::ZERO);
        assert!(!replay.user_adjusted);
    }
}
