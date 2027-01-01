use super::{Replay, SceneView, Vec3, FIELD_HALF_M};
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

    pub(crate) fn field_camera_target(&self, robot: Option<Vec3>) -> Vec3 {
        self.pan
            + if self.follow {
                if robot.is_some() {
                    self.follow_target.set(robot);
                }
                self.follow_target.get().unwrap_or_default()
            } else {
                Vec3::ZERO
            }
    }
}
