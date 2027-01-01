//! Field registration and freshness constraints for sampled robot, phone and fused poses.
use ozton_analysis::log::{Row, Session};
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub h: f32,
}
impl Pose {
    pub fn transform(self, clockwise: bool) -> glam::Mat4 {
        crate::simulation::TruthPose3D {
            x: self.x,
            y: self.y,
            heading: if clockwise { -self.h } else { self.h },
            ..Default::default()
        }
        .world_transform()
    }
    pub fn read(row: &Row) -> Option<Self> {
        if row.kind == "ROBOT_POSE" {
            let pose = row.robot_pose()?;
            return Some(Self {
                x: pose.x_m as f32,
                y: pose.y_m as f32,
                h: pose.heading_rad as f32,
            });
        }
        let get = |k: &str| row.num(k).map(|v| v as f32).filter(|v| v.is_finite());
        Some(Self {
            x: get("x_m")?,
            y: get("y_m")?,
            h: get("heading_rad")?,
        })
    }
    pub fn read_start(row: &Row) -> Option<Self> {
        let get = |k: &str| row.num(k).map(|v| v as f32).filter(|v| v.is_finite());
        Some(Self {
            x: get("start_x_m")?,
            y: get("start_y_m")?,
            h: get("start_heading_rad")?,
        })
    }
}
pub const MAX_AGE_S: f64 = 0.5;

#[derive(Clone, Copy)]
pub enum Source {
    Camera,
    Fusion,
}

impl Source {
    pub fn stream(self) -> &'static str {
        match self {
            Self::Camera => "ROBOT_POSE [source=camera]",
            Self::Fusion => "ROBOT_POSE [source=fusion]",
        }
    }

    pub fn pose(self, row: &Row) -> Option<Pose> {
        let identity = &crate::field_map::field_map().identity;
        let id = row.text("field_map_id");
        let revision = row.num("field_map_revision");
        let compatible = match self {
            Self::Camera => id == identity.id && revision == Some(f64::from(identity.revision)),
            Self::Fusion => {
                (id.is_empty() || id == identity.id)
                    && revision.is_none_or(|revision| revision == f64::from(identity.revision))
            }
        };
        compatible.then(|| Pose::read(row)).flatten()
    }

    pub fn at(self, session: &Session, time: f64) -> Option<Pose> {
        crate::resolution::pose::estimate(session, time, Default::default(), Some(self))
            .ok()
            .map(|v| v.value)
    }
}
pub fn registered_estimate(s: &Session, t: f64) -> Option<Pose> {
    crate::resolution::pose::estimate(s, t, Default::default(), None)
        .ok()
        .map(|v| v.value)
}

pub fn field_poses_recorded(s: &Session) -> bool {
    crate::resolution::pose::recorded(s)
}

pub fn estimate_at(s: &Session, t: f64) -> Option<Pose> {
    crate::resolution::Query {
        session: Some(s),
        seconds: t,
        ..Default::default()
    }
    .estimate()
    .ok()
    .map(|p| p.value)
}
