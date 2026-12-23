//! Field registration and freshness constraints for sampled robot, phone and fused poses.
use ozton_analysis::log::{Row, Session};
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub h: f32,
}
impl Pose {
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
        let row = session.latest(self.stream(), time)?;
        if time - row.time? > MAX_AGE_S {
            return None;
        }
        self.pose(row)
    }
}
fn field_interp(s: &Session, stream: &str, t: f64, registration: &Row) -> Option<Pose> {
    let indices = s.streams.get(stream)?;
    let next = s
        .streams
        .get("LOCALIZATION_REGISTER")
        .and_then(|rows| {
            rows.iter()
                .map(|&i| &s.rows[i])
                .find(|r| r.line > registration.line)
        })
        .map_or(usize::MAX, |r| r.line);
    let reg_t = registration.time.unwrap_or(0.0);
    let in_segment = |row: &Row| {
        row.line > registration.line && row.line < next && row.time.is_some_and(|v| v >= reg_t)
    };
    let end = indices.partition_point(|&i| s.rows[i].time.is_some_and(|v| v <= t));
    let before = indices[..end]
        .iter()
        .rev()
        .map(|&i| &s.rows[i])
        .find(|row| in_segment(row))
        .and_then(|row| Some((row.time?, Pose::read(row)?)));
    let after = indices[end..]
        .iter()
        .map(|&i| &s.rows[i])
        .take_while(|row| row.line < next)
        .find(|row| in_segment(row))
        .and_then(|row| Some((row.time?, Pose::read(row)?)));

    match (before, after) {
        (Some((t0, p0)), Some((t1, p1))) if t1 > t0 + 1e-6 => {
            let u = ((t - t0) / (t1 - t0)).clamp(0.0, 1.0) as f32;
            let dh = (p1.h - p0.h + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU)
                - std::f32::consts::PI;
            Some(Pose {
                x: p0.x + (p1.x - p0.x) * u,
                y: p0.y + (p1.y - p0.y) * u,
                h: p0.h + dh * u,
            })
        }
        (Some((_, p0)), _) => Some(p0),
        (None, _) => None,
    }
}

pub fn registered_estimate(s: &Session, t: f64) -> Option<Pose> {
    let reg = s.latest("LOCALIZATION_REGISTER", t)?;
    ["ROBOT_POSE [source=robot]", "MOTION_STEP", "PATH_TICK"]
        .into_iter()
        .find_map(|key| field_interp(s, key, t, reg))
}

pub fn estimate_at(s: &Session, t: f64) -> Option<Pose> {
    let Some(reg) = s.latest("LOCALIZATION_REGISTER", t) else {
        return Source::Camera.at(s, t).or_else(|| Source::Fusion.at(s, t));
    };
    registered_estimate(s, t).or_else(|| Pose::read_start(reg))
}
