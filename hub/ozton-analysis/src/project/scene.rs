use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Config {
    pub width_m: f32,
    pub length_m: f32,
    pub robot_width_m: f32,
    pub robot_length_m: f32,
    pub robot_height_m: f32,
    pub robot_center_right_m: f32,
    pub robot_center_forward_m: f32,
    pub clockwise_heading: bool,
    #[serde(alias = "override_goals")]
    pub game_fixtures: bool,
    pub sensors: BTreeMap<String, Mount>,
    pub obstacles: Vec<Obstacle>,
    pub asset_dir: Option<String>,
    pub initial_objects: bool,
    pub range_max_age_s: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Mount {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub port: Option<u8>,
    pub right_m: f32,
    pub forward_m: f32,
    pub bearing_deg: f32,
    pub height_m: f32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Obstacle {
    pub x_m: f32,
    pub y_m: f32,
    pub width_m: f32,
    pub length_m: f32,
    pub height_m: f32,
}

impl Default for Config {
    fn default() -> Self {
        let [w, h] = ozton_simulator::games::ProjectGame::default().half_extents_m();
        Self {
            width_m: (2. * w) as f32,
            length_m: (2. * h) as f32,
            robot_width_m: 0.38,
            robot_length_m: 0.38,
            robot_height_m: 0.35,
            robot_center_right_m: 0.0,
            robot_center_forward_m: 0.0,
            clockwise_heading: false,
            game_fixtures: true,
            sensors: BTreeMap::new(),
            obstacles: Vec::new(),
            asset_dir: None,
            initial_objects: true,
            range_max_age_s: 0.5,
        }
    }
}

impl Config {
    pub fn set_game(&mut self, game: ozton_simulator::games::ProjectGame) {
        [self.width_m, self.length_m] = game.half_extents_m().map(|v| (2. * v) as f32);
        self.game_fixtures = true;
        self.initial_objects = true;
    }

    pub fn validate(&self) -> Result<(), crate::AnalysisError> {
        if ![
            self.width_m,
            self.length_m,
            self.robot_width_m,
            self.robot_length_m,
            self.robot_height_m,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
        {
            return Err("Scene dimensions must be positive and finite".into());
        }
        if ![self.robot_center_right_m, self.robot_center_forward_m]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err("Non-finite chassis reference offset".into());
        }
        if !self.range_max_age_s.is_finite() || self.range_max_age_s <= 0.0 {
            return Err("Range age must be positive".into());
        }
        for (index, m) in &self.sensors {
            if index.parse::<u32>().is_err()
                || ![m.right_m, m.forward_m, m.bearing_deg, m.height_m]
                    .iter()
                    .all(|v| v.is_finite())
                || m.height_m < 0.0
            {
                return Err(format!("Invalid sensor mount {index}").into());
            }
        }
        for o in &self.obstacles {
            if ![o.x_m, o.y_m, o.width_m, o.length_m, o.height_m]
                .iter()
                .all(|v| v.is_finite())
                || [o.width_m, o.length_m, o.height_m]
                    .iter()
                    .any(|v| *v <= 0.0)
            {
                return Err("Invalid obstacle dimensions".into());
            }
        }
        Ok(())
    }
}
