//! Route-owned acceptance criteria. Completion alone cannot establish task success.
use super::*;

#[derive(Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Goal {
    position: Option<Position>,
    heading: Option<Heading>,
    max_collision_s: Option<f64>,
    deadline_s: Option<f64>,
    minimum_score: Option<Score>,
}
#[derive(Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
struct Position {
    x_m: f64,
    y_m: f64,
    tolerance_m: f64,
}
#[derive(Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
struct Heading {
    deg: f64,
    tolerance_deg: f64,
}
#[derive(Deserialize, serde::Serialize)]
#[serde(rename_all = "snake_case")]
enum Score {
    Red(i32),
    Blue(i32),
    Skills(i32),
}

impl Goal {
    pub(super) fn read(root: &Path) -> Result<BTreeMap<String, Self>, RunError> {
        let path = root.join("sim-goals.json");
        if !path.try_exists()? {
            return Ok(BTreeMap::new());
        }
        let entries: BTreeMap<String, Self> = serde_json::from_slice(&std::fs::read(path)?)
            .map_err(|e| RunError::Sim(format!("sim-goals.json: {e}")))?;
        Ok(entries)
    }

    pub(super) fn validate(&self, route: &str) -> Result<(), RunError> {
        let g = self;
        if (g.position.is_none()
            && g.heading.is_none()
            && g.max_collision_s.is_none()
            && g.deadline_s.is_none()
            && g.minimum_score.is_none())
            || g.position.as_ref().is_some_and(|p| p.tolerance_m < 0.)
            || g.heading
                .as_ref()
                .is_some_and(|h| !(0.0..=180.).contains(&h.tolerance_deg))
            || g.max_collision_s.is_some_and(|x| x < 0.)
            || g.deadline_s.is_some_and(|x| x <= 0.)
        {
            return Err(RunError::Sim(format!(
                "invalid acceptance criteria for {route}"
            )));
        }
        Ok(())
    }

    pub(super) fn evaluate(&self, o: &mut RolloutOutcome) {
        let mut failures = Vec::new();
        if !o.completed {
            failures.push("incomplete");
        }
        if let Some(p) = &self.position
            && o.final_pose
                .is_none_or(|[x, y, _]| (x - p.x_m).hypot(y - p.y_m) > p.tolerance_m)
        {
            failures.push("position");
        }
        if let Some(h) = &self.heading
            && o.final_pose.is_none_or(|[_, _, angle]| {
                ((angle - h.deg + 180.).rem_euclid(360.) - 180.).abs() > h.tolerance_deg
            })
        {
            failures.push("heading");
        }
        if self.deadline_s.is_some_and(|t| o.duration_s > t) {
            failures.push("deadline");
        }
        if self.max_collision_s.is_some_and(|t| o.collision_time_s > t) {
            failures.push("collision");
        }
        if let Some(min) = &self.minimum_score
            && o.score.as_ref().is_none_or(|s| match min {
                Score::Red(n) => s.red_score < *n,
                Score::Blue(n) => s.blue_score < *n,
                Score::Skills(n) => s.skills_score < *n,
            })
        {
            failures.push("score");
        }
        o.success = Some(failures.is_empty());
        o.failed_criteria = failures.into_iter().map(String::from).collect();
    }
}

pub(super) fn success_rate(outcomes: &[RolloutOutcome]) -> Option<f64> {
    let mut results = outcomes.iter().filter_map(|o| o.success).peekable();
    results.peek()?;
    let (wins, n) = results.fold((0, 0), |(w, n), s| (w + u32::from(s), n + 1));
    Some(f64::from(wins) / f64::from(n))
}
