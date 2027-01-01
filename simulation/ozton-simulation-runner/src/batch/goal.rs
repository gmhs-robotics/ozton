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
    // A neutral fixture can leave points unchanged after a valid placement.
    // Counter names belong to the selected game's recorded score state.
    State(BTreeMap<String, u64>),
}

impl Score {
    fn met(&self, score: &ScoreRecord) -> bool {
        match self {
            Self::Red(n) => score.red_score >= *n,
            Self::Blue(n) => score.blue_score >= *n,
            Self::Skills(n) => score.skills_score >= *n,
            Self::State(counts) => counts.iter().all(|(name, minimum)| {
                score
                    .state
                    .get(name)
                    .and_then(serde_json::Value::as_u64)
                    .is_some_and(|value| value >= *minimum)
            }),
        }
    }
}

impl Goal {
    pub(super) fn read(root: &Path) -> Result<BTreeMap<String, Self>, RunError> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Test {
            routine: String,
            expect: Goal,
        }
        let directory = root.join("tests/simulation");
        let mut goals = BTreeMap::new();
        if directory.try_exists()? {
            for entry in std::fs::read_dir(directory)? {
                let path = entry?.path();
                if path.extension().is_none_or(|ext| ext != "toml") {
                    continue;
                }
                let test: Test = toml::from_str(&std::fs::read_to_string(&path)?)
                    .map_err(|error| RunError::Sim(format!("{}: {error}", path.display())))?;
                test.expect.validate(&test.routine)?;
                if goals.insert(test.routine, test.expect).is_some() {
                    return Err(RunError::Sim("Duplicate route goal".into()));
                }
            }
        }
        Ok(goals)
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
            || matches!(
                &g.minimum_score,
                Some(Score::State(counts)) if counts.is_empty()
                    || counts.keys().any(|key| key.trim().is_empty())
            )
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
        if self
            .deadline_s
            .is_some_and(|t| o.execution_s.is_none_or(|elapsed| elapsed > t))
        {
            failures.push("deadline");
        }
        if self.max_collision_s.is_some_and(|t| o.collision_time_s > t) {
            failures.push("collision");
        }
        if let Some(min) = &self.minimum_score
            && o.score.as_ref().is_none_or(|s| !min.met(s))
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

#[test]
fn state_minimum_requires_every_counter_from_the_final_score() {
    let goal: Goal = serde_json::from_str(r#"{"minimum_score":{"state":{"a":2,"b":1}}}"#).unwrap();
    goal.validate("test").unwrap();
    let minimum = goal.minimum_score.unwrap();
    let mut score = ScoreRecord::default();
    assert!(!minimum.met(&score));
    for state in [
        serde_json::json!({"a":2}),
        serde_json::json!({"a":1,"b":2}),
        serde_json::json!({"a":"2","b":1}),
    ] {
        score.state = state;
        assert!(!minimum.met(&score));
    }
    score.state = serde_json::json!({"a":3,"b":1});
    assert!(minimum.met(&score));
    let empty: Goal = serde_json::from_str(r#"{"minimum_score":{"state":{}}}"#).unwrap();
    assert!(empty.validate("test").is_err());
}

#[test]
fn deadlines_ignore_startup_settling_and_capture_horizon() {
    use ozton_analysis::route::History;
    use ozton_log::{Value, encode};
    let goal: Goal = serde_json::from_str(r#"{"deadline_s":2}"#).unwrap();
    for (elapsed_ms, passed) in [(2000, true), (2001, false)] {
        let mut rows = Vec::new();
        for (kind, time) in [("ROUTE_START", 500), ("ROUTE_END", 500 + elapsed_ms)] {
            let mut bytes = Vec::new();
            encode(
                &mut bytes,
                kind,
                Some(Duration::from_millis(time)),
                [
                    ("route", Value::Text("same")),
                    ("run_id", Value::Unsigned(1)),
                    ("outcome", Value::Text("completed")),
                ],
            )
            .unwrap();
            let mut decoder = Decoder::default();
            decoder.push(&bytes);
            rows.push(log::Row::from_packet(
                &decoder.next().unwrap(),
                rows.len() + 1,
            ));
        }
        let session = log::Session::from_rows(rows, 0);
        let history = History::read(&session.rows);
        let run = &history.runs[0];
        for horizon in [2.55, 2.75, 30.] {
            let mut outcome = analyze_rollout_capture(
                1,
                "override_match",
                &session,
                &[],
                None,
                Some(run.outcome(&session.rows).to_owned()),
                run.duration_s(&session.rows),
                None,
                horizon,
                None,
                None,
            );
            assert!(outcome.completed);
            assert_eq!(outcome.success, None);
            goal.evaluate(&mut outcome);
            assert_eq!(outcome.success, Some(passed));
            assert_eq!(outcome.duration_s, horizon);
            outcome.execution_s = None;
            goal.evaluate(&mut outcome);
            assert_eq!(outcome.success, Some(false));
        }
    }
}
