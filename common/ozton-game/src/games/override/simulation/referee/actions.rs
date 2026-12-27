//! Manual and behavior-driven releases share the same per-match stock.
use super::*;

impl Referee for Judge {
    fn observe_frame(&mut self, frame: &Frame<'_>) {
        crate::Referee::observe(self, frame);
    }
    fn score_frame(&self, f: &Frame<'_>, auton: bool) -> crate::simulation::field::ScoreRecord {
        let mut score = Self::score(f, auton);
        crate::Referee::adjudicate(self, f, &mut score);
        score.into()
    }
    fn slides(&self, field: &FieldSpec) -> Vec<SlideSpec> {
        loaders::slides(field)
    }
    fn slide_target(&self, index: usize) -> f64 {
        self.stock.target(index)
    }
    fn action(
        &mut self,
        id: &str,
        f: &Frame,
    ) -> Result<Option<Release>, crate::simulation::GameError> {
        let result = self.stock.command(id, f);
        if let Err(e) = &result {
            self.stock.last = Some(e.to_string());
        }
        result
    }
    fn behavior(
        &mut self,
        item: &serde_json::Value,
        velocity: Option<[f64; 3]>,
        stress: bool,
        f: &Frame<'_>,
    ) -> Result<Release, crate::simulation::GameError> {
        self.stock.behavior(item, velocity, stress, f)
    }
    fn pending(&self, f: &Frame) -> Option<Release> {
        self.stock.pending(f)
    }
    fn released(&mut self, r: &Release, time: f64, result: Result<(), &dyn std::error::Error>) {
        self.stock.released(r.source, time, result);
    }
}
