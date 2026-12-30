use super::*;

#[derive(Default)]
pub(super) struct StageProgress {
    best: Option<f64>,
    stalled: Duration,
}

impl StageProgress {
    pub(super) fn update(
        &mut self,
        objective: Option<f64>,
        ready: bool,
        dt: Duration,
        threshold: f64,
        timeout: Duration,
    ) -> bool {
        if ready {
            self.stalled = Duration::ZERO;
            return false;
        }
        let Some(value) = objective.filter(|v| v.is_finite()) else {
            return false;
        };
        let improved = match self.best {
            None => {
                self.best = Some(value);
                true
            }
            Some(best) if value < best - threshold => {
                self.best = Some(value);
                true
            }
            Some(_) => false,
        };
        if improved {
            self.stalled = Duration::ZERO;
            false
        } else {
            self.stalled = self.stalled.saturating_add(dt);
            self.stalled >= timeout
        }
    }
}

pub(super) fn target_objective(
    target: &DifferentialTarget,
    controller: &DifferentialFeedback,
    feedback: Feedback,
    heading_weight: f64,
) -> Option<f64> {
    match target {
        DifferentialTarget::TurnBy { sweep, .. } => Some(controller.remaining_turn(*sweep).abs()),
        DifferentialTarget::Turn { heading } | DifferentialTarget::Swing { heading, .. } => {
            Some(wrap_heading(*heading - feedback.pose.heading).value.abs())
        }
        DifferentialTarget::TurnToPoint { target } => {
            let delta = *target - feedback.pose.position;
            Some(
                wrap_heading(bearing(delta) - feedback.pose.heading)
                    .value
                    .abs(),
            )
        }
        DifferentialTarget::DriveToPoint { target, .. } => {
            Some(feedback.pose.position.distance(*target))
        }
        DifferentialTarget::DriveToPose { target, .. } => {
            let dist = feedback.pose.position.distance(target.position);
            let hdg = wrap_heading(target.heading - feedback.pose.heading)
                .value
                .abs();
            Some(dist + heading_weight * hdg)
        }
        DifferentialTarget::DriveDistance { .. } => {
            controller.remaining_stopping_distance(target, feedback)
        }
        DifferentialTarget::DriveArc { .. } => None,
    }
}

pub(super) fn target_progress_threshold(target: &DifferentialTarget, config: MotionConfig) -> f64 {
    match target {
        DifferentialTarget::Turn { .. }
        | DifferentialTarget::TurnBy { .. }
        | DifferentialTarget::TurnToPoint { .. }
        | DifferentialTarget::Swing { .. } => config.path.progress_heading.value,
        _ => config.path.progress_distance.value,
    }
}
