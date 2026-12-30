use super::*;

impl DifferentialFeedback {
    /// Geometric arrival for a chained transition; no stationary dwell is required.
    pub(crate) fn transit_reached(
        &self,
        target: DifferentialTarget,
        feedback: Feedback,
        options: DriveOptions,
    ) -> bool {
        let pose = feedback.pose;
        let position = options.position_tolerance.value;
        let angle = options.heading_tolerance.value;
        let facing = |heading| wrap_heading(heading - pose.heading).value.abs() <= angle;
        match target {
            DifferentialTarget::TurnBy { sweep, .. } => self.remaining_turn(sweep).abs() <= angle,
            DifferentialTarget::Turn { heading } | DifferentialTarget::Swing { heading, .. } => {
                facing(heading)
            }
            DifferentialTarget::TurnToPoint { target } => {
                let delta = target - pose.position;
                delta.length() <= position || facing(ozton_math::geometry::bearing(delta))
            }
            DifferentialTarget::DriveToPoint { target, .. } => {
                pose.position.distance(target) <= position
            }
            DifferentialTarget::DriveToPose { target, .. } => {
                pose.position.distance(target.position) <= position && facing(target.heading)
            }
            DifferentialTarget::DriveDistance {
                meters, heading, ..
            } => {
                let travel = self
                    .start_travel
                    .map_or(0.0, |start| feedback.forward_travel.value - start);
                (meters.value - travel).abs() <= position
                    && heading.or(self.start_heading).is_none_or(facing)
            }
            DifferentialTarget::DriveArc { radius, sweep, .. } => {
                let travel = self
                    .start_travel
                    .map_or(0.0, |start| feedback.forward_travel.value - start);
                (radius.value * sweep.value.abs() - travel).abs() <= position
                    && self
                        .start_heading
                        .is_some_and(|start| facing(start + sweep))
            }
        }
    }
}
