use ozton_math::localization::observation::PoseObservation;

use super::*;

impl<'a, E: PoseEstimator> Localizer<'a, E> {
    /// Update from cumulative observations, with one caller-supplied body-motion model.
    /// The model runs only after two valid, consecutive timestamps are available.
    pub fn update(
        &mut self,
        raw: Snapshot,
        observations: &[Option<RangeObservation>],
        rates: MotionObservations,
        motion: impl FnOnce(Snapshot, Snapshot) -> BodyDelta,
    ) -> Result<Update, Fault> {
        self.update_weighted(raw, observations, &[], rates, |before, after, config| {
            let delta = motion(before, after);
            (
                delta,
                config.drive_variance_per_meter * delta.translation.y.abs(),
            )
        })
    }

    pub(crate) fn update_weighted(
        &mut self,
        raw: Snapshot,
        observations: &[Option<RangeObservation>],
        fixes: &[PoseObservation],
        rates: MotionObservations,
        motion: impl FnOnce(Snapshot, Snapshot, VelocityConfig) -> (BodyDelta, f64),
    ) -> Result<Update, Fault> {
        let result = self.update_inner(raw, observations, fixes, rates, motion);
        if result
            .as_ref()
            .is_err_and(|fault| !matches!(fault, Fault::Initializing))
        {
            self.invalidate_pose();
        }
        result
    }

    fn update_inner(
        &mut self,
        raw: Snapshot,
        observations: &[Option<RangeObservation>],
        fixes: &[PoseObservation],
        rates: MotionObservations,
        motion: impl FnOnce(Snapshot, Snapshot, VelocityConfig) -> (BodyDelta, f64),
    ) -> Result<Update, Fault> {
        let Some(previous) = self.previous else {
            self.previous = Some(raw);
            self.history.record(raw.time, self.odometry);
            return Err(Fault::Initializing);
        };
        let dt = raw
            .time
            .checked_sub(previous.time)
            .filter(|dt| !dt.is_zero())
            .ok_or(Fault::Time)?;
        self.previous = Some(raw);
        if dt > self.config.maximum_gap {
            self.forward_velocity = 0.0;
            self.angular_velocity = 0.0;
            return Err(Fault::Time);
        }
        let (movement, travel_variance) = motion(previous, raw, self.velocity.config);
        let seconds = dt.as_secs_f64();
        let odometry = self.odometry.integrate(movement);
        let predicted = if self.pose == self.odometry {
            odometry
        } else {
            self.pose.integrate(movement)
        };
        let predicted = self
            .contact
            .map_or(predicted, |contact| contact.project(predicted));
        // Odometry and an uncorrected filter share the same pose in the common
        // path. Reuse integration rather than evaluating the same trig again.
        let filter_prediction = if !self.corrections_enabled || self.filter_pose == self.pose {
            predicted
        } else {
            self.filter_pose.integrate(movement)
        };
        let filter_prediction = self.contact.map_or(filter_prediction, |contact| {
            contact.project(filter_prediction)
        });

        if !travel_variance.is_finite()
            || travel_variance < 0.0
            || !odometry.is_finite()
            || !predicted.is_finite()
            || !filter_prediction.is_finite()
            || (self.corrections_enabled
                && !self
                    .filter
                    .predict_with_travel(movement, seconds, travel_variance))
        {
            return Err(Fault::InvalidEstimate);
        }
        self.odometry = odometry;
        self.history.record(raw.time, odometry);
        let mut reports = [None; MAX_RANGES];
        let mut aligned = [RangeSensorConfig::new(Pose::default()); MAX_RANGES];
        aligned[..self.sensors.len()].copy_from_slice(&self.sensors);
        let (checking_pose, active_ranges) = if self.reset.is_some() {
            (predicted, self.range_masks.reset())
        } else {
            (filter_prediction, self.filter_ranges)
        };
        if self.corrections_enabled && active_ranges != 0 {
            let range_tick = RangeTick {
                pose: checking_pose,
                now: raw.time,
            };
            for (index, sensor) in self.sensors.iter().copied().enumerate() {
                if active_ranges & (1 << index) == 0 {
                    continue;
                }
                let observation = observations.get(index).copied().flatten();
                // Duplicate packets are rejected by inspect regardless of alignment.
                // Avoid history search and two rotations at the faster odometry rate.
                let mount = observation
                    .filter(|sample| {
                        self.range_times[index].is_none_or(|last| sample.timestamp > last)
                    })
                    .and_then(|sample| {
                        self.history
                            .sensor_mount(sample.timestamp, odometry, sensor.mount)
                    });
                if let Some(mount) = mount {
                    aligned[index].mount = mount;
                }
                reports[index] = Some(inspect(
                    range_tick,
                    &self.map,
                    aligned[index],
                    observation,
                    &mut self.range_times[index],
                    mount.is_some(),
                ));
            }
        }
        let external = !fixes.is_empty()
            || reports
                .iter()
                .flatten()
                .any(|report| report.constraint.is_ok());
        let mut correction = Correction::None;
        let mut candidate = None;
        let mut distance_reset = false;
        let mut distance_reset_axes = 0;
        let mut reset_status = DistanceReset::Idle;
        self.pose = predicted;
        self.filter_pose = filter_prediction;
        let mut travel_correction = 0.0;
        if self.reset.is_none() && self.corrections_enabled {
            let prior = self.filter.travel_error();
            candidate = self.filter.observe(Observations {
                predicted: filter_prediction,
                fixes,
                sensors: &aligned[..self.sensors.len()],
                reports: &reports,
                map: &self.map,
            });
            if let Some(estimate) = candidate {
                let estimate = self
                    .contact
                    .map_or(estimate, |contact| contact.project(estimate));
                self.filter_pose = estimate;
                if self.config.shadow {
                    correction = Correction::Shadow;
                } else {
                    self.pose = estimate;
                    travel_correction = self.filter.travel_error() - prior;
                    correction = Correction::Accepted;
                }
            } else if external && self.filter.corrects_pose() {
                correction = Correction::Rejected;
            }
        }
        let mut fused = movement;
        fused.translation.y += travel_correction;
        self.forward_travel += fused.translation.y;
        let mut rates = rates;
        rates.forward_rate = rates
            .forward_rate
            .map(|rate| rate + travel_correction / seconds);
        let rate_variance =
            if self.corrections_enabled && !self.config.shadow && self.filter.corrects_pose() {
                travel_variance / seconds.powi(2)
            } else {
                0.0
            };
        let [lateral_velocity, forward_velocity, angular_velocity] =
            self.velocity.update(fused, seconds, rates, rate_variance);
        self.forward_velocity = forward_velocity;
        self.angular_velocity = angular_velocity;
        if let Some(reset) = &mut self.reset {
            match reset.update(
                ResetTick {
                    time: raw.time,
                    pose: predicted,
                    forward_velocity: self.forward_velocity,
                    lateral_velocity,
                    angular_velocity: self.angular_velocity,
                },
                &self.map,
                &self.sensors,
                &reports,
                self.dsr_config,
            ) {
                ResetResult::Waiting => reset_status = DistanceReset::Waiting,
                ResetResult::Applied(pose, axes) => {
                    let pose = self.contact.map_or(pose, |contact| contact.project(pose));
                    distance_reset_axes = axes;
                    reset_status = DistanceReset::Applied { axes };
                    self.reset = None;
                    self.filter.reset(pose);
                    self.filter.set_contact_constraint(self.contact);
                    self.pose = pose;
                    self.filter_pose = pose;
                    candidate = Some(pose);
                    distance_reset = true;
                    correction = Correction::Accepted;
                }
                ResetResult::Rejected => {
                    // A runner retries until its deadline. Retain the requested
                    // axis rank across rejected collections; its ordinary repeat
                    // request must not downgrade a full reset to one axis.
                    reset.restart();
                    reset_status = DistanceReset::Rejected;
                    correction = Correction::Rejected;
                }
            }
        }
        Ok(Update {
            raw,
            odometry,
            predicted,
            pose: self.pose,
            candidate,
            correction,
            distance_reset,
            distance_reset_axes,
            reset: reset_status,
            forward_velocity: self.forward_velocity,
            lateral_velocity,
            angular_velocity: self.angular_velocity,
            ranges: reports,
        })
    }
}
