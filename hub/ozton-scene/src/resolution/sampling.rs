use super::*;

impl Query<'_> {
    pub fn time(&self) -> f64 {
        self.latest
            .map_or(self.seconds, |v| v.truth.time_us as f64 * 1e-6)
    }

    pub(super) fn session(&self) -> Result<&Session, Missing> {
        self.session.ok_or(Missing::NoRecord)
    }

    pub fn estimate(&self) -> Value<Pose> {
        let s = self.session()?;
        let read = |src| pose::estimate(s, self.time(), self.policy, src);
        match self.primary {
            Primary::Camera => read(Some(Source::Camera)),
            Primary::Fusion => read(Some(Source::Fusion)),
            Primary::Firmware => read(None),
            _ if s.latest("LOCALIZATION_REGISTER", self.time()).is_some() => read(None),
            _ => read(Some(Source::Camera)).or_else(|reason| {
                read(Some(Source::Fusion))
                    .map_err(|e| if e == Missing::NoRecord { reason } else { e })
            }),
        }
    }

    /// Metadata consumers need no mesh, body, score or piece decoding.
    pub fn primary_pose(&self) -> Value<Pose> {
        let truth = self.truth();
        let estimate = self.estimate();
        self.select(&truth, &estimate, &self.prediction(&estimate))
    }

    pub(super) fn prediction(&self, estimate: &Value<Pose>) -> Value<Pose> {
        if self.policy != Policy::Predicted {
            return Err(Missing::Policy);
        }
        let sample = estimate.as_ref().map_err(|e| *e)?;
        pose::predict(self.session()?, self.time(), sample, self.bounds)
    }

    pub(super) fn select(
        &self,
        truth: &Value<SessionTruth>,
        estimate: &Value<Pose>,
        prediction: &Value<Pose>,
    ) -> Value<Pose> {
        if self.primary == Primary::Truth || self.primary == Primary::Auto && truth.is_ok() {
            let t = truth.as_ref().map_err(|e| *e)?;
            let p = t.value.pose;
            return Ok(Sample {
                value: Pose {
                    x: p.x,
                    y: p.y,
                    h: p.heading,
                },
                evidence: t.evidence.clone(),
            });
        }
        prediction.clone().or_else(|_| estimate.clone())
    }

    pub fn truth(&self) -> Value<SessionTruth> {
        if let Some(live) = self.latest {
            let p = live.truth;
            return Ok(Sample {
                value: SessionTruth {
                    pose: p.into(),
                    colliding: p.colliding,
                    v_right_mps: p.vx_mps as f32,
                    v_fwd_mps: p.vy_mps as f32,
                    omega_radps: p.omega_radps as f32,
                    slip_left_mps: p.slip_left_mps as f32,
                    slip_right_mps: p.slip_right_mps as f32,
                },
                evidence: Evidence::live(simulation::TRUTH_POSE_STREAM),
            });
        }
        pose::truth(self.session()?, self.time(), self.policy)
    }

    pub(super) fn reference(&self) -> Value<Pose> {
        let key = "LOCALIZATION_REGISTER";
        let row = self
            .session()?
            .latest(key, self.time())
            .ok_or(Missing::NoRecord)?;
        Ok(Sample {
            value: Pose::read_start(row).ok_or(Missing::Invalid)?,
            evidence: Evidence::recorded(key, row, self.time()),
        })
    }

    pub(crate) fn batch<T>(
        &self,
        key: &'static str,
        read: fn(&Session, f64) -> Option<T>,
    ) -> Value<T> {
        let s = self.session()?;
        let t = self.time();
        let row = evidence::Window::at(s, key, t, Policy::Observed)?.before;
        let value = read(s, t).ok_or(Missing::Invalid)?;
        let mut evidence = Evidence::recorded(key, row, t);
        let count = row.num("chunks").ok_or(Missing::Invalid)? as usize;
        if count > 1 {
            let indices = &s.streams[key];
            let end = indices.partition_point(|&i| s.rows[i].time.is_some_and(|v| v <= t));
            evidence.records = indices[end - count..end]
                .iter()
                .map(|&i| Record::from_row(&s.rows[i]))
                .collect();
        }
        Ok(Sample { value, evidence })
    }
}
