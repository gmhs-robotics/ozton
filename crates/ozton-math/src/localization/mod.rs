//! Device-independent localization.

pub mod ekf;
pub mod mcl;
pub mod odometry {
    //! Tracking-wheel correction relative to The Origin in the right/forward frame.
    use glam::DVec2;
    use uom::si::f64::{Angle, Length};

    use crate::geometry::BodyDelta;

    /// Forward wheel: (forward-positive travel, X-right position from The Origin).
    /// Lateral wheel: (right-positive travel, Y-forward position from The Origin).
    /// Pure CCW rotation produces forward travel X·yaw and right travel -Y·yaw.
    pub fn body_delta(
        forward: (Length, Length),
        lateral: Option<(Length, Length)>,
        heading: Angle,
    ) -> BodyDelta {
        BodyDelta {
            translation: DVec2::new(
                lateral.map_or(0.0, |(travel, offset)| {
                    travel.value + offset.value * heading.value
                }),
                forward.0.value - forward.1.value * heading.value,
            ),
            heading,
        }
    }
}
pub use mcl::{Mcl, MclConfig};
pub mod range;
pub mod surface;

pub mod wheel_fit {
    //! Least-squares body motion from projected wheel travel.
    use glam::{DMat2, DMat3, DVec2, DVec3};
    use uom::si::f64::Angle;

    use crate::geometry::BodyDelta;
    const RANK_TOLERANCE: f64 = 1e-9;

    /// Solve observations in the right/forward frame with an optional known yaw.
    pub fn fit_wheel_motion(
        observations: impl Iterator<Item = (DVec3, f64)> + Clone,
        yaw: Option<Angle>,
        partial: bool,
    ) -> Option<BodyDelta> {
        fit_wheel_motion_with_variance(observations, yaw, partial).map(|(delta, _)| delta)
    }

    /// With each row divided by its measurement standard deviation the
    /// inverse normal matrix gives the covariance of the fitted motion.
    /// Return just the forward element used by the signed travel state.
    pub fn fit_wheel_motion_with_variance(
        observations: impl Iterator<Item = (DVec3, f64)> + Clone,
        yaw: Option<Angle>,
        partial: bool,
    ) -> Option<(BodyDelta, f64)> {
        fit_wheel_motion_with_process_noise(
            observations.map(|(row, travel)| (row, travel, 1.0)),
            yaw,
            partial,
        )
    }

    /// Fit whitened rows using the full measurement uncertainty. The third
    /// component is the fraction of each row's variance that accumulates as
    /// independent process noise in signed forward travel.
    pub fn fit_wheel_motion_with_process_noise(
        observations: impl Iterator<Item = (DVec3, f64, f64)> + Clone,
        yaw: Option<Angle>,
        partial: bool,
    ) -> Option<(BodyDelta, f64)> {
        let yaw_scale = if yaw.is_some() {
            1.0
        } else {
            let scale = observations
                .clone()
                .map(|(row, _, _)| row.z.abs())
                .fold(0.0, f64::max);
            if scale > 0.0 { scale } else { 1.0 }
        };
        let mut normal = DMat3::ZERO;
        let mut rhs = DVec3::ZERO;
        let observations = observations.map(|(mut row, mut travel, fraction)| {
            if let Some(yaw) = yaw {
                travel -= row.z * yaw.value;
                row.z = 0.0;
            } else {
                row.z /= yaw_scale;
            }
            (row, travel, fraction)
        });
        for (row, travel, _) in observations.clone() {
            normal.x_axis += row * row.x;
            normal.y_axis += row * row.y;
            normal.z_axis += row * row.z;
            rhs += row * travel;
        }
        // Propagate each independent error through the same least-squares
        // weights that determined the forward displacement.
        let forward_variance = |sensitivity: DVec3| {
            observations
                .map(|(row, _, fraction)| {
                    let gain = row.dot(sensitivity);
                    gain * gain * fraction
                })
                .sum()
        };

        let [xx, yy, zz] = [normal.x_axis.x, normal.y_axis.y, normal.z_axis.z];
        let translation = DMat2::from_cols(normal.x_axis.truncate(), normal.y_axis.truncate());
        let planar_determinant = translation.determinant();
        let full_planar_rank = planar_determinant > RANK_TOLERANCE * xx * yy;
        let solve_planar = |rhs: DVec2| {
            DVec2::new(
                yy * rhs.x - translation.y_axis.x * rhs.y,
                xx * rhs.y - translation.x_axis.y * rhs.x,
            ) / planar_determinant
        };
        if let Some(heading) = yaw {
            if full_planar_rank {
                return Some((
                    BodyDelta {
                        translation: solve_planar(rhs.truncate()),
                        heading,
                    },
                    forward_variance(solve_planar(DVec2::Y).extend(0.0)),
                ));
            }
        } else if normal.determinant() > RANK_TOLERANCE * xx * yy * zz {
            let covariance = normal.inverse();
            let result = covariance * rhs;
            return Some((
                BodyDelta {
                    translation: result.truncate(),
                    heading: crate::qty!((result.z / yaw_scale) rad),
                },
                forward_variance(covariance.y_axis),
            ));
        }

        if !partial {
            return None;
        }
        let mut heading_sensitivity = DVec3::ZERO;
        let heading = if let Some(heading) = yaw {
            heading.value
        } else if !full_planar_rank {
            // For parallel wheels, a difference in lever arms can still resolve yaw.
            let (along, cross, axis) = if xx >= yy {
                (xx, normal.z_axis.x, DVec3::X)
            } else {
                (yy, normal.z_axis.y, DVec3::Y)
            };
            let determinant = along * zz - cross * cross;
            if determinant > RANK_TOLERANCE * along * zz {
                heading_sensitivity = (along * DVec3::Z - cross * axis) / determinant;
                heading_sensitivity.dot(rhs) / yaw_scale
            } else if along == 0.0 && zz > 0.0 {
                rhs.z / zz / yaw_scale
            } else {
                0.0
            }
        } else {
            0.0
        };

        let rhs = rhs.truncate() - normal.z_axis.truncate() * (heading * yaw_scale);
        let (planar, variance) = if full_planar_rank {
            (
                solve_planar(rhs),
                forward_variance(solve_planar(DVec2::Y).extend(0.0)),
            )
        } else {
            // The pseudoinverse of a rank-one normal matrix preserves the
            // measured component and contributes zero on the unobserved axis.
            let trace = xx + yy;
            if trace > RANK_TOLERANCE {
                let sensitivity = (DVec3::Y - normal.z_axis.y * heading_sensitivity) / trace;
                (rhs / trace, forward_variance(sensitivity))
            } else {
                (DVec2::ZERO, 0.0)
            }
        };
        (planar.is_finite() && heading.is_finite()).then_some((
            BodyDelta {
                translation: planar,
                heading: crate::qty!((heading) rad),
            },
            variance,
        ))
    }
}

pub mod observation;
