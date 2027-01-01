use std::collections::{BTreeMap, BTreeSet};

use super::{
    DescriptionError, invalid,
    transmission::{Shaft, Transmission},
};
use crate::assembly::geometry::{Bounds, Configuration};

pub(super) struct Wheels {
    pub occurrences: BTreeSet<Vec<String>>,
    pub width: f64,
    pub diameter: f64,
    pub drive: BTreeMap<usize, (usize, f64)>,
}

// Ignore numerical roundoff in imported instances of the same part.
fn consistent(value: &mut Option<f64>, next: f64) -> bool {
    let original = *value.get_or_insert(next);
    (original - next).abs() <= 1e-8 * original.abs().max(next.abs())
}

impl Wheels {
    pub fn resolve(
        cad: &Bounds,
        config: &Configuration,
        transmission: &Transmission<'_>,
        powered: &BTreeSet<usize>,
    ) -> Result<Self, DescriptionError> {
        let frame = cad.frame(config);
        let mut centers = [None, None];
        let mut diameter = None;
        let mut drive = BTreeMap::new();
        let mut occurrences = BTreeSet::new();
        for w in &cad.wheels {
            let selected = config.drive_wheels.as_ref().map_or_else(
                || {
                    cad.wheel_contact_z_onshape_m.is_some_and(|ground| {
                        super::super::ground_wheel(w.center_onshape_m[2], w.radius_m, ground)
                    })
                },
                |paths| paths.contains(&w.occurrence),
            );
            if !selected {
                continue;
            }
            let Some(shaft) = transmission.wheel(&w.body_id) else {
                return Err(invalid(format!(
                    "selected wheel {} needs one revolute joint",
                    w.body_id
                )));
            };
            // Passive tracking pods can touch the floor alongside the drive wheels.
            if config.drive_wheels.is_none() && !powered.contains(&shaft.group) {
                continue;
            }
            occurrences.insert(w.occurrence.clone());
            let x = frame.point(w.center_onshape_m)[0];
            let (s, c) = frame.yaw_in_onshape_rad.sin_cos();
            let alignment = w.spin_axis_onshape[0] * c + w.spin_axis_onshape[1] * s;
            if alignment.abs() < 1. - 1e-6 || x == 0. || !x.is_finite() {
                return Err(invalid(
                    "select left and right wheels aligned with the drivetrain axle in Hub",
                ));
            }
            let side = usize::from(x > 0.);
            if !consistent(&mut centers[side], x) {
                return Err(invalid(
                    "drive wheels on one side have different centerlines",
                ));
            }
            if w.radius_m <= 0. || !consistent(&mut diameter, 2. * w.radius_m) {
                return Err(invalid(
                    "selected wheels need one positive rolling diameter",
                ));
            }
            let turns = shaft.ratio * alignment.signum();
            if let Some((prior, ratio)) = drive.insert(shaft.group, (side, turns))
                && (prior != side || !consistent(&mut Some(ratio), turns))
            {
                return Err(invalid("a shaft links incompatible drive wheels"));
            }
        }
        if config
            .drive_wheels
            .as_ref()
            .is_some_and(|paths| paths.len() != occurrences.len())
        {
            return Err(invalid(
                "the Hub wheel selection contains missing occurrences",
            ));
        }
        let ([Some(left), Some(right)], Some(diameter)) = (centers, diameter) else {
            return Err(invalid(
                "select drive wheels on both sides of the drivetrain origin in Hub",
            ));
        };
        Ok(Self {
            occurrences,
            width: right - left,
            diameter,
            drive,
        })
    }

    pub fn tracking_diameter(
        &self,
        cad: &Bounds,
        transmission: &Transmission<'_>,
        sensor: Shaft,
    ) -> Result<Option<f64>, DescriptionError> {
        if self.drive.contains_key(&sensor.group) {
            return Ok(None);
        }
        let mut effective = None;
        for w in &cad.wheels {
            if let Some(wheel) = transmission.wheel(&w.body_id)
                && wheel.group == sensor.group
            {
                let diameter = 2. * w.radius_m * (wheel.ratio / sensor.ratio).abs();
                if diameter <= 0. || !consistent(&mut effective, diameter) {
                    return Err(invalid(
                        "ambiguous wheel travel for a mounted rotation sensor",
                    ));
                }
            }
        }
        Ok(effective)
    }
}
