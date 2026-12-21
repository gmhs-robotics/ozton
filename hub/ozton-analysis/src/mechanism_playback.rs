//! Sample recorded mechanism coordinates on the replay timeline.
use ozton_diagnostics::wire::{JointPosition, JointSource, JointUnit};

use crate::log::{Row, Session};

const MAX_GAP_S: f64 = 0.25;
const PREFIX: &str = "JOINT_POSITION [";

pub fn has_joints(session: &Session) -> bool {
    session
        .streams
        .range(PREFIX.to_owned()..)
        .next()
        .is_some_and(|(stream, _)| stream.starts_with(PREFIX))
}

/// Sample each mechanism stream independently. Interpolate between nearby
/// measurements and otherwise hold only while the preceding sample is fresh.
pub fn at(session: &Session, time: f64) -> impl Iterator<Item = JointPosition<'_>> {
    session
        .streams
        .range(PREFIX.to_owned()..)
        .take_while(|(stream, _)| stream.starts_with(PREFIX))
        .filter_map(move |(_, indices)| {
            let (before, after) = session.surrounding(indices, time);
            let before = before?;
            let before_at = before.time?;
            let age = time - before_at;
            if age > MAX_GAP_S {
                return None;
            }
            let mut joint = read_joint(before)?;
            if age == 0.0 {
                return Some(joint);
            }
            let Some(next) = after else {
                return Some(joint);
            };
            let span = next.time? - before_at;
            if span > MAX_GAP_S {
                return Some(joint);
            }
            if let Some(next) = read_joint(next).filter(|next| next.unit == joint.unit) {
                let fraction = age / span;
                let lerp = |before, after| before * (1.0 - fraction) + after * fraction;
                joint.position = lerp(joint.position, next.position);
                joint.velocity = joint
                    .velocity
                    .zip(next.velocity)
                    .map(|(before, after)| lerp(before, after));
            }
            Some(joint)
        })
}

fn read_joint(row: &Row) -> Option<JointPosition<'_>> {
    let source = match row.text("source") {
        "robot" => JointSource::Robot,
        "simulation" => JointSource::Simulation,
        _ => return None,
    };
    let unit = match row.text("unit") {
        "m" => JointUnit::Metres,
        "rad" => JointUnit::Radians,
        _ => return None,
    };
    let name = row.text("name");
    if name.is_empty() {
        return None;
    }
    Some(JointPosition {
        source,
        name,
        unit,
        position: row
            .num("position")
            .filter(|value| (*value as f32).is_finite())?,
        velocity: row
            .num("velocity")
            .filter(|value| (*value as f32).is_finite()),
    })
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use ozton_diagnostics::wire::FILE_HEADER;

    use super::*;

    fn session(samples: &[(u64, JointPosition<'_>)]) -> Session {
        let mut recording = FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        for &(ms, joint) in samples {
            joint.encode(&mut frame, Duration::from_millis(ms)).unwrap();
            recording.extend_from_slice(&frame);
        }
        crate::log::parse(recording.as_slice()).unwrap().remove(0)
    }

    fn lift(position: f64, velocity: Option<f64>) -> JointPosition<'static> {
        JointPosition {
            source: JointSource::Robot,
            name: "lift",
            unit: JointUnit::Metres,
            position,
            velocity,
        }
    }

    #[test]
    fn samples_at_the_playhead_without_mixing_producers() {
        let simulation = JointPosition {
            source: JointSource::Simulation,
            ..lift(0.75, None)
        };
        let session = session(&[
            (100, lift(0.0, Some(0.0))),
            (125, simulation),
            (140, lift(0.125, Some(1.0))),
            (140, lift(0.25, Some(2.0))),
            (180, lift(0.5, None)),
        ]);
        assert!(at(&session, -0.01).next().is_none());
        let halfway: Vec<_> = at(&session, 0.020).collect();
        assert_eq!(halfway.len(), 1);
        assert_eq!(halfway[0].position, 0.125);
        assert_eq!(halfway[0].velocity, Some(1.0));
        let exact: Vec<_> = at(&session, 0.040).collect();
        assert_eq!(
            (exact[0].source, exact[0].position),
            (JointSource::Robot, 0.25)
        );
        assert_eq!(
            (exact[1].source, exact[1].position),
            (JointSource::Simulation, 0.75)
        );
        assert_eq!(at(&session, 0.060).next().unwrap().velocity, None);
    }

    #[test]
    fn expires_old_measurements_and_never_interpolates_between_different_units() {
        let changed_unit = JointPosition {
            unit: JointUnit::Radians,
            ..lift(1.0, None)
        };
        let session = session(&[
            (0, lift(0.25, None)),
            (40, changed_unit),
            (
                600,
                JointPosition {
                    position: 2.0,
                    ..changed_unit
                },
            ),
        ]);
        let held = at(&session, 0.020).next().unwrap();
        assert_eq!((held.position, held.unit), (0.25, JointUnit::Metres));
        assert_eq!(at(&session, 0.080).next().unwrap().position, 1.0);
        assert!(at(&session, 0.400).next().is_none());
        assert_eq!(at(&session, 0.600).next().unwrap().position, 2.0);
        assert!(at(&session, 0.860).next().is_none());
    }
}
