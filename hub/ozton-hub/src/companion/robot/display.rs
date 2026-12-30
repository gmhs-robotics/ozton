use super::{scene, RobotView};

pub(in crate::companion) struct Display<'a> {
    pub scene: ozton_scene::resolution::Scene<'a>,
    pub world: Option<glam::Mat4>,
    pub layout: scene::FieldLayout,
}

impl RobotView {
    pub(in crate::companion) fn resolve<'a>(
        &'a self,
        live: Option<&'a ozton_simulator::protocol::LiveScene>,
        recording: Option<&'a crate::log::Session>,
        frame: Option<crate::companion::FieldSnapshot>,
        pose: Option<[f32; 3]>,
    ) -> Display<'a> {
        Display::resolve(
            Some(&self.model.reconstruction),
            live,
            recording,
            frame,
            pose,
        )
    }
}

impl<'a> Display<'a> {
    fn resolve(
        model: Option<&'a ozton_scene::reconstruction::Reconstruction>,
        live: Option<&'a ozton_simulator::protocol::LiveScene>,
        recording: Option<&'a crate::log::Session>,
        frame: Option<crate::companion::FieldSnapshot>,
        pose: Option<[f32; 3]>,
    ) -> Self {
        let clockwise = frame.is_some_and(|f| f.clockwise);
        let scene = ozton_scene::resolution::Query {
            entity: frame.map_or(0, |f| f.entity),
            session: recording,
            latest: live,
            seconds: frame.map_or(0., |f| f.seconds),
            policy: frame.map(|f| f.policy).unwrap_or_default(),
            clockwise,
            model,
            ..Default::default()
        }
        .resolve();
        let world = scene.chassis(clockwise).or_else(|| {
            pose.filter(|_| recording.is_none() && live.is_none())
                .map(|[x, y, h]| scene::Pose { x, y, h }.transform(clockwise))
        });
        let layout = frame.map_or_else(
            || {
                if live.is_some() {
                    scene::FieldLayout::Match
                } else {
                    scene::FieldLayout::Empty
                }
            },
            |f| f.layout,
        );
        Display {
            scene,
            world,
            layout,
        }
    }
}

#[test]
fn viewer_pose_cannot_override_recorded_evidence_or_resurrect_stale_data() {
    use std::time::Duration;

    use ozton_log::{PoseMethod, RobotPose};
    use ozton_scene::resolution::{Policy, Query};
    let mut decoder = ozton_log::Decoder::default();
    for ms in [0, 100] {
        let mut bytes = vec![];
        RobotPose::new(PoseMethod::Fused, [ms as f64 / 100., 0.2, 0.7])
            .encode(&mut bytes, Duration::from_millis(ms), [])
            .unwrap();
        decoder.push(&bytes);
    }
    let s = crate::log::Session::from_rows(
        decoder
            .enumerate()
            .map(|(i, p)| crate::log::Row::from_packet(&p, i))
            .collect(),
        0,
    );
    let view = |policy, seconds| crate::companion::FieldSnapshot {
        entity: 7,
        policy,
        clockwise: true,
        layout: scene::FieldLayout::Skills,
        seconds,
        duration: 0.1,
        pose: Some([9.; 3]),
        source: Some("Combined tracking"),
    };
    for policy in [Policy::Observed, Policy::Reconstructed, Policy::Predicted] {
        let frame = view(policy, 0.05);
        let display = Display::resolve(None, None, Some(&s), Some(frame), frame.pose);
        let desktop = Query {
            entity: 7,
            session: Some(&s),
            seconds: 0.05,
            policy,
            clockwise: true,
            ..Default::default()
        }
        .resolve();
        assert_eq!(desktop.entity, display.scene.entity);
        assert_eq!(desktop.chassis(true), display.world);
        assert_eq!(
            desktop.primary.as_ref().unwrap().evidence,
            display.scene.primary.as_ref().unwrap().evidence
        );
        assert!(scene::FieldState::new(&display.scene, display.layout)
            .pieces
            .is_empty());
        let stale = view(policy, 1.);
        assert!(
            Display::resolve(None, None, Some(&s), Some(stale), stale.pose)
                .world
                .is_none()
        );
    }
}
