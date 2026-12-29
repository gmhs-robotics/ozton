use Op::*;

use super::*;
pub(crate) fn palette(
    game: ozton_simulator::games::ProjectGame,
    west: bool,
) -> Vec<(&'static str, Op)> {
    let mut entries = vec![
        (
            "Group",
            Group {
                profile: String::new(),
                output: String::new(),
            },
        ),
        (
            "Phase",
            During {
                phase: Phase::Autonomous,
            },
        ),
        ("Elapsed", Elapsed { seconds: 0. }),
        (
            "Zone",
            Region {
                zone: String::new(),
                link: String::new(),
                inside: true,
            },
        ),
        (
            "Box",
            Rect {
                center_m: [0.; 2],
                half_m: [0.25; 2],
                link: String::new(),
                inside: true,
            },
        ),
        (
            "Near",
            Near {
                point_m: [0.; 2],
                radius_m: 0.3,
            },
        ),
        ("Approach", Approaching { point_m: [0.; 2] }),
        (
            "Heading",
            Heading {
                degrees: 0.,
                tolerance: 5.,
            },
        ),
        (
            "Stopped",
            Stationary {
                mps: 0.02,
                deg_s: 2.,
            },
        ),
        ("And", All),
        ("Or", Any),
        ("Not", Not),
        ("Branch", Branch),
        ("Edge", Edge),
        (
            "Stable",
            Stable {
                seconds: 0.25,
                jitter_s: 0.,
            },
        ),
        ("Cooldown", Cooldown { seconds: 1. }),
        ("Count", Count { target: 1 }),
        (
            "Sequence",
            Sequence {
                items: vec![],
                order: Order::Ordered,
                weights: vec![],
            },
        ),
        (
            "Curve",
            Curve {
                points: vec![Point {
                    time_s: 0.1,
                    offset_m: [0., 0., 0.06],
                }],
                spread_mps: 0.,
            },
        ),
        (
            "Release",
            Action {
                count: 0,
                interval_s: 1.,
                timeout_s: 2.,
                per_entry: false,
            },
        ),
        (
            "Capture",
            Capture {
                link: String::new(),
                center_m: [0.; 3],
                half_m: [0.1; 3],
                dwell_s: 0.15,
            },
        ),
        (
            "Contact",
            Contact {
                link: String::new(),
            },
        ),
        (
            "Assert",
            Assert {
                timeout_s: 5.,
                message: "Condition timed out".into(),
            },
        ),
        (
            "Fail",
            Fail {
                message: "Unexpected condition".into(),
            },
        ),
        (
            "Partner",
            Partner {
                axes: [0; 4],
                buttons: 0,
            },
        ),
    ];
    if let Some(node) = game.item_node() {
        entries.insert(
            2,
            (
                node.label,
                GameItem {
                    item: (node.default_item)(west),
                },
            ),
        );
    } else {
        entries.retain(|(_, op)| {
            !matches!(
                op,
                Sequence { .. } | Curve { .. } | Action { .. } | Capture { .. } | Contact { .. }
            )
        });
    }
    entries
}
