//! Intersect continuous clock segments in session time before projecting onto the view.
use ozton_analysis::{log::Session, synchronized::ClockSegment};

use super::{alignment::micros, ClockMap, Workspace};

struct Span {
    start: i64,
    end: i64,
    clock: ClockMap,
}

fn spans(history: Option<&Session>, clock: ClockMap, duration: i64) -> Vec<Span> {
    let segments = history
        .and_then(|s| s.input.as_ref())
        .filter(|info| info.clock == Some(clock))
        .map_or(&[][..], |i| i.segments.as_slice());
    let first = ClockSegment {
        start_elapsed_us: 0,
        clock,
    };
    std::iter::once(&first)
        .chain(segments)
        .enumerate()
        .take_while(|(_, s)| s.start_elapsed_us < duration)
        .filter_map(|(i, s)| {
            let end = segments
                .get(i)
                .map_or(duration, |next| next.start_elapsed_us.min(duration));
            Some(Span {
                start: s.clock.session_us(s.start_elapsed_us)?,
                end: s.clock.session_us(end)?,
                clock: s.clock,
            })
        })
        .collect()
}

fn intersections(mut base: &[Span], mut other: &[Span], duration: i64) -> Vec<(f32, f32)> {
    let mut ranges = vec![];
    while let (Some(a), Some(b)) = (base.first(), other.first()) {
        let start = a.start.max(b.start);
        let end = a.end.min(b.end);
        if start < end {
            let fraction = |t| (a.clock.elapsed_us(t) / duration as f64).clamp(0., 1.) as f32;
            ranges.push((fraction(start), fraction(end)));
        }
        if a.end <= b.end {
            base = &base[1..];
        }
        if b.end <= a.end {
            other = &other[1..];
        }
    }
    ranges
}

impl Workspace {
    pub(in crate::workspaces::field) fn lanes(
        &self,
        id: u64,
        duration: f64,
    ) -> Vec<Vec<(f32, f32)>> {
        let Some(view) = self.tabs.iter().find(|t| t.id == id) else {
            return vec![];
        };
        let base = self.sessions.inputs[&view.input];
        let Some(clock) = base.clock.filter(|_| duration > 0.) else {
            return vec![];
        };
        let duration = micros(duration);
        let primary = spans(view.history().as_deref(), clock, duration);
        self.sessions
            .inputs
            .iter()
            .filter(|(key, i)| **key != view.input && i.session == base.session)
            .filter_map(|(&key, i)| {
                let history = self.owner_view(key)?.history()?;
                let other = spans(Some(&history), i.clock?, micros(history.duration));
                Some(intersections(&primary, &other, duration))
            })
            .collect()
    }
}

#[test]
fn paused_source_has_a_gap_and_paused_view_skips_the_gap() {
    let identity = ClockMap::identity();
    let mut input = ozton_analysis::recording::InputInfo::new("sim", "robot", Some(identity));
    input.segments.push(ClockSegment {
        start_elapsed_us: 250_000,
        clock: super::anchor(250_000, 750_000),
    });
    let history = Session {
        input: Some(input),
        ..Default::default()
    };
    let pauses = spans(Some(&history), identity, 500_000);
    let full = spans(None, identity, 1_000_000);
    assert_eq!(
        intersections(&full, &pauses, 1_000_000),
        [(0., 0.25), (0.75, 1.)]
    );
    assert_eq!(
        intersections(&pauses, &full, 500_000),
        [(0., 0.5), (0.5, 1.)]
    );
}
