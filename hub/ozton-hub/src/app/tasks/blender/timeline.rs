//! Merge chunked observation batches once per timestamp, preserving subframes.
use crate::{log::Session, sim_events as events};

pub(super) struct Tick {
    pub time: f64,
    pub robot: bool,
    pub field: bool,
    pub display: bool,
}

pub(super) fn ticks(session: &Session, from: f64, to: f64) -> impl Iterator<Item = Tick> + '_ {
    let mut times = vec![from, to];
    let has_bodies = session.streams.contains_key(events::BODY_POSES);
    for (name, indices) in &session.streams {
        if matches!(
            name.as_str(),
            events::FIELD_OBJECTS
                | events::FIELD_SCORE
                | events::BODY_POSES
                | events::DISPLAY_FRAME
        ) || (!has_bodies && ozton_scene::reconstruction::relevant(name))
        {
            times.extend(
                indices
                    .iter()
                    .filter_map(|&i| session.rows[i].time)
                    .filter(|&t| t > from && t < to),
            );
        }
    }
    // Sparse commands continue to move the mechanism between packets.
    if !has_bodies
        && session
            .streams
            .keys()
            .any(|k| k == ozton_log::shaft::KIND || k.starts_with("MOTOR ["))
    {
        let step = ozton_log::shaft::PERIOD.as_secs_f64();
        times.extend((1..((to - from) / step).ceil() as usize).map(|i| from + i as f64 * step));
    }
    times.sort_unstable_by(f64::total_cmp);
    times.dedup();
    times.into_iter().map(move |time| {
        let changed = |stream| session.latest(stream, time).and_then(|r| r.time) == Some(time);
        let edge = time == from || time == to;
        Tick {
            time,
            robot: edge || !has_bodies || changed(events::BODY_POSES),
            field: edge || changed(events::FIELD_OBJECTS) || changed(events::FIELD_SCORE),
            display: time == from || changed(events::DISPLAY_FRAME),
        }
    })
}
