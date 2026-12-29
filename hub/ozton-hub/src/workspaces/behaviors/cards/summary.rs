use super::*;

pub(super) fn subtitle(game: ozton_simulator::games::ProjectGame, op: &Op) -> String {
    match op {
        During { phase } => format!("During {phase:?}"),
        GameItem { item } => game
            .item_node()
            .map_or_else(|| "Unavailable item".into(), |node| (node.describe)(item)),
        Op::Action {
            count: 0,
            interval_s,
            ..
        } => format!("Whole chain · {interval_s} s"),
        Region { zone, inside, .. } => {
            format!("{} · {zone}", if *inside { "Inside" } else { "Overlap" })
        }
        Rect { half_m: [x, y], .. } => format!("Box · {:.2} × {:.2} m", 2. * x, 2. * y),
        Near { radius_m, .. } => format!("Near · {radius_m} m"),
        Approaching { .. } => "Approaching point".into(),
        Heading { degrees, tolerance } => format!("Heading · {degrees}° ± {tolerance}°"),
        Stationary { mps, .. } => format!("Stopped · ≤ {mps} m/s"),
        Contact { link } => format!("Contact · {}", if link.is_empty() { "Robot" } else { link }),
        Capture { dwell_s, .. } => format!("Capture · {dwell_s} s"),
        Elapsed { seconds } => format!("After {seconds} s"),
        Group { profile, output } => format!("{profile} / {output}"),
        All => "All conditions".into(),
        Any => "Any condition".into(),
        Not => "Invert signal".into(),
        Branch => "Select by condition".into(),
        Edge => "Rising edge".into(),
        Stable { seconds, .. } => format!("Hold · {seconds} s"),
        Cooldown { seconds } => format!("Cooldown · {seconds} s"),
        Count { target } => format!("Count · {target}"),
        Sequence { items, order, .. } => format!(
            "{order:?} · {} {}",
            items.len(),
            if items.len() == 1 { "piece" } else { "pieces" }
        ),
        Curve { points, .. } => format!(
            "Curve · {} {}",
            points.len(),
            if points.len() == 1 { "point" } else { "points" }
        ),
        Op::Action {
            count, interval_s, ..
        } => format!("Release × {count} · {interval_s} s"),
        Assert { timeout_s, .. } => format!("Assert within {timeout_s} s"),
        Fail { message } => format!("Fail · {message}"),
        Partner { .. } => "Partner controller".into(),
    }
}
