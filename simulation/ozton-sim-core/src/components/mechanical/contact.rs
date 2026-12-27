//! Each selected pair shares one collision bit. Reserve a separate bit for the field.
use rapier3d_f64::prelude::*;

use crate::SimRobotSpec;
pub(crate) fn validate(
    pairs: &[[String; 2]],
    robot: &SimRobotSpec,
) -> Result<(), crate::SimulationError> {
    if pairs.len() > 30 {
        return Err("at most 30 explicit self-contact pairs".into());
    }
    for (i, [a, b]) in pairs.iter().enumerate() {
        if a == b
            || enabled(&pairs[..i], a, b)
            || [a, b].iter().any(|id| {
                !robot
                    .bodies
                    .iter()
                    .any(|body| body.id == id.as_str() && !body.colliders.is_empty())
            })
        {
            return Err(format!("invalid self-contact pair {a}, {b}").into());
        }
    }
    Ok(())
}
pub(crate) fn enabled(pairs: &[[String; 2]], a: &str, b: &str) -> bool {
    pairs
        .iter()
        .any(|[x, y]| (x == a && y == b) || (x == b && y == a))
}
pub(crate) fn groups(pairs: &[[String; 2]], id: &str) -> InteractionGroups {
    let bits = pairs.iter().enumerate().fold(0, |bits, (i, [a, b])| {
        if a == id || b == id {
            bits | (1 << (i + 2))
        } else {
            bits
        }
    });
    let membership = Group::from_bits_retain(bits);
    InteractionGroups::new(
        Group::GROUP_1 | membership,
        Group::GROUP_2 | membership,
        InteractionTestMode::And,
    )
}
