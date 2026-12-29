//! Validate legacy explicit pairs for backward compatibility. Contacts are now implicit.
use crate::SimRobotSpec;
pub(crate) fn validate(
    pairs: &[[String; 2]],
    robot: &SimRobotSpec,
) -> Result<(), crate::SimulationError> {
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
