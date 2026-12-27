use Op::*;

use super::*;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Socket {
    Out,
    In(usize),
}
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Kind {
    Signal,
    Release,
    Items,
    Flight,
}
pub fn output(n: &Node) -> Option<(Kind, &'static str)> {
    use Kind::*;
    Some(match n.op {
        GameItem { .. } => (Items, "Item chain"),
        Sequence { .. } => (Items, "Pieces"),
        Curve { .. } => (Flight, "Trajectory"),
        Action { .. } => (Release, "Released"),
        Partner { .. } | Fail { .. } => return None,
        Assert { .. } => (Signal, "Passed"),
        Capture { .. } => (Signal, "Captured"),
        Contact { .. } => (Signal, "Touched"),
        Edge | Cooldown { .. } => (Signal, "Pulse"),
        _ => (Signal, "Result"),
    })
}
pub fn inputs(n: &Node) -> Vec<(Kind, &'static str)> {
    use Kind::*;
    match n.op {
        GameItem { .. } => vec![(Items, "Previous · optional")],
        Action { .. } => vec![
            (Signal, "When"),
            (Items, "Pieces"),
            (Flight, "Curve · optional"),
        ],
        Contact { .. } | Capture { .. } => vec![(Release, "Release")],
        All | Any => vec![(Signal, "Condition"); n.inputs.len() + 1],
        Not | Edge | Stable { .. } | Cooldown { .. } | Partner { .. } | Fail { .. } => {
            vec![(Signal, "When")]
        }
        Count { .. } => vec![(Signal, "Pulse")],
        Branch => vec![(Signal, "If"), (Signal, "True"), (Signal, "False")],
        Assert { .. } => vec![(Signal, "Start · optional"), (Signal, "Condition")],
        _ => vec![],
    }
}
// Version 1 omits the leading trigger for an unconditional assertion.
pub fn socket_index(n: &Node, i: usize) -> usize {
    if matches!(n.op, Assert { .. }) && n.inputs.len() == 1 {
        1
    } else {
        i
    }
}
pub fn disconnect(n: &mut Node, i: usize) {
    if matches!(n.op, All | Any) {
        n.inputs.remove(i);
        return;
    }
    if matches!(n.op, Assert { .. }) {
        if n.inputs.len() == 1 {
            n.inputs.clear()
        } else if i == 0 {
            n.inputs.remove(0);
        } else {
            n.inputs[1].clear()
        }
        return;
    }
    n.inputs[i].clear();
    while n.inputs.last().is_some_and(String::is_empty) {
        n.inputs.pop();
    }
}
pub fn connect(
    nodes: &mut [Node],
    source: &str,
    dest: &str,
    i: usize,
) -> Result<(), crate::HubError> {
    let find = |id: &str| nodes.iter().find(|n| n.id == id);
    let (kind, _) = find(source).and_then(output).ok_or("Choose an output")?;
    let node = find(dest).ok_or("Choose an input")?;
    let &(target, _) = inputs(node).get(i).ok_or("Choose an input")?;
    if matches!(node.op, GameItem { .. })
        && !matches!(find(source).map(|n| &n.op), Some(GameItem { .. }))
    {
        return Err(
            "Connect a game item to Previous. A Sequence connects directly to Release.".into(),
        );
    }
    if target != kind && !(target == Kind::Signal && kind == Kind::Release) {
        return Err("These sockets use different types".into());
    }
    let mut pending = vec![source];
    let mut seen = std::collections::HashSet::new();
    while let Some(id) = pending.pop() {
        if id == dest {
            return Err("This connection would create a cycle".into());
        }
        if seen.insert(id) {
            if let Some(n) = find(id) {
                pending.extend(n.inputs.iter().map(String::as_str))
            }
        }
    }
    let n = nodes.iter_mut().find(|n| n.id == dest).unwrap();
    if matches!(n.op, Assert { .. }) {
        match (i, n.inputs.len()) {
            (1, 0) => n.inputs.push(source.into()),
            (1, 1) => n.inputs[0] = source.into(),
            (0, 0) => n.inputs = vec![source.into(), String::new()],
            (0, 1) => n.inputs.insert(0, source.into()),
            _ => n.inputs[i] = source.into(),
        }
    } else {
        if i >= n.inputs.len() {
            n.inputs.resize(i + 1, String::new())
        }
        n.inputs[i] = source.into();
    }
    Ok(())
}
