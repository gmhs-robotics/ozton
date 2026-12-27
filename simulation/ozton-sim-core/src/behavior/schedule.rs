//! The compiler and editor must agree about the order of independent actions.
use std::collections::BTreeMap;

use super::Profile;

pub(super) struct Step {
    /// Position in the original document.
    pub node: usize,
    /// Positions in the schedule, in socket order.
    pub args: Vec<usize>,
}

impl Profile {
    /// Keep document order within each pass. A newly ready node earlier in the
    /// document waits until the next pass, preserving replay and action ordering.
    /// Empty sockets are drafts. Missing links and cycles remain unscheduled.
    pub(super) fn schedule(&self) -> Vec<Step> {
        let mut ready = BTreeMap::new();
        let mut steps = Vec::with_capacity(self.nodes.len());
        loop {
            let before = steps.len();
            for (node, n) in self.nodes.iter().enumerate() {
                if ready.contains_key(&n.id) {
                    continue;
                }
                let Some(args) = n
                    .inputs
                    .iter()
                    .filter(|id| !id.is_empty())
                    .map(|id| ready.get(id).copied())
                    .collect::<Option<Vec<_>>>()
                else {
                    continue;
                };
                ready.insert(&n.id, steps.len());
                steps.push(Step { node, args });
            }
            if steps.len() == before || steps.len() == self.nodes.len() {
                return steps;
            }
        }
    }

    /// Columns in document order. Keep short branches next to their first
    /// consumer so their wires don't disappear behind longer branches.
    pub fn layout_columns(&self) -> Vec<usize> {
        let steps = self.schedule();
        let mut depth = vec![0; steps.len()];
        for (i, step) in steps.iter().enumerate() {
            depth[i] = step
                .args
                .iter()
                .map(|&arg| depth[arg] + 1)
                .max()
                .unwrap_or(0);
        }
        let mut next = vec![None; steps.len()];
        let mut columns = vec![0; self.nodes.len()];
        for (i, step) in steps.iter().enumerate().rev() {
            let column = next[i].unwrap_or(depth[i]);
            columns[step.node] = column;
            for &arg in &step.args {
                next[arg] = Some(next[arg].unwrap_or(column - 1).min(column - 1));
            }
        }
        columns
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::behavior::{Node, Op};

    fn node(id: &str, inputs: &[&str]) -> Node {
        Node {
            id: id.to_owned(),
            inputs: inputs.iter().map(|s| s.to_string()).collect(),
            xy: [0.; 2],
            op: if inputs.is_empty() {
                Op::Elapsed { seconds: 0. }
            } else {
                Op::All
            },
        }
    }

    #[test]
    fn preserves_action_order_input_order_and_short_branches() -> Result<(), crate::SimulationError>
    {
        let profile = Profile {
            nodes: vec![
                node("output", &["short", "long", "short"]),
                node("root", &[]),
                node("mid", &["root"]),
                node("long", &["mid"]),
                node("short", &[]),
                node("independent", &["root"]),
            ],
        };
        let program = profile.compile()?;
        assert_eq!(
            program
                .iter()
                .map(|i| i.node.id.as_str())
                .collect::<Vec<_>>(),
            ["root", "mid", "long", "short", "independent", "output"]
        );
        assert_eq!(program[5].args, [3, 2, 3]);
        assert_eq!(profile.layout_columns(), [3, 0, 1, 2, 2, 1]);
        Ok(())
    }

    #[test]
    fn unfinished_graphs_can_be_arranged_but_never_run() {
        for inputs in [&["root", ""][..], &["missing"], &["draft"]] {
            let profile = Profile {
                nodes: vec![node("root", &[]), node("draft", inputs)],
            };
            assert_eq!(
                profile.layout_columns(),
                [0, usize::from(inputs.len() == 2)]
            );
            assert!(profile.compile().is_err());
        }
    }
}
