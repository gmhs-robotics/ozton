//! Each activation owns at most one callback. Only the owner consumes its terminal.
use std::fmt::Display;

use crate::competition::RunContext;

pub(super) struct Execution {
    id: u32,
    label: &'static str,
}

pub(in crate::competition) enum Outcome<'a> {
    Completed,
    Failed(&'a dyn Display),
    Cancelled,
}

impl Execution {
    pub(super) fn start(id: u32, label: &'static str, context: RunContext) -> Self {
        #[cfg(all(feature = "logging", target_os = "vexos"))]
        super::ROUTE_RUNNING.store(true, super::Ordering::Relaxed);
        #[cfg(feature = "logging")]
        {
            use ozton_diagnostics::serial::{self, Level};
            use ozton_game::{Alliance, Side};
            use ozton_log::Value;
            let alliance = match context.alliance {
                Alliance::Blue => "Blue",
                Alliance::Red => "Red",
            };
            let side = match context.side {
                Side::Left => "Left",
                Side::Right => "Right",
            };
            serial::row_typed(
                Level::Info,
                serial::now(),
                "ROUTE_START",
                [
                    ("run_id", Value::Unsigned(id.into())),
                    ("route", Value::Text(label)),
                    ("alliance", Value::Text(alliance)),
                    ("side", Value::Text(side)),
                ],
            );
        }
        #[cfg(not(feature = "logging"))]
        let _ = context;
        Self { id, label }
    }

    pub(super) fn finish(self, outcome: Outcome<'_>) {
        #[cfg(all(feature = "logging", target_os = "vexos"))]
        super::ROUTE_RUNNING.store(false, super::Ordering::Relaxed);
        let (status, reason) = match outcome {
            Outcome::Completed => ("completed", None),
            Outcome::Failed(error) => ("failed", Some(error)),
            Outcome::Cancelled => ("cancelled", None),
        };
        #[cfg(test)]
        TERMINALS.with_borrow_mut(|events| events.push((self.id, status)));
        #[cfg(not(feature = "logging"))]
        let _ = (self.id, self.label, status, reason);
        #[cfg(feature = "logging")]
        {
            use ozton_diagnostics::serial::{self, Level};
            use ozton_log::Value;
            let time = serial::now();
            let reason = reason.map(ToString::to_string);
            let level = if reason.is_some() {
                Level::Error
            } else {
                Level::Info
            };
            serial::row_typed(
                level,
                time,
                "ROUTE_END",
                [
                    ("run_id", Value::Unsigned(self.id.into())),
                    ("route", Value::Text(self.label)),
                    ("outcome", Value::Text(status)),
                ]
                .into_iter()
                .chain(reason.as_deref().map(|e| ("reason", Value::Text(e)))),
            );
        }
    }
}

#[cfg(test)]
std::thread_local! {
    static TERMINALS: std::cell::RefCell<Vec<(u32, &'static str)>> = const { std::cell::RefCell::new(Vec::new()) };
}

#[test]
fn dropped_mode_future_cancels_once_and_finished_runs_are_not_cancelled_again() {
    use std::{
        future::{Future, pending},
        task::{Context, Waker},
    };

    use super::{Activation, current};
    let mut mode = Box::pin(async {
        let mut active = Activation::enter();
        active.start("same", RunContext::default());
        pending::<()>().await;
    });
    assert!(
        mode.as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
            .is_pending()
    );
    let first = current();
    drop(mode);
    assert_ne!(first, current());
    let mut expected = vec![(first, "cancelled")];
    for (outcome, status) in [
        (Outcome::Completed, "completed"),
        (Outcome::Failed(&"fault"), "failed"),
    ] {
        let mut active = Activation::enter();
        active.start("same", RunContext::default());
        expected.push((current(), status));
        active.renew();
        active.finish(outcome);
    }
    drop(Activation::enter());
    TERMINALS.with_borrow(|events| assert_eq!(*events, expected));
}
