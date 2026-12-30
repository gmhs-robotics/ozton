//! Bounded per-consumer caching. Replacing the immutable snapshot invalidates
//! the entry, including same-length corrections and changes to clock alignment.
use std::sync::{Arc, Weak};

use super::*;

#[derive(Clone)]
pub struct SnapshotId(Weak<Session>);

impl From<&Arc<Session>> for SnapshotId {
    fn from(session: &Arc<Session>) -> Self {
        Self(Arc::downgrade(session))
    }
}

impl PartialEq for SnapshotId {
    fn eq(&self, other: &Self) -> bool {
        self.0.ptr_eq(&other.0)
    }
}

#[derive(Default)]
pub struct Cache<'a> {
    entry: Option<(Query<'a>, Scene<'a>)>,
}

impl<'a> Cache<'a> {
    /// Hold at most one result. Borrowing the inputs prevents identity reuse
    /// for as long as the cache can still return the corresponding scene.
    pub fn resolve(&mut self, query: Query<'a>) -> &Scene<'a> {
        if self
            .entry
            .as_ref()
            .is_none_or(|(old, _)| !same(old, &query))
        {
            self.entry = Some((query, query.resolve()));
        }
        &self.entry.as_ref().unwrap().1
    }
}

fn same(a: &Query<'_>, b: &Query<'_>) -> bool {
    a.entity == b.entity
        && a.revisions == b.revisions
        && a.time() == b.time()
        && a.primary == b.primary
        && a.policy == b.policy
        && a.bounds == b.bounds
        && a.clockwise == b.clockwise
        && a.session.map(std::ptr::from_ref) == b.session.map(std::ptr::from_ref)
        && a.latest.map(std::ptr::from_ref) == b.latest.map(std::ptr::from_ref)
        && a.model.map(std::ptr::from_ref) == b.model.map(std::ptr::from_ref)
}
