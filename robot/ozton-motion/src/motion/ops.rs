use std::time::Duration;

use ozton_game::FieldTransform;
use ozton_math::uom::si::f64::Length;

use super::{
    Action, AsyncAction, AtDistance, AtTime, CancelWhen, Chain, Deferred, OnEnd, OnStart,
    StopAfter, WithPeriod, WithTimeout,
};

/// Drive-independent fluent combinators for building continuous motion chains.
/// Supertrait of [`super::Motion`] so `.then()`, `.on_start()`, `.cancel_when()`, etc. never require
/// explicit drivetrain annotations before `.run(&mut drivetrain)`.
pub trait MotionOps: Sized {
    /// Scope an independent assist to this motion or an entire chain.
    fn with_assist<A>(self, assist: A) -> super::Assisted<Self, A> {
        super::Assisted(self, assist)
    }
    /// Bound the entire operation, including all stage transitions.
    fn within(self, duration: Duration) -> super::Within<Self> {
        super::Within {
            inner: self,
            timeout: duration,
        }
    }

    fn then<N>(self, next: N) -> Chain<Self, N> {
        Chain {
            first: self,
            second: next,
        }
    }

    /// Run a fallible, nonblocking subsystem command at a junction.
    fn then_action<F>(self, action: F) -> Chain<Self, Action<F>> {
        self.then(Action(action))
    }

    /// Wait for a fallible subsystem operation while the drivetrain is stopped.
    fn then_async<F, Fut>(self, action: F) -> Chain<Self, AsyncAction<F, Fut>>
    where
        F: FnOnce() -> Fut,
    {
        self.then(AsyncAction(action, core::marker::PhantomData))
    }

    /// Resolve a motion at execution time. The callback receives the field transform
    /// and must return a motion in the actual (already transformed) field frame.
    fn then_deferred<F>(self, resolve: F) -> Chain<Self, Deferred<F>> {
        self.then(Deferred {
            resolve,
            transform: FieldTransform::Identity,
        })
    }

    fn stop(self) -> StopAfter<Self> {
        StopAfter { inner: self }
    }

    fn on_start<F: FnOnce()>(self, f: F) -> OnStart<Self, F> {
        OnStart {
            inner: self,
            callback: f,
        }
    }

    fn on_end<F: FnOnce()>(self, f: F) -> OnEnd<Self, F> {
        OnEnd {
            inner: self,
            callback: f,
        }
    }

    fn at_time<F: FnOnce()>(self, delay: Duration, f: F) -> AtTime<Self, F> {
        AtTime {
            inner: self,
            delay,
            callback: f,
        }
    }

    fn at_distance<F: FnOnce()>(self, distance: Length, f: F) -> AtDistance<Self, F> {
        AtDistance {
            inner: self,
            distance,
            callback: f,
        }
    }

    fn cancel_when<P: FnMut() -> bool>(self, predicate: P) -> CancelWhen<Self, P> {
        CancelWhen {
            inner: self,
            predicate,
        }
    }

    fn with_period(self, period: Duration) -> WithPeriod<Self> {
        WithPeriod {
            inner: self,
            period,
        }
    }

    fn with_timeout(self, timeout: Duration) -> WithTimeout<Self> {
        WithTimeout {
            inner: self,
            timeout,
        }
    }
}
