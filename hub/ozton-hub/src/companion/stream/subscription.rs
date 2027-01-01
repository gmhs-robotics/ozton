//! A missing offer selects the original JPEG or Metal body. Unknown offers
//! fail explicitly. The selection is immutable for the lifetime of the feed.
use axum::http::{HeaderMap, HeaderValue, StatusCode};

pub(super) const HEADER: &str = "ozton-subscription";

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum PoseFormat {
    Ozlog,
    CountPrefixed,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Subscription {
    Jpeg,
    Render(PoseFormat),
    Telemetry,
}

impl Subscription {
    pub(super) fn select(headers: &HeaderMap, motion: bool) -> Result<Self, StatusCode> {
        let mut offers = headers.get_all(HEADER).iter();
        let Some(offer) = offers.next() else {
            return Ok(if motion {
                Self::Render(PoseFormat::CountPrefixed)
            } else {
                Self::Jpeg
            });
        };
        if offers.next().is_some() || !motion {
            return Err(StatusCode::BAD_REQUEST);
        }
        match offer.as_bytes() {
            b"render/6" => Ok(Self::Render(PoseFormat::Ozlog)),
            b"telemetry/6" => Ok(Self::Telemetry),
            _ => Err(StatusCode::NOT_ACCEPTABLE),
        }
    }

    pub(super) fn motion(self) -> bool {
        self != Self::Jpeg
    }

    pub(super) fn session(
        self,
        state: &super::Connection,
        view: &super::ViewRequest,
    ) -> Result<Option<std::sync::Arc<()>>, StatusCode> {
        if !self.motion() {
            return Ok(None);
        }
        let data = state
            .data
            .lock()
            .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
        if !data.motion {
            return Err(StatusCode::FORBIDDEN);
        }
        if self == Self::Telemetry
            && view.session.is_some_and(|id| {
                !data
                    .sessions
                    .iter()
                    .any(|s| s.id == id && s.viewport.is_some())
            })
        {
            return Err(StatusCode::NOT_ACCEPTABLE);
        }
        Ok(view.session.map(|_| data.motion_sessions.clone()))
    }

    pub(super) fn confirm(self, headers: &mut HeaderMap) {
        let name = match self {
            Self::Jpeg | Self::Render(PoseFormat::CountPrefixed) => return,
            Self::Render(PoseFormat::Ozlog) => "render/6",
            Self::Telemetry => "telemetry/6",
        };
        headers.insert(HEADER, HeaderValue::from_static(name));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn negotiation_preserves_headerless_modes_and_never_guesses_an_encoding() {
        let mut headers = HeaderMap::new();
        for subscription in [
            Subscription::Jpeg,
            Subscription::Render(PoseFormat::CountPrefixed),
        ] {
            subscription.confirm(&mut headers);
            assert!(!headers.contains_key(HEADER));
            assert_eq!(
                Subscription::select(&headers, subscription.motion()),
                Ok(subscription)
            );
        }
        for subscription in [
            Subscription::Telemetry,
            Subscription::Render(PoseFormat::Ozlog),
        ] {
            subscription.confirm(&mut headers);
            assert_eq!(Subscription::select(&headers, true), Ok(subscription));
            assert_eq!(
                Subscription::select(&headers, false),
                Err(StatusCode::BAD_REQUEST)
            );
        }
        headers.insert(HEADER, HeaderValue::from_static("render/5"));
        assert_eq!(
            Subscription::select(&headers, true),
            Err(StatusCode::NOT_ACCEPTABLE)
        );
        headers.append(HEADER, HeaderValue::from_static("render/6"));
        assert_eq!(
            Subscription::select(&headers, true),
            Err(StatusCode::BAD_REQUEST)
        );
    }
}
