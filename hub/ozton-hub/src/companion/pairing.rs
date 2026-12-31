use std::{
    collections::BTreeMap,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};

use axum::http::StatusCode;
use qrcode::QrCode;
use serde::{Deserialize, Serialize};
use subtle::ConstantTimeEq;

use super::{identity::Pairing, Listener, STATUS_TTL};
use crate::HubError;

const INVITATION_LIFETIME: Duration = Duration::from_secs(5 * 60);

pub(crate) struct PairingCode(QrCode);

#[derive(Serialize)]
struct PairingPayload<'a> {
    kind: &'static str,
    version: u8,
    url: &'a str,
    token: &'a str,
    #[serde(skip_serializing_if = "Option::is_none")]
    fingerprint: Option<&'a str>,
}

impl PairingCode {
    pub(crate) fn for_listener(listener: &Listener) -> Result<Self, crate::HubError> {
        let url = listener.url();
        let payload = PairingPayload {
            kind: "ozton-hub-pairing",
            version: 1,
            url: &url,
            token: &listener.invitation()?,
            fingerprint: listener.certificate_fingerprint.as_deref(),
        };
        let bytes =
            serde_json::to_vec(&payload).map_err(|_| "Could not prepare pairing details.")?;
        Ok(QrCode::new(bytes)
            .map(Self)
            .map_err(|_| "Could not draw the pairing QR code.")?)
    }

    pub(crate) fn code(&self) -> &QrCode {
        &self.0
    }
}

#[derive(Clone, Serialize, Deserialize)]
pub(super) struct Phone {
    token: String,
    legacy: bool,
    #[serde(skip)]
    last_seen: Option<Instant>,
    #[serde(skip)]
    revoked: Arc<AtomicBool>,
}

impl Phone {
    fn online(&self) -> bool {
        Arc::strong_count(&self.revoked) > 1
            || self
                .last_seen
                .is_some_and(|seen| seen.elapsed() < STATUS_TTL)
    }

    pub(super) fn valid_token(&self) -> bool {
        self.token.len() == 48 && self.token.bytes().all(|byte| byte.is_ascii_hexdigit())
    }
}

pub(super) struct Phones {
    saved: BTreeMap<String, Phone>,
    invitation: Option<(String, Instant)>,
    identity: Option<String>,
}

pub(super) fn random_token() -> Result<String, HubError> {
    let mut bytes = [0; 24];
    getrandom::fill(&mut bytes)?;
    Ok(hex::encode(bytes))
}

impl Phones {
    pub(super) fn new(pairing: &Pairing) -> Self {
        Self {
            saved: pairing.phones.clone(),
            invitation: None,
            identity: (!pairing.address.ip().is_loopback()).then(|| pairing.token.clone()),
        }
    }

    fn invite(&mut self) -> Result<String, HubError> {
        if let Some((token, created)) = &self.invitation {
            if created.elapsed() < INVITATION_LIFETIME {
                return Ok(token.clone());
            }
        }
        let token = random_token()?;
        self.invitation = Some((token.clone(), Instant::now()));
        Ok(token)
    }

    pub(super) fn accepts(&self, bearer: &str) -> bool {
        self.invitation.as_ref().is_some_and(|(token, created)| {
            created.elapsed() < INVITATION_LIFETIME
                && bool::from(token.as_bytes().ct_eq(bearer.as_bytes()))
        })
    }

    pub(super) fn enroll(&mut self, bearer: &str, id: Option<String>) -> Result<(), StatusCode> {
        if !self.accepts(bearer) {
            return Err(StatusCode::UNAUTHORIZED);
        }
        let legacy = id.is_none();
        let id = match id {
            Some(id) => id,
            None => random_token().map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?,
        };
        let phone = Phone {
            token: bearer.to_owned(),
            legacy,
            last_seen: Some(Instant::now()),
            revoked: Arc::default(),
        };
        if let Some(identity) = &self.identity {
            Pairing::update(identity, |pairing| {
                pairing.phones.insert(id.clone(), phone.clone());
            })
            .map_err(|_| StatusCode::SERVICE_UNAVAILABLE)?;
        }
        if let Some(previous) = self.saved.insert(id, phone) {
            previous.revoked.store(true, Ordering::Release);
        }
        self.invitation = None;
        Ok(())
    }

    pub(super) fn registered(&self, id: &str) -> bool {
        self.saved.contains_key(id)
    }

    pub(super) fn authenticate(
        &mut self,
        bearer: &str,
        claimed: Option<&str>,
        camera: Option<&str>,
    ) -> Result<Arc<AtomicBool>, StatusCode> {
        let reserved = camera.is_some_and(|id| self.registered(id));
        let (id, phone) = self
            .saved
            .iter_mut()
            .find(|(_, phone)| bool::from(phone.token.as_bytes().ct_eq(bearer.as_bytes())))
            .ok_or(StatusCode::UNAUTHORIZED)?;
        if (phone.legacy && reserved)
            || (!phone.legacy
                && [claimed, camera]
                    .into_iter()
                    .flatten()
                    .any(|value| value != id))
        {
            return Err(StatusCode::FORBIDDEN);
        }
        phone.last_seen = Some(Instant::now());
        Ok(Arc::clone(&phone.revoked))
    }

    fn remove(&mut self, id: &str) -> Result<(), HubError> {
        if let Some(identity) = &self.identity {
            Pairing::update(identity, |pairing| {
                pairing.phones.remove(id);
            })?;
        }
        if let Some(phone) = self.saved.remove(id) {
            phone.revoked.store(true, Ordering::Release);
        }
        Ok(())
    }
}

impl Listener {
    pub(crate) fn invitation(&self) -> Result<String, HubError> {
        if self.address.ip().is_loopback() {
            return Ok(self.token.clone());
        }
        self.phones
            .lock()
            .map_err(|_| "Phone list unavailable")?
            .invite()
    }

    pub(crate) fn cancel_invitation(&self) {
        if let Ok(mut phones) = self.phones.lock() {
            phones.invitation = None;
        }
    }

    pub(crate) fn inviting(&self) -> bool {
        self.phones.lock().is_ok_and(|phones| {
            phones
                .invitation
                .as_ref()
                .is_some_and(|(_, created)| created.elapsed() < INVITATION_LIFETIME)
        })
    }

    pub(crate) fn connected_phone_count(&self) -> usize {
        self.phones.lock().map_or(0, |phones| {
            phones.saved.values().filter(|phone| phone.online()).count()
        })
    }

    pub(crate) fn paired_phones(&self) -> BTreeMap<String, bool> {
        let Ok(phones) = self.phones.lock() else {
            return BTreeMap::new();
        };
        phones
            .saved
            .iter()
            .map(|(id, phone)| (id.clone(), phone.online()))
            .collect()
    }

    pub(crate) fn remove_phone(&self, id: &str) -> Result<(), HubError> {
        self.phones
            .lock()
            .map_err(|_| "Phone list unavailable")?
            .remove(id)?;
        let mut data = self.data.lock().map_err(|_| "Camera list unavailable")?;
        // Field keeps its recorder and flushes queued batches when the feed disappears.
        data.cameras.remove(id);
        Ok(())
    }

    pub(crate) fn pause(&self) -> Result<(), HubError> {
        if !self.address.ip().is_loopback() {
            Pairing::update(&self.token, |pairing| pairing.paused = true)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::io::Read;

    use super::*;
    use crate::companion::stream::tests::{client, read_packet};

    impl Listener {
        pub(crate) fn pair_test_phone(&self, id: &str) -> String {
            let mut phones = self.phones.lock().unwrap();
            let token = phones.invite().unwrap();
            phones.enroll(&token, Some(id.to_owned())).unwrap();
            token
        }
    }

    #[test]
    fn phones_enroll_independently_and_revocation_stops_only_their_streams() {
        let hub = Listener::start_live("127.0.0.1:0".parse().unwrap()).unwrap();
        let invite = || hub.phones.lock().unwrap().invite().unwrap();
        let status = |token: &str, id: &str| {
            client()
                .get(format!("{}/v1/status", hub.url()))
                .header("Authorization", format!("Bearer {token}"))
                .header("X-Ozton-Phone", id)
                .call()
        };
        let unused = invite();
        hub.cancel_invitation();
        assert!(matches!(
            status(&unused, "a"),
            Err(ureq::Error::StatusCode(401))
        ));
        let first = invite();
        let mut response = status(&first, "a").unwrap();
        let value: serde_json::Value =
            serde_json::from_reader(response.body_mut().as_reader()).unwrap();
        assert_eq!(value["camera_sequence"], 0);
        let pose = serde_json::from_value(serde_json::json!({
            "sequence": 17, "x_m": 0., "y_m": 0., "heading_rad": 0.
        }))
        .unwrap();
        hub.data
            .lock()
            .unwrap()
            .cameras
            .entry("a".into())
            .or_default()
            .snapshot
            .pose = Some(super::super::Sample {
            received: Instant::now(),
            value: pose,
        });
        let mut resumed = status(&first, "a").unwrap();
        let snapshot: serde_json::Value =
            serde_json::from_reader(resumed.body_mut().as_reader()).unwrap();
        assert_eq!(snapshot["camera_sequence"], 17);
        assert_eq!(hub.cameras().len(), 1);
        assert!(!hub.inviting());
        assert!(matches!(
            status(&first, "b"),
            Err(ureq::Error::StatusCode(403))
        ));
        let second = invite();
        status(&second, "b").unwrap();
        assert_eq!(hub.paired_phones().len(), 2);
        let response = client()
            .post(format!("{}/v1/cameras/b/poses", hub.url()))
            .header("Authorization", format!("Bearer {first}"))
            .send_empty();
        assert!(matches!(response, Err(ureq::Error::StatusCode(403))));
        let mut events = client()
            .get(format!("{}/v1/events", hub.url()))
            .header("Authorization", format!("Bearer {first}"))
            .header("Ozton-Subscription", "presence")
            .call()
            .unwrap();
        let mut stream = events.body_mut().as_reader();
        assert_eq!(read_packet(&mut stream).0, serde_json::json!({}));
        let replace = invite();
        status(&replace, "b").unwrap();
        assert_eq!(hub.paired_phones().len(), 2);
        assert!(matches!(
            status(&second, "b"),
            Err(ureq::Error::StatusCode(401))
        ));
        let uploading = hub
            .phones
            .lock()
            .unwrap()
            .authenticate(&first, Some("a"), Some("a"))
            .unwrap();
        hub.remove_phone("a").unwrap();
        assert_eq!(
            super::super::cameras::store(&hub.data, "a".into(), Some(&uploading), |_, _| {
                Ok(StatusCode::NO_CONTENT)
            }),
            Err(StatusCode::UNAUTHORIZED)
        );
        assert!(hub.data.lock().unwrap().cameras.is_empty());
        assert_eq!(stream.read(&mut [0]).unwrap(), 0);
        assert!(matches!(
            status(&first, "a"),
            Err(ureq::Error::StatusCode(401))
        ));
        status(&replace, "b").unwrap();
        assert_eq!(
            hub.paired_phones(),
            BTreeMap::from([("b".to_owned(), true)])
        );
    }

    #[test]
    fn saved_phones_survive_reopen_without_online_state_or_invitations() {
        let listener = Listener::start_live("127.0.0.1:0".parse().unwrap()).unwrap();
        let mut phones = listener.phones.lock().unwrap();
        let token = phones.invite().unwrap();
        phones.enroll(&token, Some("a".into())).unwrap();
        let invitation = phones.invite().unwrap();
        phones.invitation.as_mut().unwrap().1 -= Duration::from_secs(301);
        assert!(!phones.accepts(&invitation));
        let encoded = serde_json::to_vec(&phones.saved).unwrap();
        phones.saved = serde_json::from_slice(&encoded).unwrap();
        drop(phones);
        assert_eq!(
            listener.paired_phones(),
            BTreeMap::from([("a".to_owned(), false)])
        );
        assert!(listener.cameras().is_empty());
    }
}
