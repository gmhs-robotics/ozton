use qrcode::QrCode;
use serde::Serialize;

use super::Listener;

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
            token: &listener.token,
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
