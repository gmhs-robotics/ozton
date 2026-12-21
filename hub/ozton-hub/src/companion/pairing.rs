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
    pub(crate) fn for_listener(listener: &Listener) -> Result<Self, &'static str> {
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
        QrCode::new(bytes)
            .map(Self)
            .map_err(|_| "Could not draw the pairing QR code.")
    }

    pub(crate) fn code(&self) -> &QrCode {
        &self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pairing_payload_matches_mobile_fixture() {
        let payload = PairingPayload {
            kind: "ozton-hub-pairing",
            version: 1,
            url: "https://192.168.1.20:8710",
            token: "0123456789abcdef0123456789abcdef0123456789abcdef",
            fingerprint: Some("abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789"),
        };
        let fixture: serde_json::Value =
            serde_json::from_str(include_str!("../../companion/v1/pairing-qr.json")).unwrap();
        assert_eq!(serde_json::to_value(payload).unwrap(), fixture);
    }
}
