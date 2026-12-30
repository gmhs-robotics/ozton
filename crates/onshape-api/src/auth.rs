use base64::{Engine, engine::general_purpose::STANDARD};
use hmac::{Hmac, KeyInit, Mac};
use sha2::Sha256;

use crate::OnshapeConfig;

/// Value of the Authorization header. Pass the already-encoded query without '?'.
pub fn sign_request(
    cfg: &OnshapeConfig,
    method: &str,
    nonce: &str,
    date: &str,
    content_type: &str,
    path: &str,
    query: &str,
) -> String {
    let canonical =
        format!("{method}\n{nonce}\n{date}\n{content_type}\n{path}\n{query}\n").to_lowercase();
    #[expect(
        clippy::expect_used,
        reason = "HMAC-SHA256 accepts keys of any length; pinned hmac 0.13 always returns Ok"
    )]
    let mut mac =
        Hmac::<Sha256>::new_from_slice(cfg.secret_key.as_bytes()).expect("HMAC accepts any key");
    mac.update(canonical.as_bytes());
    format!(
        "On {}:HmacSHA256:{}",
        cfg.access_key,
        STANDARD.encode(mac.finalize().into_bytes())
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sign_request_formats_header_and_lowercases_canonical_request() {
        let cases = [
            (
                "short-secret".to_owned(),
                "On access:HmacSHA256:yOHzdhY8T/KbkRwWCvoIuro6WXBLhKmgULHQFqLlWmY=",
            ),
            (
                "k".repeat(100),
                "On access:HmacSHA256:l2wMTo2IToZzP59QlhUjktDNHwR2t/yVZF79Wv8+y1Q=",
            ),
        ];
        for (secret_key, expected) in cases {
            let cfg = OnshapeConfig {
                access_key: "access".into(),
                secret_key,
                ..OnshapeConfig::default()
            };
            assert_eq!(
                sign_request(
                    &cfg,
                    "GET",
                    "N1",
                    "D1",
                    "Application/JSON",
                    "/API/v10/Test",
                    "A=1"
                ),
                expected
            );
        }
    }
}
