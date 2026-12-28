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
    let mut mac =
        Hmac::<Sha256>::new_from_slice(cfg.secret_key.as_bytes()).expect("HMAC accepts any key");
    mac.update(canonical.as_bytes());
    format!(
        "On {}:HmacSHA256:{}",
        cfg.access_key,
        STANDARD.encode(mac.finalize().into_bytes())
    )
}
