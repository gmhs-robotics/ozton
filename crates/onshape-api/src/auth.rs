use base64::{Engine, engine::general_purpose::STANDARD};
use hmac::{Hmac, KeyInit, Mac};
use sha2::{Digest, Sha256};

use crate::OnshapeConfig;

const HMAC_SHA256_BLOCK_LEN: usize = 64;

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
    let key_bytes = cfg.secret_key.as_bytes();
    let mut key_block = [0u8; HMAC_SHA256_BLOCK_LEN];
    if key_bytes.len() > HMAC_SHA256_BLOCK_LEN {
        let digest = Sha256::digest(key_bytes);
        key_block[..digest.len()].copy_from_slice(&digest);
    } else {
        key_block[..key_bytes.len()].copy_from_slice(key_bytes);
    }
    let mut mac = Hmac::<Sha256>::new(&key_block.into());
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
    fn sign_request_matches_new_from_slice_for_short_and_long_keys() {
        for secret in ["short-secret", &"k".repeat(100)] {
            let cfg = OnshapeConfig {
                access_key: "access".into(),
                secret_key: secret.into(),
                base_url: "https://cad.onshape.com".into(),
                cache_dir: None,
            };
            let canonical = "get\nn1\nd1\napplication/json\n/api/v10/test\na=1\n";
            let mut expected = Hmac::<Sha256>::new_from_slice(secret.as_bytes()).unwrap();
            expected.update(canonical.as_bytes());
            let expected_header = format!(
                "On access:HmacSHA256:{}",
                STANDARD.encode(expected.finalize().into_bytes())
            );
            assert_eq!(
                sign_request(
                    &cfg,
                    "GET",
                    "n1",
                    "d1",
                    "application/json",
                    "/api/v10/test",
                    "a=1"
                ),
                expected_header
            );
        }
    }
}
