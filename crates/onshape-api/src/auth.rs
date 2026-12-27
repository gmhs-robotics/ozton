use base64::{Engine, engine::general_purpose::STANDARD};
use hmac::{Hmac, Mac};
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

#[cfg(test)]
mod tests {
    use super::{OnshapeConfig, sign_request};

    #[test]
    fn signs_onshape_hmac_sha256_headers_deterministically() {
        let cfg = OnshapeConfig {
            access_key: "test_access".into(),
            secret_key: "test_secret".into(),
            base_url: "https://cad.onshape.com".into(),
            cache_dir: None,
        };
        let sig1 = sign_request(
            &cfg,
            "GET",
            "nonce12345678901234567890",
            "Wed, 14 Dec 2026 00:00:00 GMT",
            "application/json",
            "/api/v10/assemblies/d/abc/w/def/e/ghi",
            "includeMateFeatures=true",
        );
        let sig2 = sign_request(
            &cfg,
            "GET",
            "nonce12345678901234567890",
            "Wed, 14 Dec 2026 00:00:00 GMT",
            "application/json",
            "/api/v10/assemblies/d/abc/w/def/e/ghi",
            "includeMateFeatures=true",
        );
        assert_eq!(sig1, sig2);
        assert!(sig1.starts_with("On test_access:HmacSHA256:"));
    }
}
