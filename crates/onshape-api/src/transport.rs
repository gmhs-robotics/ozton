use std::{fs, io::Write, time::SystemTime};

use sha2::{Digest, Sha256};
use url::Url;

use crate::{Error, OnshapeClient, OnshapeRef, sign_request};

fn valid_origin(base: &Url) -> bool {
    let local = matches!(base.host_str(), Some("localhost" | "127.0.0.1" | "[::1]"));
    (base.scheme() == "https" || (local && base.scheme() == "http"))
        && base.username().is_empty()
        && base.password().is_none()
        && base.path() == "/"
        && base.query().is_none()
        && base.fragment().is_none()
}

impl OnshapeClient {
    pub(crate) fn get_path<T>(
        &self,
        r: &OnshapeRef,
        path: &str,
        query: &str,
        accept: &str,
        ext: &str,
        decode: impl Fn(&[u8]) -> Result<T, Error>,
    ) -> Result<T, Error> {
        r.validate()?;
        let base = Url::parse(&self.cfg.base_url)
            .map_err(|_| Error::Invalid("invalid Onshape origin".into()))?;
        if !valid_origin(&base) {
            return Err(Error::Invalid("invalid Onshape HTTPS origin".into()));
        }
        let mut initial_url = base.clone();
        initial_url.set_path(path);
        if !query.is_empty() {
            initial_url.set_query(Some(query));
        }
        let cache = self
            .cfg
            .cache_dir
            .as_ref()
            .filter(|_| r.wvm_type != "w")
            .map(|dir| dir.join(format!("{:x}.{ext}", Sha256::digest(initial_url.as_str()))));
        if let Some(file) = &cache
            && let Ok(bytes) = fs::read(file)
        {
            return decode(&bytes);
        }

        let bytes = self.fetch_with_redirects(initial_url, accept)?;
        let result = decode(&bytes)?;
        if let Some(file) = cache {
            let parent = file
                .parent()
                .ok_or_else(|| Error::Invalid("cache path has no parent".into()))?;
            fs::create_dir_all(parent)?;
            let mut tmp = tempfile::NamedTempFile::new_in(parent)?;
            tmp.write_all(&bytes)?;
            tmp.persist(file).map_err(|error| error.error)?;
        }
        Ok(result)
    }

    fn fetch_with_redirects(&self, mut current: Url, accept: &str) -> Result<Vec<u8>, Error> {
        let origin = current.origin();
        for _ in 0..5 {
            let mut req = self.agent.get(current.as_str()).header("Accept", accept);
            if current.origin() == origin {
                let date = httpdate::fmt_http_date(SystemTime::now());
                let mut random = [0u8; 16];
                getrandom::fill(&mut random)
                    .map_err(|_| Error::Api("cannot generate request nonce".into()))?;
                let nonce = format!("{:032x}", u128::from_be_bytes(random));
                let ct = "application/json";
                let auth = sign_request(
                    &self.cfg,
                    "GET",
                    &nonce,
                    &date,
                    ct,
                    current.path(),
                    current.query().unwrap_or(""),
                );
                req = req
                    .header("On-Nonce", &nonce)
                    .header("Date", &date)
                    .header("Content-Type", ct)
                    .header("Authorization", auth);
            }
            let mut response = req.call().map_err(|e| match e {
                ureq::Error::StatusCode(code) => Error::Status(code),
                _ => Error::Api("Onshape API request failed".into()),
            })?;
            let status = response.status().as_u16();
            if matches!(status, 301 | 302 | 303 | 307 | 308) {
                let location = response
                    .headers()
                    .get("location")
                    .and_then(|v| v.to_str().ok())
                    .ok_or(Error::Redirect)?;
                let next = current.join(location).map_err(|_| Error::Redirect)?;
                if !next.username().is_empty()
                    || next.password().is_some()
                    || !(next.scheme() == "https" || next.origin() == origin)
                {
                    return Err(Error::Redirect);
                }
                current = next;
                continue;
            }
            if !response.status().is_success() {
                return Err(Error::Status(status));
            }
            return response
                .body_mut()
                .with_config()
                .limit(512 * 1024 * 1024)
                .read_to_vec()
                .map_err(|_| Error::Api("failed to read Onshape response".into()));
        }
        Err(Error::RedirectLimit)
    }
}
