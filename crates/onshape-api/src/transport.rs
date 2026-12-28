use std::{fs, io::Write, time::SystemTime};

use sha2::{Digest, Sha256};
use ureq::http::{HeaderMap, Request as HttpRequest};
use url::Url;

use crate::{Error, OnshapeClient, OnshapeRef, Request, Response, RevisionKind, sign_request};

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
    pub(crate) fn read_cad<T>(
        &self,
        r: &OnshapeRef,
        request: Request,
        ext: &str,
        decode: impl Fn(&[u8]) -> Result<T, Error>,
    ) -> Result<T, Error> {
        r.validate()?;
        let url = request.url(self.origin()?)?;
        let cache = self
            .cfg
            .cache_dir
            .as_ref()
            .filter(|_| r.wvm_type != RevisionKind::Workspace)
            .map(|dir| {
                dir.join(format!(
                    "{}.{ext}",
                    hex::encode(Sha256::digest(url.as_str()))
                ))
            });
        if let Some(file) = &cache
            && let Ok(bytes) = fs::read(file)
        {
            return decode(&bytes);
        }

        let bytes = self
            .fetch_with_redirects(url, "GET", &request.accept, &request.headers, None)?
            .into_success()?
            .body;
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

    fn origin(&self) -> Result<Url, Error> {
        let base = Url::parse(&self.cfg.base_url)
            .map_err(|_| Error::Invalid("invalid Onshape origin".into()))?;
        if !valid_origin(&base) {
            return Err(Error::Invalid("invalid Onshape HTTPS origin".into()));
        }
        Ok(base)
    }

    pub fn execute(&self, request: Request) -> Result<Response, Error> {
        let url = request.url(self.origin()?)?;
        self.fetch_with_redirects(
            url,
            request.endpoint.method,
            &request.accept,
            &request.headers,
            request
                .body
                .as_ref()
                .map(|(media, bytes)| (media.as_str(), bytes.as_slice())),
        )
    }

    fn fetch_with_redirects(
        &self,
        mut current: Url,
        mut method: &str,
        accept: &str,
        headers: &HeaderMap,
        mut body: Option<(&str, &[u8])>,
    ) -> Result<Response, Error> {
        let origin = current.origin();
        for _ in 0..5 {
            let same_origin = current.origin() == origin;
            let mut req = HttpRequest::builder()
                .method(method)
                .uri(current.as_str())
                .header("Accept", accept);
            if same_origin {
                if let Some(target) = req.headers_mut() {
                    target.extend(headers.clone());
                }
                let content_type = body.map_or("application/json", |(media, _)| media);
                req = req.header("Content-Type", content_type);
                if let Some(token) = &self.bearer_token {
                    req = req.header("Authorization", format!("Bearer {token}"));
                } else {
                    let date = httpdate::fmt_http_date(SystemTime::now());
                    let mut random = [0u8; 16];
                    getrandom::fill(&mut random)
                        .map_err(|_| Error::Api("cannot generate request nonce".into()))?;
                    let nonce = format!("{:032x}", u128::from_be_bytes(random));
                    let auth = sign_request(
                        &self.cfg,
                        method,
                        &nonce,
                        &date,
                        content_type,
                        current.path(),
                        current.query().unwrap_or(""),
                    );
                    req = req
                        .header("On-Nonce", nonce)
                        .header("Date", date)
                        .header("Authorization", auth);
                }
            }

            let bad_request = |_| Error::Invalid("invalid Onshape HTTP request".into());
            let response = if let Some((_, bytes)) = body {
                self.agent.run(req.body(bytes).map_err(bad_request)?)
            } else {
                self.agent.run(req.body(()).map_err(bad_request)?)
            };
            let mut response =
                response.map_err(|_| Error::Api("Onshape API request failed".into()))?;
            let status = response.status();
            if matches!(status.as_u16(), 301 | 302 | 303 | 307 | 308) {
                let location = response
                    .headers()
                    .get("location")
                    .and_then(|v| v.to_str().ok())
                    .ok_or(Error::Redirect)?;
                let next = current.join(location).map_err(|_| Error::Redirect)?;
                if status.as_u16() == 303 && method != "HEAD" {
                    method = "GET";
                    body = None;
                }
                if !next.username().is_empty()
                    || next.password().is_some()
                    || !(next.scheme() == "https" || next.origin() == origin)
                    || (next.origin() != origin
                        && (body.is_some() || !matches!(method, "GET" | "HEAD")))
                    || (matches!(status.as_u16(), 301 | 302) && !matches!(method, "GET" | "HEAD"))
                {
                    return Err(Error::Redirect);
                }
                current = next;
                continue;
            }

            let headers = response.headers().clone();
            let body = response
                .body_mut()
                .with_config()
                .limit(512 * 1024 * 1024)
                .read_to_vec()
                .map_err(|_| Error::Api("failed to read Onshape response".into()))?;
            return Ok(Response {
                status,
                headers,
                body,
            });
        }
        Err(Error::RedirectLimit)
    }
}
