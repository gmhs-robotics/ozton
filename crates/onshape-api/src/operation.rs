use std::collections::BTreeMap;

use serde::{Serialize, de::DeserializeOwned};
use ureq::http::{HeaderMap, StatusCode};
use url::Url;

use crate::{API_VERSION, Error, OnshapeClient};

pub struct Endpoint {
    pub id: &'static str,
    pub method: &'static str,
    pub path: &'static str,
    pub required_query: &'static [&'static str],
    pub required_headers: &'static [&'static str],
    pub requires_body: bool,
}

macro_rules! define_operations {
    ($($variant:ident => ($id:literal, $method:literal, $path:literal, $query:expr, $headers:expr, $body:literal),)*) => {
        /// Operations in the public Onshape OpenAPI schema.
        #[derive(Clone, Copy, Debug, Eq, PartialEq)]
        pub enum Operation { $($variant,)* }

        impl Operation {
            pub const ALL: &'static [Self] = &[$(Self::$variant,)*];

            pub const fn endpoint(self) -> &'static $crate::Endpoint {
                match self {
                    $(Self::$variant => &$crate::Endpoint {
                        id: $id, method: $method, path: $path,
                        required_query: $query, required_headers: $headers, requires_body: $body,
                    },)*
                }
            }

            pub fn from_id(id: &str) -> Option<Self> {
                match id { $($id => Some(Self::$variant),)* _ => None }
            }

            pub fn request(self) -> $crate::Request {
                $crate::Request::new(self.endpoint())
            }
        }
    };
}
pub(crate) use define_operations;

/// A documented REST call. Repeated query keys encode array query parameters.
pub struct Request {
    pub(crate) endpoint: &'static Endpoint,
    version: u16,
    path: BTreeMap<String, String>,
    query: Vec<(String, String)>,
    pub(crate) headers: HeaderMap,
    pub(crate) body: Option<(String, Vec<u8>)>,
    pub(crate) accept: String,
}

impl Request {
    pub(crate) fn new(endpoint: &'static Endpoint) -> Self {
        Self {
            endpoint,
            version: API_VERSION,
            path: BTreeMap::new(),
            query: Vec::new(),
            headers: HeaderMap::new(),
            body: None,
            accept: "*/*".into(),
        }
    }

    pub fn api_version(mut self, version: u16) -> Self {
        self.version = version;
        self
    }

    pub fn path(mut self, name: &str, value: impl ToString) -> Self {
        self.path.insert(name.into(), value.to_string());
        self
    }

    pub fn query(mut self, name: &str, value: impl ToString) -> Self {
        self.query.push((name.into(), value.to_string()));
        self
    }

    /// Sets API-specific headers, such as If-None-Match.
    pub fn header(mut self, name: &str, value: &str) -> Result<Self, Error> {
        let name = ureq::http::HeaderName::try_from(name)
            .map_err(|_| Error::Invalid("invalid request header name".into()))?;
        if !matches!(name.as_str(), "if-none-match") {
            return Err(Error::Invalid(format!("unsupported API header {name}")));
        }
        let value = ureq::http::HeaderValue::try_from(value)
            .map_err(|_| Error::Invalid("invalid request header value".into()))?;
        self.headers.insert(name, value);
        Ok(self)
    }

    pub fn accept(mut self, media_type: &str) -> Self {
        self.accept = media_type.into();
        self
    }

    pub fn json(self, value: &impl Serialize) -> Result<Self, Error> {
        Ok(self.body("application/json", serde_json::to_vec(value)?))
    }

    /// Use for binary payloads and encoded multipart bodies, including the boundary in the media type.
    pub fn body(mut self, media_type: &str, bytes: Vec<u8>) -> Self {
        self.body = Some((media_type.into(), bytes));
        self
    }

    pub fn send(self, client: &OnshapeClient) -> Result<Response, Error> {
        client.execute(self)
    }

    pub(crate) fn url(&self, mut base: Url) -> Result<Url, Error> {
        let invalid = |reason: &str| Error::Invalid(format!("{}: {reason}", self.endpoint.id));
        let mut used = 0;
        {
            let mut path = base
                .path_segments_mut()
                .map_err(|_| invalid("invalid origin"))?;
            path.clear().push("api").push(&format!("v{}", self.version));
            for segment in self.endpoint.path.trim_start_matches('/').split('/') {
                let mut expanded = String::new();
                let mut rest = segment;
                while let Some((prefix, parameter)) = rest.split_once('{') {
                    let (name, suffix) = parameter
                        .split_once('}')
                        .ok_or_else(|| invalid("invalid endpoint path template"))?;
                    let value = self
                        .path
                        .get(name)
                        .ok_or_else(|| invalid(&format!("missing path parameter {name}")))?;
                    if value.is_empty() || matches!(value.as_str(), "." | "..") {
                        return Err(invalid(&format!("invalid path parameter {name}")));
                    }
                    expanded.push_str(prefix);
                    expanded.push_str(value);
                    rest = suffix;
                    used += 1;
                }
                expanded.push_str(rest);
                path.push(&expanded);
            }
        }
        if self.path.len() != used {
            return Err(invalid("unexpected path parameter"));
        }
        for name in self.endpoint.required_query {
            if !self.query.iter().any(|(key, _)| key == name) {
                return Err(invalid(&format!("missing query parameter {name}")));
            }
        }
        for name in self.endpoint.required_headers {
            if !self.headers.contains_key(*name) {
                return Err(invalid(&format!("missing header {name}")));
            }
        }
        if self.endpoint.requires_body && self.body.is_none() {
            return Err(invalid("missing request body"));
        }
        if !self.query.is_empty() {
            base.query_pairs_mut().extend_pairs(&self.query);
            // Onshape signs and decodes URL query components with percent-encoded spaces.
            if let Some(query) = base.query().filter(|query| query.contains('+')) {
                base.set_query(Some(&query.replace('+', "%20")));
            }
        }
        Ok(base)
    }
}

/// HTTP response, including errors, empty responses and binary exports.
pub struct Response {
    pub status: StatusCode,
    pub headers: HeaderMap,
    pub body: Vec<u8>,
}

impl Response {
    pub fn into_success(self) -> Result<Self, Error> {
        if self.status.is_success() {
            Ok(self)
        } else {
            Err(Error::Status(self.status.as_u16()))
        }
    }

    pub fn json<T: DeserializeOwned>(self) -> Result<T, Error> {
        Ok(serde_json::from_slice(&self.into_success()?.body)?)
    }
}

#[cfg(test)]
#[path = "operation_tests.rs"]
mod tests;
