use serde::{Deserialize, Serialize};

use crate::Error;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct OnshapeRef {
    pub document_id: String,
    pub wvm_type: String,
    pub wvm_id: String,
    pub element_id: String,
}

impl OnshapeRef {
    pub fn parse_url(url: &str) -> Result<Self, Error> {
        let invalid = || {
            Error::Invalid(
                "expected an Onshape document element URL (https://cad.onshape.com/documents/<did>/{w|v|m}/<id>/e/<eid>)".into(),
            )
        };
        let uri = url::Url::parse(url.trim()).map_err(|_| invalid())?;
        if uri.scheme() != "https"
            || uri.host().is_none()
            || !uri.username().is_empty()
            || uri.password().is_some()
        {
            return Err(invalid());
        }
        let parts = uri.path().trim_matches('/').split('/').collect::<Vec<_>>();
        let ["documents", did, wvm, id, "e", eid] = parts.as_slice() else {
            return Err(invalid());
        };
        let r = Self {
            document_id: (*did).to_string(),
            wvm_type: (*wvm).to_string(),
            wvm_id: (*id).to_string(),
            element_id: (*eid).to_string(),
        };
        r.validate()?;
        Ok(r)
    }

    pub fn canonical_url(&self, base_url: &str) -> String {
        format!(
            "{}/documents/{}/{}/{}/e/{}",
            base_url.trim_end_matches('/'),
            self.document_id,
            self.wvm_type,
            self.wvm_id,
            self.element_id
        )
    }

    pub fn pin_workspace(&self, microversion: &str) -> Result<Self, Error> {
        if self.wvm_type != "w" {
            return Ok(self.clone());
        }
        let pinned = Self {
            wvm_type: "m".into(),
            wvm_id: microversion.into(),
            ..self.clone()
        };
        pinned.validate().map_err(|_| {
            Error::Api("Onshape assembly response is missing a valid document microversion".into())
        })?;
        Ok(pinned)
    }

    pub(crate) fn validate(&self) -> Result<(), Error> {
        if !matches!(self.wvm_type.as_str(), "w" | "v" | "m")
            || [&self.document_id, &self.wvm_id, &self.element_id]
                .iter()
                .any(|s| {
                    s.is_empty()
                        || !s
                            .bytes()
                            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'-' | b'_'))
                })
        {
            return Err(Error::Invalid(
                "invalid Onshape document, revision, or element ID".into(),
            ));
        }
        Ok(())
    }
}
