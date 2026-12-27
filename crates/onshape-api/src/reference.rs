use serde::{Deserialize, Serialize};

use crate::Error;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum RevisionKind {
    #[serde(rename = "w")]
    Workspace,
    #[serde(rename = "v")]
    Version,
    #[serde(rename = "m")]
    Microversion,
}

impl RevisionKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Workspace => "w",
            Self::Version => "v",
            Self::Microversion => "m",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct OnshapeRef {
    pub document_id: String,
    pub wvm_type: RevisionKind,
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
            wvm_type: match *wvm {
                "w" => RevisionKind::Workspace,
                "v" => RevisionKind::Version,
                "m" => RevisionKind::Microversion,
                _ => return Err(invalid()),
            },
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
            self.wvm_type.as_str(),
            self.wvm_id,
            self.element_id
        )
    }

    pub fn pin_workspace(&self, microversion: &str) -> Result<Self, Error> {
        if self.wvm_type != RevisionKind::Workspace {
            return Ok(self.clone());
        }
        let pinned = Self {
            wvm_type: RevisionKind::Microversion,
            wvm_id: microversion.into(),
            ..self.clone()
        };
        pinned.validate().map_err(|_| {
            Error::Api("Onshape assembly response is missing a valid document microversion".into())
        })?;
        Ok(pinned)
    }

    pub(crate) fn validate(&self) -> Result<(), Error> {
        if [&self.document_id, &self.wvm_id, &self.element_id]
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

#[cfg(test)]
mod tests {
    use super::{OnshapeRef, RevisionKind};

    #[test]
    fn parses_onshape_document_urls_across_w_v_m() {
        let w = OnshapeRef::parse_url(
            "https://cad.onshape.com/documents/26fe68177a600b01c235a3c9/w/f653737bd8374b60075b91f8/e/d6ea4f60efd5a2aee846f824",
        )
        .unwrap();
        assert_eq!(w.document_id, "26fe68177a600b01c235a3c9");
        assert_eq!(w.wvm_type, RevisionKind::Workspace);
        assert_eq!(w.wvm_id, "f653737bd8374b60075b91f8");
        assert_eq!(w.element_id, "d6ea4f60efd5a2aee846f824");

        let v = OnshapeRef::parse_url(
            "https://cad.onshape.com/documents/doc1/v/ver2/e/elem3?configuration=default",
        )
        .unwrap();
        assert_eq!(v.wvm_type, RevisionKind::Version);
        assert_eq!(serde_json::to_value(&v).unwrap()["wvm_type"], "v");
        assert_eq!(v.element_id, "elem3");

        assert!(OnshapeRef::parse_url("/tmp/assembly.json").is_err());
        assert!(OnshapeRef::parse_url("http://cad.onshape.com/documents/a/w/b/e/c").is_err());
    }
}
