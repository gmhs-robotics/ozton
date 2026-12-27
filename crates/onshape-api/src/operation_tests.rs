use super::*;
use crate::Operation;

#[test]
fn every_operation_builds_a_url() {
    let base = Url::parse("https://cad.onshape.com").unwrap();
    for operation in Operation::ALL {
        let endpoint = operation.endpoint();
        let mut request = operation.request();
        for template in endpoint.path.split('{').skip(1) {
            let (name, _) = template.split_once('}').unwrap();
            request = request.path(name, "fixture");
        }
        for name in endpoint.required_query {
            request = request.query(name, "fixture");
        }
        for name in endpoint.required_headers {
            request = request.header(name, "fixture").unwrap();
        }
        if endpoint.requires_body {
            request = request.body("application/json", b"{}".to_vec());
        }
        let url = request.url(base.clone()).unwrap();
        assert_eq!(Operation::from_id(endpoint.id), Some(*operation));
        assert_eq!(url.origin(), base.origin());
        assert!(!url.path().contains(['{', '}']));
    }
}

#[test]
fn path_and_query_values_stay_in_their_own_components() {
    let base = Url::parse("https://cad.onshape.com").unwrap();
    let url = Operation::GetAttachment
        .request()
        .path("cid", "comment")
        .path("fdid", "folder/file")
        .path("ext", "bin")
        .query("label", "a + b")
        .query("label", "c&d")
        .url(base)
        .unwrap();
    assert!(
        url.path()
            .ends_with("/comment/attachment/folder%2Ffile.bin")
    );
    assert_eq!(url.query(), Some("label=a%20%2B%20b&label=c%26d"));
}

#[test]
fn required_path_query_and_body_are_checked_before_networking() {
    let base = Url::parse("https://cad.onshape.com").unwrap();
    assert!(
        Operation::GetAttachment
            .request()
            .url(base.clone())
            .is_err()
    );
    assert!(
        Operation::CreateDocument
            .request()
            .url(base.clone())
            .is_err()
    );
    assert!(
        Operation::GetDocumentsByName
            .request()
            .path("cid", "company")
            .url(base)
            .is_err()
    );
}
