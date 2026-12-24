use std::sync::Mutex;

use rustls::{pki_types::ServerName, ClientConfig, RootCertStore};
use serde_json::json;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio_rustls::TlsConnector;

use super::*;
use crate::companion::{http, Data};

#[test]
fn direct_address_requires_rfc1918_ipv4() -> Result<(), Box<dyn std::error::Error>> {
    for ip in ["10.0.0.1", "192.168.7.42", "172.20.10.2"] {
        assert!(private_ipv4(ip.parse()?).is_ok(), "{ip}");
    }
    for ip in [
        "0.0.0.0",
        "127.0.0.1",
        "100.64.0.1",
        "169.254.1.2",
        "172.32.10.2",
        "8.8.8.8",
        "224.0.0.1",
        "::",
        "fd00::1",
        "::ffff:192.168.7.42",
    ] {
        let result = bind(SocketAddr::new(ip.parse()?, 0));
        assert!(
            matches!(result, Err(error) if error.kind() == io::ErrorKind::InvalidInput),
            "{ip}"
        );
    }
    Ok(())
}

#[tokio::test]
async fn serves_the_paired_leaf_and_router_over_tls() -> Result<(), Box<dyn std::error::Error>> {
    let address: SocketAddr = "192.168.7.42:8710".parse()?;
    let (certificate, key) = certificate(private_ipv4(address.ip())?)?;
    let mut roots = RootCertStore::empty();
    roots.add(certificate.clone())?;
    let identity = Identity::with_certificate(address, certificate, key)?;
    assert_eq!(identity.fingerprint().len(), 64);

    // Exercise the TLS connection independently of the private-address policy.
    let listener = tokio::net::TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).await?;
    let loopback = listener.local_addr()?;
    let project = tempfile::tempdir()?;
    let data = Arc::new(Mutex::new(Data {
        runs_dir: Some(project.path().join("runs")),
        ..Data::default()
    }));
    super::super::cameras::store(&data, "tls".into(), |camera, _, _| {
        camera.recording_enabled = true;
        Ok(axum::http::StatusCode::NO_CONTENT)
    })
    .unwrap();
    let router = http::router("test-only".into(), data.clone());
    let server = async {
        let (stream, _) = listener.accept().await?;
        serve_connection(stream, identity.acceptor.clone(), router).await;
        io::Result::Ok(())
    };
    let client = async {
        let config = ClientConfig::builder_with_provider(
            rustls::crypto::aws_lc_rs::default_provider().into(),
        )
        .with_protocol_versions(&[&rustls::version::TLS13])?
        .with_root_certificates(roots)
        .with_no_client_auth();
        let connector = TlsConnector::from(Arc::new(config));
        let mut stream = connector
            .connect(
                ServerName::IpAddress(address.ip().into()),
                TcpStream::connect(loopback).await?,
            )
            .await?;
        let chain = stream
            .get_ref()
            .1
            .peer_certificates()
            .ok_or("missing TLS peer certificate")?;
        let [leaf] = chain else {
            return Err("expected a single leaf certificate".into());
        };
        assert_eq!(
            format!("{:x}", Sha256::digest(leaf.as_ref())),
            identity.fingerprint()
        );
        let mut pose: serde_json::Value =
            serde_json::from_str(include_str!("../../../companion/v1/pose.json"))?;
        pose["capture_time_unix_us"] = 1_000_000.into();
        pose["field_map"] = json!(crate::field_map::field_map().identity);
        let mut next = pose.clone();
        next["sequence"] = 2.into();
        next["capture_time_unix_us"] = 1_008_333.into();
        let body = super::super::tests::ozlog_batch(&[pose, next]);
        let request = format!(
            "POST /v1/cameras/tls/poses HTTP/1.1\r\nHost: 192.168.7.42\r\nAuthorization: Bearer test-only\r\nContent-Type: {}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            super::super::pose_wire::MEDIA_TYPE,
            body.len()
        );
        stream.write_all(request.as_bytes()).await?;
        stream.write_all(&body).await?;
        let mut response = String::new();
        stream.read_to_string(&mut response).await?;
        assert!(
            response.starts_with("HTTP/1.1 204 No Content\r\n"),
            "{response}"
        );
        Ok::<(), Box<dyn std::error::Error>>(())
    };
    let (server, client) = tokio::time::timeout(Duration::from_secs(5), async {
        tokio::join!(server, client)
    })
    .await?;
    server?;
    client?;
    let file = {
        let mut data = data.lock().unwrap();
        std::fs::File::open(data.camera_snapshots()["tls"].recording_path().unwrap())?
    };
    let sessions = ozton_analysis::log::parse(file)?;
    let recording = &sessions[0];
    let timestamps: Vec<_> = recording.streams["CAMERA_POSE"]
        .iter()
        .map(|&index| recording.rows[index].timestamp_us)
        .collect();
    assert_eq!(timestamps, [Some(1_000_000), Some(1_008_333)]);
    Ok(())
}
