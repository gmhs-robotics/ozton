//! HTTPS transport for an explicitly selected private IPv4 endpoint.

use std::{
    io,
    net::{IpAddr, Ipv4Addr, SocketAddr},
    sync::Arc,
    time::Duration,
};

use axum::Router;
use hyper::server::conn::http1;
use hyper_util::{
    rt::{TokioIo, TokioTimer},
    service::TowerToHyperService,
};
use rcgen::{CertificateParams, DnType, ExtendedKeyUsagePurpose, KeyPair, KeyUsagePurpose};
use rustls::{
    pki_types::{CertificateDer, PrivateKeyDer},
    ServerConfig,
};
use sha2::{Digest, Sha256};
use tokio::{net::TcpStream, task::JoinSet};
use tokio_rustls::TlsAcceptor;

const MAX_CONNECTIONS: usize = 32;
const HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(5);
const HEADER_TIMEOUT: Duration = Duration::from_secs(10);
// Apple SSL policy counts the entire interval, including our clock skew allowance.
// https://support.apple.com/en-us/103769
const MAX_LEAF_LIFETIME: time::Duration = time::Duration::days(825);

pub(super) fn bind(address: SocketAddr) -> io::Result<std::net::TcpListener> {
    private_ipv4(address.ip())?;
    std::net::TcpListener::bind(address)
}

pub(super) struct Identity {
    address: SocketAddr,
    fingerprint: String,
    acceptor: TlsAcceptor,
}

impl Identity {
    pub(super) fn with_certificate(
        address: SocketAddr,
        certificate: CertificateDer<'static>,
        key: PrivateKeyDer<'static>,
    ) -> io::Result<Self> {
        let fingerprint = hex::encode(Sha256::digest(certificate.as_ref()));
        let mut config = ServerConfig::builder_with_provider(
            rustls::crypto::aws_lc_rs::default_provider().into(),
        )
        .with_protocol_versions(&[&rustls::version::TLS13])
        .map_err(io::Error::other)?
        .with_no_client_auth()
        .with_single_cert(vec![certificate], key)
        .map_err(io::Error::other)?;
        config.alpn_protocols = vec![b"http/1.1".to_vec()];
        config.send_tls13_tickets = 0;
        Ok(Self {
            address,
            fingerprint,
            acceptor: TlsAcceptor::from(Arc::new(config)),
        })
    }

    /// Lowercase hexadecimal SHA-256 of the exact DER-encoded leaf certificate.
    pub(super) fn fingerprint(&self) -> &str {
        &self.fingerprint
    }

    /// Takes the listener already bound to the address used to generate this identity.
    pub(super) async fn serve(
        self,
        listener: tokio::net::TcpListener,
        router: Router,
    ) -> io::Result<()> {
        if listener.local_addr()? != self.address {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "Direct companion TLS identity does not match the bound address",
            ));
        }
        serve_connections(listener, self.acceptor, router).await;
        Ok(())
    }
}

fn private_ipv4(ip: IpAddr) -> io::Result<Ipv4Addr> {
    match ip {
        IpAddr::V4(ip) if ip.is_private() || super::tailscale_range(ip) => Ok(ip),
        _ => Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "Use this host’s specific private IPv4 address for direct companion access",
        )),
    }
}

pub(super) fn certificate(address: SocketAddr) -> Result<(Vec<u8>, Vec<u8>), rcgen::Error> {
    let ip = address.ip();
    let key = KeyPair::generate()?;
    let mut params = CertificateParams::new(vec![ip.to_string()])?;
    let now = time::OffsetDateTime::now_utc();
    params.not_before = now - time::Duration::days(1);
    params.not_after = params.not_before + MAX_LEAF_LIFETIME;
    params
        .distinguished_name
        .push(DnType::CommonName, "Ozton Hub Companion");
    params.key_usages = vec![KeyUsagePurpose::DigitalSignature];
    params.extended_key_usages = vec![ExtendedKeyUsagePurpose::ServerAuth];
    let certificate = params.self_signed(&key)?;
    Ok((certificate.der().to_vec(), key.serialize_der()))
}

/// Older builds persisted ten-year leaves that fail iOS trust even with a matching pin.
pub(super) fn needs_renewal(der: &[u8]) -> io::Result<bool> {
    let (_, leaf) = x509_parser::parse_x509_certificate(der)
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "Invalid saved Hub certificate"))?;
    let validity = leaf.validity();
    let expires = validity.not_after.to_datetime();
    Ok(
        expires - validity.not_before.to_datetime() > MAX_LEAF_LIFETIME
            || expires <= time::OffsetDateTime::now_utc(),
    )
}

#[test]
fn companion_leaf_fits_apple_server_trust_lifetime() {
    for address in ["100.64.0.1:8710", "192.168.1.1:8710"] {
        let (der, _) = certificate(address.parse().unwrap()).unwrap();
        let (_, leaf) = x509_parser::parse_x509_certificate(&der).unwrap();
        let validity = leaf.validity();
        assert!(validity.is_valid());
        let lifetime = validity.not_after.to_datetime() - validity.not_before.to_datetime();
        assert!(
            lifetime <= time::Duration::days(825),
            "{address}: {lifetime}"
        );
    }
}

async fn serve_connections(
    mut listener: tokio::net::TcpListener,
    acceptor: TlsAcceptor,
    router: Router,
) {
    // Dropping the serving future aborts live connections as well as pending handshakes.
    let mut connections = JoinSet::new();
    loop {
        tokio::select! {
            (stream, peer) = axum::serve::Listener::accept(&mut listener), if connections.len() < MAX_CONNECTIONS => {
                if private_ipv4(peer.ip()).is_ok() {
                    connections.spawn(serve_connection(stream, acceptor.clone(), router.clone()));
                }
            }
            _ = connections.join_next(), if !connections.is_empty() => {}
        }
    }
}

async fn serve_connection(stream: TcpStream, acceptor: TlsAcceptor, router: Router) {
    let _ = stream.set_nodelay(true);
    let Ok(Ok(stream)) = tokio::time::timeout(HANDSHAKE_TIMEOUT, acceptor.accept(stream)).await
    else {
        return;
    };
    let _ = http1::Builder::new()
        .timer(TokioTimer::new())
        .header_read_timeout(HEADER_TIMEOUT)
        .serve_connection(TokioIo::new(stream), TowerToHyperService::new(router))
        .await;
}
