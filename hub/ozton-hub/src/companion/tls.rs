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
    pki_types::{CertificateDer, PrivateKeyDer, PrivatePkcs8KeyDer},
    ServerConfig,
};
use sha2::{Digest, Sha256};
use tokio::{net::TcpStream, task::JoinSet};
use tokio_rustls::TlsAcceptor;

const MAX_CONNECTIONS: usize = 32;
const HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(5);
const HEADER_TIMEOUT: Duration = Duration::from_secs(10);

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
    pub(super) fn generate(address: SocketAddr) -> io::Result<Self> {
        let ip = private_ipv4(address.ip())?;
        let (certificate, key) = certificate(ip).map_err(io::Error::other)?;
        Self::with_certificate(address, certificate, key)
    }

    fn with_certificate(
        address: SocketAddr,
        certificate: CertificateDer<'static>,
        key: PrivateKeyDer<'static>,
    ) -> io::Result<Self> {
        let fingerprint = format!("{:x}", Sha256::digest(certificate.as_ref()));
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
        IpAddr::V4(ip) if ip.is_private() => Ok(ip),
        _ => Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "Use this host’s specific private IPv4 address for direct companion access",
        )),
    }
}

fn certificate(
    ip: Ipv4Addr,
) -> Result<(CertificateDer<'static>, PrivateKeyDer<'static>), rcgen::Error> {
    let key = KeyPair::generate()?;
    let mut params = CertificateParams::new(vec![ip.to_string()])?;
    let now = time::OffsetDateTime::now_utc();
    params.not_before = now - time::Duration::days(1);
    params.not_after = now + time::Duration::days(365);
    params
        .distinguished_name
        .push(DnType::CommonName, "Ozton Hub Companion");
    params.key_usages = vec![KeyUsagePurpose::DigitalSignature];
    params.extended_key_usages = vec![ExtendedKeyUsagePurpose::ServerAuth];
    let certificate = params.self_signed(&key)?;
    Ok((
        certificate.der().clone(),
        PrivatePkcs8KeyDer::from(key.serialize_der()).into(),
    ))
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

#[cfg(test)]
mod tests;
