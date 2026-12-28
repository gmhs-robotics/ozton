//! The selected origin, bearer and TLS leaf form one atomic pairing. Never
//! store them in the project, exported preferences or the journal.
use std::{
    fs, io,
    net::SocketAddr,
    path::{Path, PathBuf},
};

use rustls::pki_types::PrivatePkcs8KeyDer;
use serde::{Deserialize, Serialize};

use super::tls;
use crate::HubError;

#[derive(Serialize, Deserialize)]
pub(super) struct Pairing {
    pub address: SocketAddr,
    pub token: String,
    certificate: Vec<u8>,
    private_key: Vec<u8>,
}

fn location() -> Result<PathBuf, HubError> {
    let dir = ozton_analysis::paths::settings_dir();
    if !dir.is_absolute() {
        return Err("Cannot save Hub pairing without a user settings directory".into());
    }
    Ok(dir.join("companion.json"))
}

pub(crate) fn forget() -> Result<(), HubError> {
    match fs::remove_file(location()?) {
        Ok(()) => Ok(()),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
    }
}

pub(crate) fn saved_address() -> Result<Option<SocketAddr>, HubError> {
    Ok(Pairing::load(&location()?)?.map(|p| p.address))
}

impl Pairing {
    fn load(path: &Path) -> Result<Option<Self>, HubError> {
        match fs::read(path) {
            Ok(bytes) => {
                let saved: Self = serde_json::from_slice(&bytes)
                    .map_err(|_| "Unreadable Hub pairing. Stop and forget it to pair again.")?;
                if saved.token.len() != 48 || !saved.token.bytes().all(|b| b.is_ascii_hexdigit()) {
                    return Err("Invalid Hub pairing".into());
                }
                Ok(Some(saved))
            }
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(e.into()),
        }
    }

    pub fn open(address: SocketAddr) -> Result<(Self, bool), HubError> {
        if !address.ip().is_loopback() {
            if let Some(saved) = Self::load(&location()?)?.filter(|p| p.address == address) {
                return Ok((saved, false));
            }
        }
        Ok((Self::generate(address)?, true))
    }

    fn generate(address: SocketAddr) -> Result<Self, HubError> {
        let mut random = [0; 24];
        getrandom::fill(&mut random)?;
        let (certificate, private_key) = if address.ip().is_loopback() {
            (Vec::new(), Vec::new())
        } else {
            tls::certificate(address).map_err(io::Error::other)?
        };
        Ok(Self {
            address,
            token: hex::encode(random),
            certificate,
            private_key,
        })
    }

    pub fn identity(&self) -> io::Result<tls::Identity> {
        tls::Identity::with_certificate(
            self.address,
            self.certificate.clone().into(),
            PrivatePkcs8KeyDer::from(self.private_key.clone()).into(),
        )
    }

    pub fn save(&self) -> Result<(), HubError> {
        self.save_at(&location()?)
    }

    fn save_at(&self, path: &Path) -> Result<(), HubError> {
        let dir = path.parent().expect("settings directory");
        fs::create_dir_all(dir)?;
        // NamedTempFile creates owner-only files on Unix before writing any secrets.
        let file = tempfile::NamedTempFile::new_in(dir)?;
        serde_json::to_writer(file.as_file(), self)?;
        file.as_file().sync_all()?;
        file.persist(path)?;
        Ok(())
    }
}

#[test]
fn reopening_preserves_the_exact_leaf_and_bearer() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("companion.json");
    let address = "192.168.2.1:8710".parse().unwrap();
    let first = Pairing::generate(address).unwrap();
    first.save_at(&path).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(fs::metadata(&path).unwrap().permissions().mode() & 0o077, 0);
    }
    let saved = Pairing::load(&path).unwrap().unwrap();
    assert_eq!(saved.address, address);
    assert!(first.token == saved.token);
    assert_eq!(
        first.identity().unwrap().fingerprint(),
        saved.identity().unwrap().fingerprint()
    );
    fs::remove_file(&path).unwrap();
    assert!(Pairing::load(&path).unwrap().is_none());
    assert!(Pairing::generate(address).unwrap().token != saved.token);
}
