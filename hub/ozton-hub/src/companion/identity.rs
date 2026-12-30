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
    #[serde(default)]
    pub mcp_approvals: bool,
    #[serde(default)]
    pub controls: bool,
    #[serde(default)]
    // Old pairings wrote motion=false even when the switch was never touched.
    // Persist only the new explicit opt-out so existing devices get the default.
    pub images_only: bool,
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
    pub(super) fn update(token: &str, apply: impl FnOnce(&mut Self)) -> Result<(), HubError> {
        let path = location()?;
        let mut pairing = Self::load(&path)?
            .filter(|saved| saved.token == token)
            .ok_or("Pairing changed. Reconnect the iPhone listener.")?;
        apply(&mut pairing);
        pairing.save_at(&path)
    }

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
        if address.ip().is_loopback() {
            return Ok((Self::generate(address)?, true));
        }
        Self::open_at(address, &location()?)
    }

    fn open_at(address: SocketAddr, path: &Path) -> Result<(Self, bool), HubError> {
        if let Some(saved) = Self::load(path)?.filter(|p| p.address == address) {
            if !tls::needs_renewal(&saved.certificate)? {
                return Ok((saved, false));
            }
        }
        // Replace the bearer along with the leaf. The listener commits both after binding.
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
            mcp_approvals: false,
            controls: false,
            images_only: false,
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
    let mut first = Pairing::generate(address).unwrap();
    assert!(!first.mcp_approvals);
    assert!(!first.controls && !first.images_only);
    first.images_only = true;
    first.controls = true;
    first.mcp_approvals = true;
    first.save_at(&path).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(fs::metadata(&path).unwrap().permissions().mode() & 0o077, 0);
    }
    let (saved, fresh) = Pairing::open_at(address, &path).unwrap();
    assert!(!fresh);
    assert!(saved.mcp_approvals && saved.controls && saved.images_only);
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

#[test]
fn default_motion_upgrades_old_pairings_without_granting_controls() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("companion.json");
    let address = "192.168.2.1:8710".parse().unwrap();
    let first = Pairing::generate(address).unwrap();
    let mut legacy = serde_json::to_value(first).unwrap();
    legacy.as_object_mut().unwrap().remove("images_only");
    for old in [None, Some(false), Some(true)] {
        if let Some(value) = old {
            legacy["motion"] = value.into();
        }
        fs::write(&path, serde_json::to_vec(&legacy).unwrap()).unwrap();
        let (loaded, fresh) = Pairing::open_at(address, &path).unwrap();
        assert!(!fresh && !loaded.images_only);
        assert!(!loaded.controls && !loaded.mcp_approvals);
    }
}

#[test]
fn incompatible_or_expired_pairings_are_replaced_once() {
    use time::{Duration, OffsetDateTime};
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("companion.json");
    let address: SocketAddr = "100.64.0.1:8710".parse().unwrap();
    let now = OffsetDateTime::now_utc();
    for (start, end) in [(-1, 3650), (-366, -1)] {
        let mut old = Pairing::generate(address).unwrap();
        old.mcp_approvals = true;
        let mut params = rcgen::CertificateParams::new(vec![address.ip().to_string()]).unwrap();
        params.not_before = now + Duration::days(start);
        params.not_after = now + Duration::days(end);
        let key = rcgen::KeyPair::generate().unwrap();
        old.certificate = params.self_signed(&key).unwrap().der().to_vec();
        old.private_key = key.serialize_der();
        old.save_at(&path).unwrap();

        let (new, fresh) = Pairing::open_at(address, &path).unwrap();
        assert!(fresh);
        assert!(!new.mcp_approvals);
        assert!(old.token != new.token);
        assert!(old.certificate != new.certificate);
        assert!(Pairing::load(&path).unwrap().unwrap().token == old.token);
        new.save_at(&path).unwrap();
        let (reopened, fresh) = Pairing::open_at(address, &path).unwrap();
        assert!(!fresh);
        assert!(new.token == reopened.token);
        assert!(new.certificate == reopened.certificate);
    }
}
