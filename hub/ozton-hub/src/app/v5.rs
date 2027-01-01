//! Non-blocking background monitor for plugged-in V5 Brains and Controllers.
mod target {
    //! A serial port alone does not establish a link to a Brain.
    use ozton_v5::{ControllerLink, DeviceKind, V5DeviceInfo};

    use super::V5Monitor;

    impl V5Monitor {
        pub(crate) fn deployment_port(&self) -> Result<&str, super::Blocked> {
            if self.paused_for_io {
                return Err("V5 serial port is busy".into());
            }
            if self.refreshing() {
                return Err("Verifying the Brain connection".into());
            }
            let status = self.snapshot.as_ref().map(|s| {
                (
                    &s.device,
                    s.link,
                    s.vexos_version.is_some() || s.cpu0_version.is_some(),
                )
            });
            resolve_port(&self.devices, status)
        }
    }

    fn resolve_port<'a>(
        devices: &'a [V5DeviceInfo],
        status: Option<(&V5DeviceInfo, ControllerLink, bool)>,
    ) -> Result<&'a str, super::Blocked> {
        let mut ports = devices.iter().filter(|d| d.kind != DeviceKind::Unknown);
        let Some(device) = ports.next() else {
            return Err("Connect a Brain by USB or use a linked V5 serial controller".into());
        };
        if ports.next().is_some() {
            return Err("Leave only the intended V5 upload device connected".into());
        }
        let Some((probed, link, brain_version)) = status else {
            return Err("Refresh the V5 connection to verify the Brain".into());
        };
        if device != probed || device.system_port.trim().is_empty() {
            return Err("The V5 connection changed. Refresh the device list".into());
        }
        match (device.kind, link) {
            (DeviceKind::Brain, ControllerLink::DirectBrain) if brain_version => {
                Ok(&device.system_port)
            }
            (DeviceKind::Controller, ControllerLink::Tethered | ControllerLink::Wireless) => {
                Ok(&device.system_port)
            }
            (DeviceKind::Controller, _) => {
                Err("Link the serial controller to a Brain before uploading".into())
            }
            _ => Err("Check the USB cable and refresh the Brain connection".into()),
        }
    }

    #[test]
    fn discovery_requires_a_matching_probe() {
        let brain = V5DeviceInfo {
            kind: DeviceKind::Brain,
            system_port: "brain".into(),
            user_port: None,
        };
        let controller = V5DeviceInfo {
            kind: DeviceKind::Controller,
            system_port: "controller".into(),
            user_port: None,
        };
        let usb = std::slice::from_ref(&brain);
        assert!(resolve_port(usb, None).is_err());
        assert!(resolve_port(usb, Some((&brain, ControllerLink::DirectBrain, false))).is_err());
        assert_eq!(
            resolve_port(usb, Some((&brain, ControllerLink::DirectBrain, true))).unwrap(),
            "brain"
        );
        let linked = Some((&controller, ControllerLink::Wireless, false));
        assert!(resolve_port(usb, linked).is_err());
        assert!(resolve_port(&[brain.clone(), controller.clone()], linked).is_err());
        assert_eq!(
            resolve_port(std::slice::from_ref(&controller), linked).unwrap(),
            "controller"
        );
    }
}
#[derive(Debug, Copy, Clone, thiserror::Error)]
#[error("{0}")]
pub(crate) struct Blocked(pub &'static str);
impl From<&'static str> for Blocked {
    fn from(label: &'static str) -> Self {
        Self(label)
    }
}

use std::{
    collections::HashMap,
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

use ozton_v5::{CachedSlotIni, DeviceKind, V5BrainSnapshot, V5DeviceInfo};

const SCAN_INTERVAL: Duration = Duration::from_millis(1500);
const PROBE_INTERVAL: Duration = Duration::from_secs(5);
const SLOT_DETAIL_INTERVAL: Duration = Duration::from_secs(15);

struct ProbeOutcome {
    devices: Vec<V5DeviceInfo>,
    snapshot: Option<V5BrainSnapshot>,
    error: Option<String>,
    probed: bool,
    fetched_details: bool,
}

#[derive(Default)]
pub(crate) struct V5Monitor {
    pub devices: Vec<V5DeviceInfo>,
    pub snapshot: Option<V5BrainSnapshot>,
    pub last_error: Option<String>,
    pub paused_for_io: bool,
    pub popover_open: bool,
    pub last_updated: Option<Instant>,
    ini_cache: HashMap<u8, CachedSlotIni>,
    last_scan: Option<Instant>,
    last_probe: Option<Instant>,
    last_details: Option<Instant>,
    force_refresh: bool,
    manual_scan: bool,
    in_flight: Option<mpsc::Receiver<ProbeOutcome>>,
}

impl V5Monitor {
    pub fn refreshing(&self) -> bool {
        !self.paused_for_io && (self.force_refresh || self.manual_scan)
    }

    pub fn trigger_refresh(&mut self) {
        self.force_refresh = true;
        self.last_scan = None;
        self.last_probe = None;
        self.last_details = None;
    }

    pub(crate) fn verified_snapshot(&self) -> Option<&V5BrainSnapshot> {
        self.deployment_port().ok()?;
        self.snapshot.as_ref()
    }

    pub fn poll(&mut self, paused_for_io: bool, viewing_deploy: bool) {
        let was_paused = self.paused_for_io;
        self.paused_for_io = paused_for_io;
        if was_paused && !paused_for_io {
            self.trigger_refresh();
        }

        if let Some(rx) = &self.in_flight {
            match rx.try_recv() {
                Ok(outcome) => {
                    self.in_flight = None;
                    self.manual_scan = false;
                    let now = Instant::now();
                    self.last_scan = Some(now);
                    let prev_empty = self.devices.is_empty();
                    self.devices = outcome.devices;
                    if !self
                        .devices
                        .iter()
                        .any(|device| device.kind != DeviceKind::Unknown)
                    {
                        self.snapshot = None;
                        self.ini_cache.clear();
                        self.last_error = outcome.error;
                        self.last_probe = None;
                        self.last_details = None;
                    } else if outcome.probed {
                        self.last_probe = Some(now);
                        if outcome.fetched_details {
                            self.last_details = Some(now);
                        }
                        if let Some(snap) = outcome.snapshot {
                            self.ini_cache = snap.ini_cache();
                            self.snapshot = Some(snap);
                            self.last_updated = Some(now);
                            self.last_error = outcome.error;
                        } else {
                            self.snapshot = None;
                            self.ini_cache.clear();
                            self.last_error = outcome.error;
                        }
                    } else if prev_empty && !self.devices.is_empty() {
                        self.last_probe = None;
                    }
                }
                Err(mpsc::TryRecvError::Empty) => return,
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.in_flight = None;
                    self.manual_scan = false;
                    self.last_scan = Some(Instant::now());
                    self.snapshot = None;
                    self.ini_cache.clear();
                }
            }
        }

        if paused_for_io {
            return;
        }

        let scan_due =
            self.force_refresh || self.last_scan.is_none_or(|t| t.elapsed() >= SCAN_INTERVAL);
        if !scan_due {
            return;
        }

        let previous_ports: Vec<(DeviceKind, String)> = self
            .devices
            .iter()
            .map(|d| (d.kind, d.system_port.clone()))
            .collect();
        let probe_due = self.force_refresh
            || self
                .last_probe
                .is_none_or(|t| t.elapsed() >= PROBE_INTERVAL);
        let details_due = self.force_refresh
            || (viewing_deploy
                && self
                    .last_details
                    .is_none_or(|t| t.elapsed() >= SLOT_DETAIL_INTERVAL))
            || self.last_details.is_none();
        let ini_cache = self.ini_cache.clone();
        self.manual_scan = self.force_refresh;
        self.force_refresh = false;

        let (tx, rx) = mpsc::channel();
        self.in_flight = Some(rx);
        thread::spawn(move || {
            let mut devices = match ozton_v5::list_devices() {
                Ok(mut list) => {
                    list.sort_by(|a, b| {
                        let rank = |k| match k {
                            DeviceKind::Brain => 0u8,
                            DeviceKind::Controller => 1u8,
                            DeviceKind::Unknown => 2u8,
                        };
                        rank(a.kind)
                            .cmp(&rank(b.kind))
                            .then_with(|| a.system_port.cmp(&b.system_port))
                    });
                    list.dedup_by(|a, b| a.system_port == b.system_port);
                    list
                }
                Err(err) => {
                    let _ = tx.send(ProbeOutcome {
                        devices: Vec::new(),
                        snapshot: None,
                        error: Some(err.to_string()),
                        probed: false,
                        fetched_details: false,
                    });
                    return;
                }
            };

            // Keep only known Brain/Controller entries first, preserving Unknown if present.
            devices.retain(|d| {
                matches!(
                    d.kind,
                    DeviceKind::Brain | DeviceKind::Controller | DeviceKind::Unknown
                )
            });

            let current_ports: Vec<(DeviceKind, String)> = devices
                .iter()
                .map(|d| (d.kind, d.system_port.clone()))
                .collect();
            let has_known = devices
                .iter()
                .any(|d| matches!(d.kind, DeviceKind::Brain | DeviceKind::Controller));
            let changed = current_ports != previous_ports;

            if !has_known || (!probe_due && !changed) {
                let _ = tx.send(ProbeOutcome {
                    devices,
                    snapshot: None,
                    error: None,
                    probed: false,
                    fetched_details: false,
                });
                return;
            }

            let fetch_details = details_due || changed;
            let rt = match ozton_analysis::io_runtime() {
                Ok(rt) => rt,
                Err(err) => {
                    let _ = tx.send(ProbeOutcome {
                        devices,
                        snapshot: None,
                        error: Some(err.to_string()),
                        probed: true,
                        fetched_details: false,
                    });
                    return;
                }
            };
            match rt.block_on(ozton_v5::probe_device(None, fetch_details, &ini_cache)) {
                Ok(snap) => {
                    let warn = if snap.warnings.is_empty() {
                        None
                    } else {
                        Some(snap.warnings.join(" · "))
                    };
                    let _ = tx.send(ProbeOutcome {
                        devices,
                        snapshot: Some(snap),
                        error: warn,
                        probed: true,
                        fetched_details: fetch_details,
                    });
                }
                Err(err) => {
                    let _ = tx.send(ProbeOutcome {
                        devices,
                        snapshot: None,
                        error: Some(err.to_string()),
                        probed: true,
                        fetched_details: false,
                    });
                }
            }
        });
    }
}
