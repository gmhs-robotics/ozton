use super::{Hub, Page};
use crate::workspaces::{devices::PairingPanel, field::Source};

#[derive(Clone, Copy)]
pub(crate) enum PairingValue {
    Url,
    Token,
    Fingerprint,
}

#[derive(Clone)]
pub(crate) enum DeviceCommand {
    SetListenAddress(String),
    StartListener,
    StopListener,
    PauseListener,
    RemovePhone(String),
    ShowPairingCode,
    HidePairingCode,
    ShowPhones,
    ManualPairing,
    ConfirmForget,
    CopyPairingValue(PairingValue),
    ToggleCamera(String),
    OpenPhone(String),
    OpenPhoneArray(Vec<String>),
    StartCombinedRecording,
    StopCombinedRecording,
    RefreshControllers,
    ShowInputs,
    NavigateWith(Option<gilrs::GamepadId>),
    AddSimulation,
    SelectSimulation(u64),
    BindController {
        tab: u64,
        slot: usize,
        binding: crate::sim::gamepad::Binding<gilrs::GamepadId>,
    },
    AttachPhone(String),
    StartPhoneRecording(u64),
}

impl Hub {
    pub(super) fn dispatch_device(&mut self, command: DeviceCommand, cx: &gpui::App) -> bool {
        let field = &mut self.model.field;
        match command {
            DeviceCommand::SetListenAddress(address) => field.set_listen_address(address),
            DeviceCommand::StartListener => match field.start_companion_listener() {
                Ok(message) => self.model.succeed(message),
                Err(error) => self.model.fail(error),
            },
            DeviceCommand::PauseListener => match field.pause_companion_listener() {
                Ok(()) => self
                    .model
                    .notify("Listener stopped. Paired phones are saved."),
                Err(error) => self.model.fail(error),
            },
            DeviceCommand::RemovePhone(id) => match field.remove_phone(&id) {
                Ok(()) => self.model.notify("iPhone access revoked"),
                Err(error) => self.model.fail(error),
            },
            DeviceCommand::StopListener => match field.stop_companion_listener() {
                Ok(()) => self.model.notify("Companion stopped and pairings removed"),
                Err(error) => self.model.fail(error),
            },
            DeviceCommand::ShowPhones => self.show_iphone_devices(),
            DeviceCommand::ShowPairingCode => match field.ensure_pairing_code() {
                Ok(()) => {
                    field.devices.pairing = PairingPanel::Scan;
                    self.show_iphone_devices();
                }
                Err(error) => self.model.fail(error),
            },
            DeviceCommand::HidePairingCode => field.hide_pairing_code(),
            DeviceCommand::ManualPairing | DeviceCommand::ConfirmForget => {
                field.hide_pairing_code();
                field.devices.pairing = if matches!(command, DeviceCommand::ManualPairing) {
                    PairingPanel::Manual
                } else {
                    PairingPanel::Forget
                };
                self.show_iphone_devices();
            }
            DeviceCommand::CopyPairingValue(value) => {
                let Some(listener) = field.listener() else {
                    return false;
                };
                let (text, message) = match value {
                    PairingValue::Url => (listener.url(), "Hub URL copied"),
                    PairingValue::Token => match listener.invitation() {
                        Ok(token) => (token, "Pairing token copied"),
                        Err(error) => {
                            self.model.fail(error);
                            return false;
                        }
                    },
                    PairingValue::Fingerprint => {
                        let Some(fingerprint) = listener.certificate_fingerprint.clone() else {
                            return false;
                        };
                        (fingerprint, "Certificate fingerprint copied")
                    }
                };
                crate::clipboard::set_text(cx, &text);
                self.model.succeed(message);
            }
            DeviceCommand::ToggleCamera(publisher) => field.devices.toggle_camera(&publisher),
            DeviceCommand::OpenPhone(publisher) => {
                field.open_phone(publisher);
                self.model.page = Page::Field;
            }
            DeviceCommand::OpenPhoneArray(publishers) => {
                field.open_combined_phones(publishers);
                self.model.page = Page::Field;
            }
            DeviceCommand::StartCombinedRecording => match field.start_combined_recording() {
                Ok(count) => self.model.succeed(format!(
                    "Started synchronized recording on {count} iPhone(s)"
                )),
                Err(error) => self.model.fail(error),
            },
            DeviceCommand::StopCombinedRecording => {
                match field.stop_and_fuse_combined_recording() {
                    Ok(()) => self.model.notify("Stopping cameras and fusing recordings…"),
                    Err(error) => self.model.fail(error),
                }
            }
            DeviceCommand::ShowInputs => self.show_inputs(),
            DeviceCommand::NavigateWith(id) => self.model.gamepads.prefer(id),
            DeviceCommand::RefreshControllers => {
                self.model.gamepads.refresh();
                self.model.v5.trigger_refresh();
            }
            DeviceCommand::AddSimulation => {
                field.add(Source::Simulation(Default::default()));
                field.inspector_open = Some(true);
                self.model.page = Page::Field;
            }
            DeviceCommand::SelectSimulation(id) => field.select_simulation(id),
            DeviceCommand::BindController { tab, slot, binding } => {
                let Some(tab) = field.tab_mut(tab) else {
                    return false;
                };
                let Source::Simulation(sim) = &mut tab.source else {
                    return false;
                };
                sim.pads.select(slot, binding);
            }
            DeviceCommand::AttachPhone(publisher) => {
                if !field
                    .publishers()
                    .get(&publisher)
                    .is_some_and(|camera| camera.active())
                {
                    self.model.fail(
                        "This iPhone stopped streaming. Choose another phone or reconnect it.",
                    );
                    return true;
                }
                field.add_phone(publisher);
                self.model.page = Page::Field;
                field.inspector_open = Some(true);
            }
            DeviceCommand::StartPhoneRecording(tab) => {
                if let Err(error) = field.start_phone_recording(tab) {
                    self.model.fail(error);
                }
            }
        }
        true
    }
}
