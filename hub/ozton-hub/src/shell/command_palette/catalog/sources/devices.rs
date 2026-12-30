use super::{action, Command, Hub, MenuItem, Source};
use crate::shell::{
    commands::{DeviceCommand as D, PairingValue},
    Page,
};

pub(in crate::shell::command_palette::catalog) fn devices(hub: &Hub) -> Vec<MenuItem> {
    let field = &hub.model.field;
    let listening = field.listener().is_some();
    let state = &field.devices;
    let combined_ready = state.selected_cameras.len() >= 2 && !state.is_fusing();
    let mut items = [
        ("Manage iPhones in Devices", D::ShowPhones, true),
        ("Open input settings in Devices", D::ShowInputs, true),
        ("Refresh controllers", D::RefreshControllers, true),
        (
            "Start iPhone companion listener",
            D::StartListener,
            !listening,
        ),
        (
            "Stop listener and forget all iPhones",
            D::ConfirmForget,
            listening,
        ),
        (
            "Show iPhone pairing code",
            D::ShowPairingCode,
            field
                .listener()
                .is_some_and(|listener| !listener.address.ip().is_loopback()),
        ),
        (
            "Hide iPhone pairing code",
            D::HidePairingCode,
            field.pairing_code.is_some(),
        ),
        (
            "Copy iPhone companion URL",
            D::CopyPairingValue(PairingValue::Url),
            listening,
        ),
        (
            "Copy iPhone pairing token",
            D::CopyPairingValue(PairingValue::Token),
            listening,
        ),
        (
            "Copy iPhone certificate fingerprint",
            D::CopyPairingValue(PairingValue::Fingerprint),
            field
                .listener()
                .is_some_and(|link| link.certificate_fingerprint.is_some()),
        ),
        (
            "Open selected iPhones as an array",
            D::OpenPhoneArray(state.selected_cameras.clone()),
            combined_ready,
        ),
        (
            "Start combined iPhone recording",
            D::StartCombinedRecording,
            combined_ready && !state.is_recording(),
        ),
        (
            "Stop and fuse combined iPhone recording",
            D::StopCombinedRecording,
            state.is_recording(),
        ),
    ]
    .into_iter()
    .map(|(label, command, enabled)| action(label, Command::Device(command)).enabled(enabled))
    .collect::<Vec<_>>();
    items.extend(
        hub.model
            .gamepads
            .navigation_choices()
            .into_iter()
            .map(|(id, name, _)| {
                action(
                    format!("Navigate Hub with {name}"),
                    Command::Device(D::NavigateWith(id)),
                )
            }),
    );
    for tab in &field.tabs {
        let Source::Simulation(sim) = &tab.source else {
            continue;
        };
        for (slot, slot_name) in ["Primary", "Partner"].into_iter().enumerate() {
            items.extend(sim.pads.choices(&hub.model.gamepads, slot).into_iter().map(
                |(binding, name, _)| {
                    action(
                        format!(
                            "Bind {slot_name} controller to {name} in simulation {}",
                            tab.id
                        ),
                        Command::Device(D::BindController {
                            tab: tab.id,
                            slot,
                            binding,
                        }),
                    )
                },
            ));
        }
    }
    for publisher in field.publishers().keys() {
        items.extend([
            action(
                format!("Open iPhone: {publisher}"),
                Command::Device(D::OpenPhone(publisher.clone())),
            ),
            action(
                format!("Toggle iPhone array selection: {publisher}"),
                Command::Device(D::ToggleCamera(publisher.clone())),
            ),
        ]);
        if hub.model.page == Page::Field {
            if let Some(tab) = field
                .tabs
                .iter()
                .find(|tab| Some(tab.id) == field.active && matches!(tab.source, Source::Camera(_)))
            {
                items.push(action(
                    format!("Use iPhone for active tab: {publisher}"),
                    Command::Device(D::SelectPhone {
                        tab: tab.id,
                        publisher: publisher.clone(),
                    }),
                ));
            }
        }
    }
    items
}
