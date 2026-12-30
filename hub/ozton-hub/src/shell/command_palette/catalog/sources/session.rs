use ozton_simulator::spec::PhysicsQuality;

use super::{action, Command, Group, Hub, MenuItem, Source};
use crate::{
    app::{keybindings::ShortcutAction as K, live::UsbCaptureCommand as U},
    shell::commands::{ReplayCommand as R, SessionCommand},
    sim::{Sim, SimMode, SimulationCommand as S},
    workspaces::field::Tab,
};

pub(in crate::shell::command_palette::catalog) fn session(
    hub: &Hub,
    tab: &Tab,
) -> (Group, Vec<MenuItem>) {
    let id = tab.id;
    if tab.inspecting_history() {
        let mut items = replay(tab);
        items.push(action("Go live", Command::Replay(id, R::GoLive)));
        return (Group::Recordings, items);
    }
    match &tab.source {
        Source::Simulation(sim) => {
            let mut items = simulation(hub, id, sim);
            if sim.running()
                && tab.replay.follow_live
                && sim
                    .latest_override_details()
                    .is_some_and(|d| d.loaders.is_some())
            {
                items.extend(
                    crate::shell::shortcuts::field_actions().map(|(shortcut, key)| {
                        action(
                            shortcut.label(),
                            Command::SimField(
                                id,
                                crate::shell::commands::SimFieldCommand::Shortcut(key),
                            ),
                        )
                        .with_shortcut(shortcut)
                    }),
                );
            }
            items.extend(replay(tab));
            (Group::Viewport, items)
        }
        Source::Replay { run, .. } => {
            let mut items = replay(tab);
            items.extend(
                run.sessions
                    .iter()
                    .enumerate()
                    .filter(|(_, s)| s.input.is_none())
                    .map(|(index, _)| {
                        action(
                            format!("Open recording session {}", index + 1),
                            Command::SelectRecordingSession(id, index),
                        )
                    }),
            );
            (Group::Recordings, items)
        }
        Source::Usb(live) => {
            let idle = !live.active();
            let busy = hub.model.deployment.busy() || hub.model.terminal.busy();
            let items: Vec<_> = [
                ("Refresh USB capture ports", U::Refresh, idle),
                (
                    "Start USB capture",
                    U::Connect,
                    idle && !busy && live.port().is_some(),
                ),
                (
                    "Stop USB capture",
                    U::Stop,
                    live.active() && !live.stopping(),
                ),
            ]
            .into_iter()
            .map(|(label, command, enabled)| {
                action(label, Command::Session(id, SessionCommand::Usb(command))).enabled(enabled)
            })
            .collect();
            (
                Group::Recordings,
                items.into_iter().chain(replay(tab)).collect(),
            )
        }
        Source::Shared { .. } => (Group::Recordings, replay(tab)),
        Source::Camera(_) => (Group::Devices, replay(tab)),
    }
}

fn replay(tab: &Tab) -> Vec<MenuItem> {
    if !tab.has_route_history() {
        return Vec::new();
    }
    let id = tab.id;
    [
        ("Play or pause recording", R::TogglePlay, K::PlayPause),
        ("Seek recording back 5s", R::SeekBy(-5.), K::SeekBack),
        ("Seek recording forward 5s", R::SeekBy(5.), K::SeekForward),
        (
            "Previous recording sample",
            R::StepSample { forward: false },
            K::StepPrev,
        ),
        (
            "Next recording sample",
            R::StepSample { forward: true },
            K::StepNext,
        ),
        (
            "Slow down recording",
            R::StepSpeed { faster: false },
            K::SpeedSlower,
        ),
        (
            "Speed up recording",
            R::StepSpeed { faster: true },
            K::SpeedFaster,
        ),
        ("Jump to recording start", R::JumpStart, K::JumpStart),
        ("Jump to recording end", R::JumpEnd, K::JumpEnd),
    ]
    .into_iter()
    .map(|(label, command, shortcut)| {
        action(label, Command::Replay(id, command)).with_shortcut(shortcut)
    })
    .chain(crate::replay::PLAYBACK_SPEEDS.into_iter().map(|rate| {
        action(
            format!("Set recording speed to {rate}×"),
            Command::Replay(id, R::SetSpeed(rate)),
        )
    }))
    .collect()
}

fn simulation(hub: &Hub, id: u64, sim: &Sim) -> Vec<MenuItem> {
    let model = &hub.model;
    let running = sim.running();
    let locked = sim.locked();
    let in_match = sim.mode == SimMode::Match;
    let build_blocked = model.deployment.busy() || model.terminal.busy() || model.sim_building();
    let manual = !locked || (running && !in_match);
    [
        (
            "Start driver practice",
            S::StartDriver,
            !locked && model.project.is_some() && !build_blocked,
        ),
        (
            "Start active simulation",
            S::Start,
            !locked && model.project.is_some() && !build_blocked,
        ),
        (
            "Run behavior test batch",
            S::RunBehaviorBatch,
            model.project.is_some() && sim.can_run_behavior_batch(&model.behaviors),
        ),
        (
            "Stop simulation and review",
            S::Stop { setup_again: false },
            running,
        ),
        (
            "Stop simulation and return to setup",
            S::Stop { setup_again: true },
            running,
        ),
        (
            "Switch simulation to practice",
            S::SwitchToPractice,
            running && in_match,
        ),
        (
            "Cancel simulation build",
            S::CancelBuild,
            sim.building_host(),
        ),
        ("Use project SD card", S::ProjectSd, !locked),
        ("Mount simulation SD folder", S::MountSd, !locked),
        ("Eject simulation SD folder", S::EjectSd, !locked),
        ("Reset simulated robot", S::ResetRobot, running),
        ("Reset simulated field", S::ResetField, running),
        ("Recharge simulated robot", S::Recharge, running),
        ("Cool simulated robot", S::Cool, running),
        (
            "Set simulation mode to autonomous",
            S::SetMode(SimMode::Autonomous),
            manual,
        ),
        (
            "Set simulation mode to driver",
            S::SetMode(SimMode::Driver),
            manual,
        ),
        (
            "Set simulation mode to disabled",
            S::SetMode(SimMode::Disabled),
            manual,
        ),
        (
            "Set simulation fidelity to Performance",
            S::SetQuality(PhysicsQuality::Performance),
            manual,
        ),
        (
            "Set simulation fidelity to Low",
            S::SetQuality(PhysicsQuality::Low),
            manual,
        ),
        (
            "Set simulation fidelity to Realtime",
            S::SetQuality(PhysicsQuality::Realtime),
            manual,
        ),
        (
            "Set simulation fidelity to High",
            S::SetQuality(PhysicsQuality::High),
            manual,
        ),
        (
            "Set simulation fidelity to Ultra",
            S::SetQuality(PhysicsQuality::Ultra),
            manual,
        ),
    ]
    .into_iter()
    .map(|(label, command, enabled)| {
        action(
            label,
            Command::Session(id, SessionCommand::Simulation(command)),
        )
        .enabled(enabled)
    })
    .collect()
}
