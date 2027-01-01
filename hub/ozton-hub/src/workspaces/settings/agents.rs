use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};

use super::primitives::{outline_btn, section_block, setting_row, toggle_switch};
use crate::{shell::Hub, theme::Palette};

impl Hub {
    pub(super) fn render_agent_settings(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let hi = self.settings.highlighted_id;
        let settings = self.model.prefs.mcp;
        let agents = self
            .model
            .ipc
            .as_ref()
            .map(|ipc| ipc.agents.as_slice())
            .unwrap_or_default();
        let connected = agents.iter().filter(|agent| !agent.pending()).count();
        let working = agents.iter().filter(|agent| agent.working()).count();
        let port = self
            .settings
            .mcp_port
            .get_or_insert_with(|| {
                cx.new(|cx| {
                    InputState::new(window, cx).default_value(
                        std::net::SocketAddr::new(settings.host, settings.port).to_string(),
                    )
                })
            })
            .clone();
        let port_control = div()
            .flex()
            .gap_2()
            .items_center()
            .child(div().w(px(176.)).child(Input::new(&port)))
            .child(outline_btn(
                "save-mcp-port",
                None,
                "Save",
                true,
                p,
                cx,
                move |hub, _, cx| match port.read(cx).value().trim().parse::<std::net::SocketAddr>()
                {
                    Ok(address) if address.ip().is_loopback() => {
                        hub.model.prefs.mcp.host = address.ip();
                        hub.model.prefs.mcp.port = address.port();
                        hub.model.persist_preferences();
                    }
                    _ => hub
                        .model
                        .fail("Enter a loopback address and port, such as 127.0.0.1:8721"),
                },
            ));
        let endpoint = match &self.model.mcp_host {
            Some(Ok(host)) => Ok(host.url.clone()),
            Some(Err(error)) => Err(error.clone()),
            None => Err("MCP is unavailable".to_owned()),
        };
        let status = match &endpoint {
            Ok(url) => format!("{url} · Streamable HTTP"),
            Err(message) => message.clone(),
        };
        let endpoint_ready = endpoint.is_ok();
        let command = outline_btn(
            "agent-copy-mcp",
            Some("copy"),
            "Copy URL",
            endpoint.is_ok(),
            p,
            cx,
            move |hub, _, cx| {
                if let Ok(url) = &endpoint {
                    crate::clipboard::set_text(cx, url);
                    hub.model.succeed("MCP URL copied");
                }
            },
        );
        let create = |read_only: bool| {
            outline_btn(
                if read_only {
                    "pair-viewer"
                } else {
                    "pair-editor"
                },
                Some("copy"),
                if read_only {
                    "Copy read key"
                } else {
                    "Copy test key"
                },
                endpoint_ready && (read_only || !settings.read_only),
                p,
                cx,
                move |hub, _, cx| {
                    let Some(Ok(server)) = hub.model.mcp_host.as_ref() else {
                        return;
                    };
                    match server.pair(read_only) {
                        Ok((id, header)) => {
                            crate::clipboard::set_text(cx, &header);
                            hub.model.succeed(format!("Client {id} approved. Paste the copied value into the Authorization header."));
                        }
                        Err(error) => hub.model.fail(error),
                    }
                },
            )
        };
        let read_only = toggle_switch(
            "agent-read-only",
            settings.read_only,
            true,
            cx,
            |hub, _, _| {
                let value = &mut hub.model.prefs.mcp.read_only;
                *value = !*value;
                hub.model.persist_preferences();
            },
        );
        let listener = self
            .model
            .field
            .listener()
            .filter(|listener| listener.certificate_fingerprint.is_some());
        let remote = toggle_switch(
            "agent-phone-approvals",
            listener.is_some_and(|listener| listener.approvals_enabled()),
            listener.is_some(),
            cx,
            |hub, _, _| {
                if let Some(listener) = hub.model.field.listener() {
                    if let Err(error) = listener.set_approvals(!listener.approvals_enabled()) {
                        hub.model.fail(error);
                    }
                }
            },
        );
        let controls = toggle_switch(
            "phone-controls",
            listener.is_some_and(|l| l.controls_enabled()),
            listener.is_some(),
            cx,
            |hub, _, _| {
                if let Some(listener) = hub.model.field.listener() {
                    if let Err(error) = listener.set_controls(!listener.controls_enabled()) {
                        hub.model.fail(error);
                    }
                }
            },
        );
        let motion = toggle_switch(
            "phone-motion",
            listener.is_some_and(|l| l.motion_enabled()),
            listener.is_some(),
            cx,
            |hub, _, _| {
                if let Some(listener) = hub.model.field.listener() {
                    if let Err(error) = listener.set_motion(!listener.motion_enabled()) {
                        hub.model.fail(error);
                    }
                }
            },
        );
        let mut rows = vec![
            setting_row(
                "Local MCP server",
                status,
                hi == Some("agent-mcp"),
                command,
                p,
            )
            .into_any_element(),
            setting_row(
                "Loopback address and port",
                "Use port 0 for an available port. Restart Hub after changing the address.",
                false,
                port_control,
                p,
            )
            .into_any_element(),
            setting_row(
                "Pair a client",
                "Approve once per client. In T3, set the server URL above and paste the copied value into the Authorization header. A test key allows project edits and simulations. Keep it private.",
                false,div().flex().gap_1().child(create(true)).child(create(false)),p,
            ).into_any_element(),
            setting_row(
                "Read-only tools",
                "Restrict every key to inspection after restart. Revoke a key below to block access immediately.",
                false,
                read_only,
                p,
            )
            .into_any_element(),
            setting_row(
                "iPhone approvals",
                if listener.is_some() {
                    "Allow paired phones to approve one-time local IPC requests. HTTP keys are managed on this desktop."
                } else {
                    "Start an HTTPS listener in Devices → Tracking to enable remote approvals."
                },
                hi == Some("agent-phone-approvals"),
                remote,
                p,
            )
            .into_any_element(),
            setting_row(
                "iPhone playback and jobs",
                "Allow all paired phones to control replay and cancel simulation jobs in this project.",
                false,
                controls,
                p,
            )
            .into_any_element(),
            setting_row(
                "iPhone 60 FPS mode",
                "Share 3D display meshes with all paired phones for local rendering.",
                false,
                motion,
                p,
            )
            .into_any_element(),
            setting_row(
                "Workspace connections",
                "See tool calls in Output. Keys survive reconnects and restarts. Revocation blocks future calls and leaves scheduled jobs running.",
                hi == Some("agent-ipc"),
                div()
                    .text_color(p.text)
                    .child(format!("{working} working · {connected} connected")),
                p,
            )
            .into_any_element(),
        ];
        if let Some(Ok(server)) = &self.model.mcp_host {
            match server.clients() {
                Ok(clients) => {
                    for (id, read_only) in clients {
                        let scope = if read_only {
                            "Inspection only"
                        } else {
                            "Project edits and simulations"
                        };
                        let connected = agents
                            .iter()
                            .filter(|agent| agent.name == format!("MCP {id}"))
                            .count();
                        rows.push(
                            setting_row(
                                format!("Client {id}"),
                                format!("{scope} · {connected} sessions"),
                                false,
                                outline_btn(
                                    SharedString::from(format!("revoke-{id}")),
                                    None,
                                    "Revoke",
                                    true,
                                    p,
                                    cx,
                                    move |hub, _, _| {
                                        let Some(Ok(server)) = hub.model.mcp_host.as_ref() else {
                                            return;
                                        };
                                        match server.revoke(&id) {
                                            Ok(()) => hub
                                                .model
                                                .succeed(format!("Revoked MCP client {id}")),
                                            Err(error) => hub.model.fail(error),
                                        }
                                    },
                                ),
                                p,
                            )
                            .into_any_element(),
                        );
                    }
                }
                Err(error) => rows.push(div().child(error.to_string()).into_any_element()),
            }
        }
        div().flex().flex_col().w_full().child(section_block(
            "Agent & MCP",
            Some(
                "HTTP MCP runs only while Hub is open. Each key grants access across projects on this computer.",
            ),
            rows,
            p,
        ))
    }
}
