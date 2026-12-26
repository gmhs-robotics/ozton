//! A project-scoped interactive shell, independent of deployment and journal jobs.
use std::path::PathBuf;

use alacritty_terminal::event::{Event, WindowSize};
use pty::Session;
use screen::{Layout, Screen};

use super::*;

mod keyboard;
mod mouse;
mod pty;
mod screen;

pub(super) struct Shell {
    pub root: PathBuf,
    pub focus: FocusHandle,
    pub palette: Palette,
    layout: Option<Layout>,
    session: Option<Session>,
    pending: String,
    selecting: bool,
    wheel: f32,
    ended: Option<String>,
}

impl Shell {
    pub fn new(root: PathBuf, palette: Palette, cx: &mut Context<Self>) -> Self {
        Self {
            root,
            focus: cx.focus_handle(),
            palette,
            layout: None,
            session: None,
            pending: String::new(),
            selecting: false,
            wheel: 0.,
            ended: None,
        }
    }

    fn launch(&self, size: WindowSize, cx: &mut Context<Self>) {
        let root = self.root.clone();
        let start = cx
            .background_executor()
            .spawn(async move { Session::start(root, size) });
        cx.spawn(async move |shell, cx| {
            let (session, mut events) = match start.await {
                Ok(pair) => pair,
                Err(error) => {
                    let _ = shell.update(cx, |shell, cx| {
                        shell.ended = Some(format!("Could not start shell — {error}"));
                        cx.notify();
                    });
                    return;
                }
            };
            if shell
                .update(cx, |shell, cx| {
                    if !shell.pending.is_empty() {
                        session.send(std::mem::take(&mut shell.pending));
                    }
                    shell.session = Some(session);
                    cx.notify();
                })
                .is_err()
            {
                return;
            }
            while let Some(event) = events.recv().await {
                if shell
                    .update(cx, |shell, cx| {
                        let Some(session) = &shell.session else {
                            return;
                        };
                        match event {
                            Event::Wakeup => {
                                session.acknowledge();
                                cx.notify();
                            }
                            Event::Exit => {
                                shell.ended = Some("Shell exited".into());
                                cx.notify();
                            }
                            Event::PtyWrite(text) => session.send(text),
                            Event::TextAreaSizeRequest(reply) => session.send(reply(session.size)),
                            Event::ColorRequest(i, reply) => {
                                session.send(reply(screen::reply(i, shell.palette)))
                            }
                            _ => {}
                        }
                    })
                    .is_err()
                {
                    break;
                }
            }
        })
        .detach();
    }

    fn frame(
        &mut self,
        bounds: Bounds<Pixels>,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) -> Option<(Layout, Screen)> {
        let layout = Layout::new(bounds, w);
        if self.layout.replace(layout).is_none() {
            self.launch(layout.size(), cx);
        }
        let session = self.session.as_mut()?;
        session.resize(layout.size());
        Some((
            layout,
            Screen::snapshot(
                session,
                self.palette,
                self.ended.is_none() && self.focus.is_focused(w),
            ),
        ))
    }
}

impl Render for Shell {
    fn render(&mut self, _: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let view = cx.entity();
        let p = self.palette;
        div()
            .id("project-shell")
            .track_focus(&self.focus)
            .key_context("Terminal")
            .flex()
            .flex_col()
            .flex_1()
            .min_h_0()
            .bg(p.deep)
            .px_3()
            .py_1()
            .overflow_hidden()
            .cursor_text()
            .on_key_down(cx.listener(Self::key))
            .on_mouse_down(MouseButton::Left, cx.listener(Self::begin_selection))
            .on_mouse_move(cx.listener(Self::update_selection))
            .on_mouse_up(MouseButton::Left, cx.listener(Self::finish_selection))
            .on_mouse_up_out(MouseButton::Left, cx.listener(Self::finish_selection))
            .on_scroll(cx.listener(Self::scroll))
            .child(
                canvas(
                    move |bounds, w, cx| view.update(cx, |shell, cx| shell.frame(bounds, w, cx)),
                    move |_, frame, w, cx| {
                        if let Some((layout, screen)) = frame {
                            screen.paint(layout, p, w, cx)
                        }
                    },
                )
                .flex_1()
                .w_full()
                .min_h_0(),
            )
            .when_some(self.ended.clone(), |el, status| {
                el.child(
                    div()
                        .flex()
                        .items_center()
                        .gap_3()
                        .text_color(p.muted)
                        .text_size(ui_px(12.))
                        .child(status)
                        .child(
                            Button::Secondary
                                .component("new-shell", true, p)
                                .child("New terminal")
                                .on_click(cx.listener(move |shell, _, w, cx| {
                                    *shell = Shell::new(shell.root.clone(), p, cx);
                                    shell.focus.focus(w, cx);
                                    cx.notify();
                                })),
                        ),
                )
            })
    }
}
