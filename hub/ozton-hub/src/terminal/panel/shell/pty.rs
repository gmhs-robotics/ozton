//! The PTY reader and VT parser run on Alacritty's event loop. Only display
//! invalidation and terminal replies cross back onto the UI thread.
use std::{
    io,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
};

use alacritty_terminal::{
    event::{Event, EventListener, WindowSize},
    event_loop::{EventLoop, EventLoopSender, Msg},
    grid::Dimensions,
    sync::FairMutex,
    term::{Config, Term},
    tty,
};
use tokio::sync::mpsc::{self, UnboundedReceiver, UnboundedSender};

#[derive(Clone)]
pub(super) struct Listener {
    events: UnboundedSender<Event>,
    dirty: Arc<AtomicBool>,
}

impl EventListener for Listener {
    fn send_event(&self, event: Event) {
        match event {
            Event::Wakeup if self.dirty.swap(true, Ordering::Relaxed) => {}
            Event::Wakeup
            | Event::Exit
            | Event::PtyWrite(_)
            | Event::TextAreaSizeRequest(_)
            | Event::ColorRequest(..) => {
                let _ = self.events.send(event);
            }
            // Clipboard access is exclusively through explicit user actions.
            _ => {}
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct GridSize(pub WindowSize);

impl Dimensions for GridSize {
    fn total_lines(&self) -> usize {
        self.screen_lines()
    }
    fn screen_lines(&self) -> usize {
        self.0.num_lines.into()
    }
    fn columns(&self) -> usize {
        self.0.num_cols.into()
    }
}

pub(super) struct Session {
    pub term: Arc<FairMutex<Term<Listener>>>,
    pub size: WindowSize,
    sender: EventLoopSender,
    dirty: Arc<AtomicBool>,
}

impl Session {
    pub fn start(root: PathBuf, size: WindowSize) -> io::Result<(Self, UnboundedReceiver<Event>)> {
        let opts = tty::Options {
            working_directory: Some(root),
            env: [
                ("TERM".into(), "xterm-256color".into()),
                ("COLORTERM".into(), "truecolor".into()),
            ]
            .into(),
            drain_on_exit: true,
            ..Default::default()
        };
        let pty = tty::new(&opts, size, 0)?;
        let (events, rx) = mpsc::unbounded_channel();
        let dirty = Arc::new(AtomicBool::new(false));
        let listener = Listener {
            events,
            dirty: dirty.clone(),
        };
        let term = Arc::new(FairMutex::new(Term::new(
            Config::default(),
            &GridSize(size),
            listener.clone(),
        )));
        let io = EventLoop::new(term.clone(), listener, pty, opts.drain_on_exit, false)?;
        let sender = io.channel();
        io.spawn();
        Ok((
            Self {
                term,
                size,
                sender,
                dirty,
            },
            rx,
        ))
    }

    pub fn acknowledge(&self) {
        self.dirty.store(false, Ordering::Relaxed);
    }

    pub fn resize(&mut self, size: WindowSize) {
        if size.num_cols != self.size.num_cols
            || size.num_lines != self.size.num_lines
            || size.cell_width != self.size.cell_width
            || size.cell_height != self.size.cell_height
        {
            self.term.lock().resize(GridSize(size));
            let _ = self.sender.send(Msg::Resize(size));
            self.size = size;
        }
    }

    pub fn send(&self, text: String) {
        let _ = self.sender.send(Msg::Input(text.into_bytes().into()));
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        let _ = self.sender.send(Msg::Shutdown);
    }
}
