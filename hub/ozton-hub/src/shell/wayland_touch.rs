//! Routes native Wayland contacts into GPUI's input dispatch.
use std::{collections::HashMap, time::Duration};

use gpui::{
    point, px, App, PinchEvent, Pixels, PlatformInput, Point, ScrollDelta, ScrollEvent, TouchEvent,
    TouchId, TouchPhase, Window,
};
use raw_window_handle::{HasDisplayHandle, HasWindowHandle, RawDisplayHandle, RawWindowHandle};
use wayland_backend::client::Backend;
use wayland_client::{
    protocol::{wl_registry, wl_seat, wl_touch},
    Connection, Dispatch, Proxy, QueueHandle, WEnum,
};

#[derive(Default)]
struct Input {
    seats: HashMap<u32, Seat>,
    events: Vec<(usize, PlatformInput)>,
    next_id: u64,
}

#[derive(Default)]
struct Seat {
    binding: Option<wl_seat::WlSeat>,
    native: Option<wl_touch::WlTouch>,
    contacts: Vec<Contact>,
    multi_touch: bool,
    previous_pair: Option<TouchPair>,
}

#[derive(Clone, Copy)]
struct TouchPair {
    surface: usize,
    center: Point<Pixels>,
    distance: f32,
}

struct Contact {
    slot: i32,
    surface: usize,
    id: TouchId,
    position: Point<Pixels>,
}

impl Contact {
    fn event(&self, phase: TouchPhase) -> (usize, PlatformInput) {
        (
            self.surface,
            PlatformInput::Touch(TouchEvent {
                id: self.id,
                position: self.position,
                phase,
                ..Default::default()
            }),
        )
    }
}

impl Seat {
    fn down(&mut self, contact: Contact, events: &mut Vec<(usize, PlatformInput)>) {
        if self.contacts.is_empty() {
            events.push(contact.event(TouchPhase::Started));
        } else if self.contacts.len() == 1 && !self.multi_touch {
            events.push(self.contacts[0].event(TouchPhase::Cancelled));
            self.multi_touch = true;
        }
        self.contacts.push(contact);
        self.previous_pair = self.pair();
    }

    fn moved(
        &mut self,
        slot: i32,
        position: Point<Pixels>,
        events: &mut Vec<(usize, PlatformInput)>,
    ) {
        let Some(index) = self
            .contacts
            .iter()
            .position(|contact| contact.slot == slot)
        else {
            return;
        };
        self.contacts[index].position = position;
        if !self.multi_touch {
            events.push(self.contacts[index].event(TouchPhase::Moved));
        }
    }

    fn pair(&self) -> Option<TouchPair> {
        let [first, second] = self.contacts.as_slice() else {
            return None;
        };
        if first.surface != second.surface {
            return None;
        }
        let offset = second.position - first.position;
        Some(TouchPair {
            surface: first.surface,
            center: first.position + point(offset.x / 2., offset.y / 2.),
            distance: f32::from(offset.x).hypot(f32::from(offset.y)).max(1.),
        })
    }

    fn frame(&mut self, events: &mut Vec<(usize, PlatformInput)>) {
        let pair = self.pair();
        let (Some(current), Some(previous)) = (pair, self.previous_pair) else {
            self.previous_pair = pair;
            return;
        };
        self.previous_pair = pair;
        let pan = current.center - previous.center;
        if pan != Point::default() {
            events.push((
                current.surface,
                PlatformInput::Scroll(ScrollEvent {
                    position: current.center,
                    delta: ScrollDelta::Pixels(pan),
                    modifiers: Default::default(),
                    touch_phase: TouchPhase::Moved,
                    source: gpui::ScrollSource::Pointer,
                }),
            ));
        }
        if current.distance != previous.distance {
            events.push((
                current.surface,
                PlatformInput::Pinch(PinchEvent {
                    position: current.center,
                    delta: current.distance / previous.distance - 1.,
                    phase: TouchPhase::Moved,
                    ..Default::default()
                }),
            ));
        }
    }

    fn up(&mut self, slot: i32, events: &mut Vec<(usize, PlatformInput)>) {
        let Some(index) = self
            .contacts
            .iter()
            .position(|contact| contact.slot == slot)
        else {
            return;
        };
        self.frame(events);
        let contact = self.contacts.remove(index);
        self.previous_pair = self.pair();
        if !self.multi_touch {
            events.push(contact.event(TouchPhase::Ended));
        }
        if self.contacts.is_empty() {
            self.multi_touch = false;
        }
    }

    fn cancel(&mut self, events: &mut Vec<(usize, PlatformInput)>) {
        if !self.multi_touch {
            events.extend(
                self.contacts
                    .iter()
                    .map(|contact| contact.event(TouchPhase::Cancelled)),
            );
        }
        self.contacts.clear();
        self.previous_pair = None;
        self.multi_touch = false;
    }
}

impl Dispatch<wl_registry::WlRegistry, ()> for Input {
    fn event(
        state: &mut Self,
        registry: &wl_registry::WlRegistry,
        event: wl_registry::Event,
        _: &(),
        _: &Connection,
        queue: &QueueHandle<Self>,
    ) {
        match event {
            wl_registry::Event::Global {
                name,
                interface,
                version,
            } if interface == "wl_seat" && version >= 3 => {
                state.seats.entry(name).or_default().binding =
                    Some(registry.bind(name, version.min(5), queue, name));
            }
            wl_registry::Event::GlobalRemove { name } => {
                if let Some(mut seat) = state.seats.remove(&name) {
                    seat.cancel(&mut state.events);
                    if let Some(touch) = seat.native.take() {
                        touch.release();
                    }
                    if let Some(binding) =
                        seat.binding.take().filter(|binding| binding.version() >= 5)
                    {
                        binding.release();
                    }
                }
            }
            _ => {}
        }
    }
}

impl Dispatch<wl_seat::WlSeat, u32> for Input {
    fn event(
        state: &mut Self,
        native: &wl_seat::WlSeat,
        event: wl_seat::Event,
        name: &u32,
        _: &Connection,
        queue: &QueueHandle<Self>,
    ) {
        let (
            Some(seat),
            wl_seat::Event::Capabilities {
                capabilities: WEnum::Value(capabilities),
            },
        ) = (state.seats.get_mut(name), event)
        else {
            return;
        };
        if capabilities.contains(wl_seat::Capability::Touch) {
            if seat.native.is_none() {
                seat.native = Some(native.get_touch(queue, *name));
            }
        } else if let Some(touch) = seat.native.take() {
            seat.cancel(&mut state.events);
            touch.release();
        }
    }
}

impl Dispatch<wl_touch::WlTouch, u32> for Input {
    fn event(
        state: &mut Self,
        touch: &wl_touch::WlTouch,
        event: wl_touch::Event,
        name: &u32,
        _: &Connection,
        _: &QueueHandle<Self>,
    ) {
        let Some(seat) = state.seats.get_mut(name) else {
            return;
        };
        if seat.native.as_ref() != Some(touch) {
            return;
        }
        let at = |x: f64, y: f64| point(px(x as f32), px(y as f32));
        match event {
            wl_touch::Event::Down {
                surface, id, x, y, ..
            } => {
                let surface = surface.id().as_ptr() as usize;
                if surface != 0 {
                    state.next_id = state.next_id.wrapping_add(1);
                    seat.down(
                        Contact {
                            slot: id,
                            surface,
                            id: TouchId(state.next_id),
                            position: at(x, y),
                        },
                        &mut state.events,
                    );
                }
            }
            wl_touch::Event::Motion { id, x, y, .. } => seat.moved(id, at(x, y), &mut state.events),
            wl_touch::Event::Up { id, .. } => seat.up(id, &mut state.events),
            wl_touch::Event::Cancel => seat.cancel(&mut state.events),
            wl_touch::Event::Frame => seat.frame(&mut state.events),
            _ => {}
        }
    }
}

fn surface(window: &Window) -> Option<usize> {
    let RawWindowHandle::Wayland(handle) = HasWindowHandle::window_handle(window).ok()?.as_raw()
    else {
        return None;
    };
    Some(handle.surface.as_ptr() as usize)
}

pub(super) fn start(window: &mut Window, cx: &mut App) {
    let Ok(handle) = window.display_handle() else {
        return;
    };
    let RawDisplayHandle::Wayland(handle) = handle.as_raw() else {
        return;
    };
    // GPUI owns the live display. This guest backend only dispatches its own queue
    // on the foreground thread and never reads the shared Wayland socket.
    let backend = unsafe { Backend::from_foreign_display(handle.display.as_ptr().cast()) };
    let connection = Connection::from_backend(backend);
    let mut queue = connection.new_event_queue();
    let registry = connection.display().get_registry(&queue.handle(), ());
    window
        .spawn(cx, async move |cx| {
            let _registry = registry;
            let mut state = Input::default();
            loop {
                if let Err(error) = queue.dispatch_pending(&mut state) {
                    crate::app::journal::event("WARN", "touchscreen", error.to_string());
                    return;
                }
                if cx
                    .update(|main, cx| {
                        if state.events.is_empty() {
                            return;
                        }
                        let main_surface = surface(main);
                        let main_handle = Window::window_handle(main);
                        for (target, input) in state.events.drain(..) {
                            if main_surface == Some(target) {
                                main.dispatch_event(input, cx);
                                continue;
                            }
                            let mut input = Some(input);
                            for handle in cx
                                .windows()
                                .into_iter()
                                .filter(|handle| *handle != main_handle)
                            {
                                if handle
                                    .update(cx, |_, window, cx| {
                                        if surface(window) == Some(target) {
                                            if let Some(input) = input.take() {
                                                window.dispatch_event(input, cx);
                                            }
                                        }
                                    })
                                    .is_err()
                                {
                                    continue;
                                }
                                if input.is_none() {
                                    break;
                                }
                            }
                        }
                    })
                    .is_err()
                {
                    return;
                }
                let interval = if state.seats.values().any(|seat| seat.native.is_some()) {
                    8
                } else {
                    100
                };
                cx.background_executor()
                    .timer(Duration::from_millis(interval))
                    .await;
            }
        })
        .detach();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn contact(slot: i32, x: f32) -> Contact {
        Contact {
            slot,
            surface: 42,
            id: TouchId(slot as u64),
            position: point(px(x), px(10.)),
        }
    }

    #[test]
    fn single_contact_routes_tap_or_drag_through_gpui_touch_events() {
        let mut seat = Seat::default();
        let mut events = Vec::new();
        seat.down(contact(1, 10.), &mut events);
        seat.moved(1, point(px(30.), px(20.)), &mut events);
        seat.up(1, &mut events);
        assert!(matches!(
            events.as_slice(),
            [
                (
                    42,
                    PlatformInput::Touch(TouchEvent {
                        phase: TouchPhase::Started,
                        ..
                    })
                ),
                (
                    42,
                    PlatformInput::Touch(TouchEvent {
                        phase: TouchPhase::Moved,
                        ..
                    })
                ),
                (
                    42,
                    PlatformInput::Touch(TouchEvent {
                        phase: TouchPhase::Ended,
                        ..
                    })
                ),
            ]
        ));
    }

    #[test]
    fn pinch_cancels_the_tap_and_reports_pan_and_relative_scale() {
        let mut seat = Seat::default();
        let mut events = Vec::new();
        seat.down(contact(1, 10.), &mut events);
        seat.down(contact(2, 50.), &mut events);
        seat.moved(2, point(px(70.), px(10.)), &mut events);
        seat.up(2, &mut events);
        seat.moved(1, point(px(0.), px(10.)), &mut events);
        seat.up(1, &mut events);
        assert!(matches!(
            events.as_slice(),
            [
                (42, PlatformInput::Touch(TouchEvent { phase: TouchPhase::Started, .. })),
                (42, PlatformInput::Touch(TouchEvent { phase: TouchPhase::Cancelled, .. })),
                (42, PlatformInput::Scroll(pan)),
                (42, PlatformInput::Pinch(pinch)),
            ] if pan.delta.pixel_delta(px(1.)) == point(px(10.), px(0.))
                && pinch.position == point(px(40.), px(10.))
                && pinch.delta == 0.5
        ));
        events.clear();
        seat.down(contact(3, 10.), &mut events);
        assert!(
            matches!(events.as_slice(), [(42, PlatformInput::Touch(event))] if event.phase == TouchPhase::Started)
        );
    }
    #[test]
    fn parallel_finger_motion_pans_without_transient_zoom() {
        let mut seat = Seat::default();
        let mut events = Vec::new();
        seat.down(contact(1, 10.), &mut events);
        seat.down(contact(2, 50.), &mut events);
        events.clear();
        seat.moved(1, point(px(20.), px(20.)), &mut events);
        seat.moved(2, point(px(60.), px(20.)), &mut events);
        seat.frame(&mut events);
        assert!(matches!(
            events.as_slice(),
            [(42, PlatformInput::Scroll(pan))]
                if pan.delta.pixel_delta(px(1.)) == point(px(10.), px(10.))
        ));
    }
}
