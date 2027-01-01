use ozton_log::Value;

use super::{Alliance, BoundRoute, Route, Setup, Side};

pub(super) struct Selector<R, E> {
    pub selected: Option<BoundRoute<R, E>>,
    line: Vec<u8>,
    overflow: bool,
}

impl<R: 'static, E: 'static> Selector<R, E> {
    pub fn new() -> Self {
        Self {
            selected: None,
            line: Vec::new(),
            overflow: false,
        }
    }

    pub fn poll(&mut self, routes: &[Route<R, E>]) {
        for _ in 0..4096 {
            // SAFETY: Channel 1 is the user USB serial channel.
            let Ok(byte) = u8::try_from(unsafe { vex_sdk::vexSerialReadChar(1) }) else {
                break;
            };
            if byte == b'\n' {
                if self.overflow {
                    response("SIM_ROUTE_SELECTION", [("accepted", Value::Bool(false))]);
                } else if let Ok(line) = std::str::from_utf8(&self.line) {
                    if line == "routes" {
                        for route in routes {
                            describe(route);
                        }
                        response("SIM_ROUTES_END", []);
                    } else {
                        let selected = select(routes, line);
                        response(
                            "SIM_ROUTE_SELECTION",
                            [("accepted", Value::Bool(selected.is_some()))],
                        );
                        if let Some(selected) = selected {
                            self.selected = Some(selected);
                        }
                    }
                }
                self.clear_input();
            } else if self.line.len() < 4096 {
                self.line.push(byte);
            } else {
                self.overflow = true;
            }
        }
    }

    pub fn clear_input(&mut self) {
        self.line.clear();
        self.overflow = false;
    }
}

fn select<R: 'static, E: 'static>(routes: &[Route<R, E>], line: &str) -> Option<BoundRoute<R, E>> {
    let mut fields = line.splitn(5, '\t');
    if fields.next()? != "select" {
        return None;
    }
    let setup = match fields.next()? {
        "match" => Setup::Match,
        "skills" => Setup::Skills,
        _ => return None,
    };
    let (alliance, side) = match (fields.next()?, fields.next()?) {
        ("blue", "left") => (Alliance::Blue, Side::Left),
        ("blue", "right") => (Alliance::Blue, Side::Right),
        ("red", "left") => (Alliance::Red, Side::Left),
        ("red", "right") => (Alliance::Red, Side::Right),
        _ => return None,
    };
    let label = fields.next()?;
    let mut matching = routes.iter().filter(|route| route.label == label);
    let route = matching.next()?;
    if matching.next().is_some() {
        return None;
    }
    route.select(setup, alliance, side)
}

fn describe<R: 'static, E: 'static>(route: &Route<R, E>) {
    for (setup, setup_name) in [(Setup::Match, "match"), (Setup::Skills, "skills")] {
        for (alliance, alliance_name) in [(Alliance::Blue, "blue"), (Alliance::Red, "red")] {
            for (side, side_name) in [(Side::Left, "left"), (Side::Right, "right")] {
                if route.select(setup, alliance, side).is_some() {
                    response(
                        "SIM_ROUTE",
                        [
                            ("label", Value::Text(route.label)),
                            ("setup", Value::Text(setup_name)),
                            ("alliance", Value::Text(alliance_name)),
                            ("side", Value::Text(side_name)),
                        ],
                    );
                }
            }
        }
    }
}

fn response<'a, const N: usize>(kind: &str, fields: [(&'a str, Value<'a>); N]) {
    let mut bytes = Vec::new();
    if let Err(error) = ozton_log::encode(&mut bytes, kind, None, fields) {
        eprintln!("Could not encode USB route response: {error}");
        return;
    }
    // SAFETY: The mock USB channel copies this slice before returning.
    let written = unsafe { vex_sdk::vexSerialWriteBuffer(1, bytes.as_ptr(), bytes.len() as u32) };
    if written != bytes.len() as i32 {
        eprintln!("Could not write USB route response");
    }
}
