use super::*;
use crate::field::judging::Contact as Hit;
impl Tick<'_> {
    pub(super) fn evaluate(
        &mut self,
        step: &Instruction,
        s: &mut State,
        prior: &[State],
        program: &[Instruction],
    ) -> Result<bool, crate::SimulationError> {
        use Op::*;
        let id = &step.node.id;
        let args = &step.args;
        let input = |i: usize| prior[args[i]].high;
        let high = args.first().is_some_and(|_| input(0));
        let rising = high && !s.previous;
        s.previous = high;
        let now = self.elapsed;
        let c = &self.world.chassis;
        Ok(match &step.node.op {
            Group { .. } => unreachable!("groups are expanded before evaluation"),
            During { phase } => self.world.behavior_phase() == *phase,
            GameItem { .. } => unreachable!("game items compile to sequences"),
            Elapsed { seconds } => now + 1e-9 >= *seconds,
            op @ (Region { .. } | Rect { .. }) => self.world.check_region(op)?,
            Near {
                point_m: [x, y],
                radius_m,
            } => (x - c.x_m).hypot(y - c.y_m) <= *radius_m,
            Approaching { point_m: [x, y] } => {
                (x - c.x_m) * c.vx_world_mps + (y - c.y_m) * c.vy_world_mps > 0.
            }
            Heading { degrees, tolerance } => {
                ((c.heading_rad.to_degrees() - degrees + 180.).rem_euclid(360.) - 180.).abs()
                    <= *tolerance
            }
            Stationary { mps, deg_s } => {
                c.vx_world_mps.hypot(c.vy_world_mps) <= *mps
                    && c.omega_radps.to_degrees().abs() <= *deg_s
            }
            Capture {
                link,
                center_m,
                half_m,
                dwell_s,
            } => {
                let pieces = &prior[args[0]].pieces;
                if high {
                    s.start = None;
                    s.count = 0
                }
                if !pieces.is_empty() && s.count == 0 {
                    if self
                        .world
                        .captured(pieces.clone(), link, *center_m, *half_m)?
                    {
                        if now - *s.start.get_or_insert(now) + 1e-9 >= *dwell_s {
                            s.count = 1;
                            self.emit(id, "capture", format!("pieces {pieces:?}"));
                        }
                    } else {
                        s.start = None
                    }
                }
                s.count > 0
            }
            Contact { link } => {
                let pieces = &prior[args[0]].pieces;
                if high {
                    s.count = 0
                }
                if !pieces.is_empty() && s.count == 0 {
                    let mut hit = false;
                    self.world.visit_robot_contacts(|body, contact, _| {
                        if (link.is_empty() || body == link)
                            && matches!(contact,Hit::Piece(i) if pieces.contains(&i))
                        {
                            hit = true
                        }
                    });
                    if hit {
                        s.count = 1;
                        self.emit(id, "contact", format!("pieces {pieces:?}"))
                    }
                }
                s.count > 0
            }
            All => args.iter().all(|&i| prior[i].high),
            Any => args.iter().any(|&i| prior[i].high),
            Not => !high,
            Branch => {
                if high {
                    input(1)
                } else {
                    input(2)
                }
            }
            Edge => rising,
            Stable { seconds, jitter_s } => {
                if rising {
                    s.next = now + seconds + self.rng.uniform(-jitter_s, *jitter_s)
                }
                high && now + 1e-9 >= s.next
            }
            Cooldown { seconds } => {
                let fire = high && now + 1e-9 >= s.next;
                if fire {
                    s.next = now + seconds
                }
                fire
            }
            Count { target } => {
                if rising {
                    s.count = s.count.saturating_add(1);
                    self.emit(id, "count", s.count.to_string())
                }
                s.count >= *target
            }
            Sequence { .. } | Curve { .. } => false,
            Action { .. } => self.action(step, s, program, high)?,
            Assert { timeout_s, message } => {
                let triggered = args.len() == 2;
                if (!triggered && s.start.is_none()) || (triggered && rising) {
                    if s.pending {
                        return Err(format!("{message} (retriggered before success)").into());
                    }
                    s.start = Some(now);
                    s.pending = true;
                    self.emit(id, "waiting", message);
                }
                if s.pending {
                    if input(args.len() - 1) {
                        s.pending = false;
                        self.emit(id, "passed", message)
                    } else if now - s.start.unwrap() + 1e-9 >= *timeout_s {
                        return Err(message.clone().into());
                    }
                }
                s.start.is_some() && !s.pending
            }
            Fail { message } => {
                if high {
                    return Err(message.clone().into());
                }
                false
            }
            Partner {
                axes: [left_x, left_y, right_x, right_y],
                buttons,
            } => {
                if self.world.behavior_phase() != Phase::Driver {
                    return Ok(false);
                }
                *self.partner = Some(if high {
                    ControllerInput {
                        id: 1,
                        connected: true,
                        left_x: *left_x,
                        left_y: *left_y,
                        right_x: *right_x,
                        right_y: *right_y,
                        buttons: *buttons,
                    }
                } else {
                    ControllerInput::idle(1)
                });
                high
            }
        })
    }
}
