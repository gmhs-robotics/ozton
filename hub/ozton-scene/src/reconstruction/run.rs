use ozton_analysis::log::Row;

use super::*;

impl Run {
    pub(super) fn new(model: &Model, first: &Row) -> Self {
        Self {
            first: first.packet_key(),
            last: first.packet_key(),
            last_time: first.time,
            count: 0,
            rows: 0,
            inputs: Inputs::new(&model.robot),
        }
    }

    pub(super) fn update(&mut self, model: &Model, session: &Session, first: &Row) {
        let rows = &session.rows;
        let mut offset = self.count;
        if offset != 0
            && ((rows.len() == offset && rows.as_ptr() as usize != self.rows)
                || !rows
                    .get(offset - 1)
                    .is_some_and(|r| self.last.matches(r) && r.time == self.last_time))
        {
            // A late insertion can change all subsequent integrated positions.
            *self = Self::new(model, first);
            offset = 0;
        }
        for row in &rows[offset..] {
            self.inputs.append(row);
        }
        if let Some(last) = rows.last() {
            self.last = last.packet_key();
            self.last_time = last.time;
        }
        self.count = rows.len();
        self.rows = rows.as_ptr() as usize;
    }
}
