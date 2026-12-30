use ozton_analysis::log::Row;

use super::*;

impl Run {
    pub(super) fn new(model: &Model, session: &Session, first: &Row, clockwise: bool) -> Self {
        Self {
            first: first.packet_key(),
            last: first.packet_key(),
            last_time: first.time,
            count: 0,
            rows: 0,
            clockwise,
            inputs: Arc::new(Mutex::new(Inputs::new(&model.robot, session))),
            prediction: None,
        }
    }

    pub(super) fn update(
        &mut self,
        model: &Arc<Model>,
        session: &Session,
        first: &Row,
        predict: bool,
    ) -> Result<bool, String> {
        let rows = &session.rows;
        let mut offset = self.count;
        if offset != 0
            && ((rows.len() == offset && rows.as_ptr() as usize != self.rows)
                || !rows
                    .get(offset - 1)
                    .is_some_and(|r| self.last.matches(r) && r.time == self.last_time))
        {
            // A displaced boundary may mean late insertion. Rebuild integrated
            // tracks and solver history together so reverse seeks see it too.
            *self = Self::new(model, session, first, self.clockwise);
            offset = 0;
        }
        if offset < rows.len() {
            self.prediction = None;
        }
        let mut input = self.inputs.lock().map_err(|e| e.to_string())?;
        for row in &rows[offset..] {
            if relevant(&row.kind) {
                input.append(&model.robot, row, self.clockwise);
            }
        }
        let last = rows.last().unwrap();
        self.last = last.packet_key();
        self.last_time = last.time;
        self.count = rows.len();
        self.rows = rows.as_ptr() as usize;
        if predict
            && self.prediction.is_none()
            && let Some(start) = input.start
            && (model.passive || input.needs_drive)
        {
            self.prediction = Some(Prediction::new(model.clone(), self.inputs.clone(), start)?);
        }
        Ok(input.start.is_some() || predict && input.wheels.at(session.duration).next().is_some())
    }
}
