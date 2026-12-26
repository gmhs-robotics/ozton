use alacritty_terminal::{
    grid::Scroll,
    index::{Column, Point as GridPoint, Side},
    selection::{Selection, SelectionType},
    term::viewport_to_point,
};

use super::*;

impl Layout {
    fn hit(self, pos: Point<Pixels>, offset: usize) -> (GridPoint, Side) {
        let size = self.size();
        let x = (pos.x - self.bounds.origin.x) / self.width;
        let y = (pos.y - self.bounds.origin.y) / self.height;
        let row = (y as usize).min(size.num_lines as usize - 1);
        let col = (x as usize).min(size.num_cols as usize - 1);
        (
            viewport_to_point(offset, GridPoint::new(row, Column(col))),
            if x - (col as f32) < 0.5 {
                Side::Left
            } else {
                Side::Right
            },
        )
    }
}

impl Shell {
    pub(super) fn begin_selection(
        &mut self,
        e: &MouseDownEvent,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.focus.focus(w, cx);
        cx.stop_propagation();
        let (Some(layout), Some(session)) = (self.layout, &self.session) else {
            return;
        };
        let mut term = session.term.lock();
        let (point, side) = layout.hit(e.position, term.grid().display_offset());
        let kind = match e.click_count {
            2 => SelectionType::Semantic,
            3 => SelectionType::Lines,
            _ => SelectionType::Simple,
        };
        term.selection = Some(Selection::new(kind, point, side));
        self.selecting = true;
        cx.notify();
    }

    pub(super) fn update_selection(
        &mut self,
        e: &MouseMoveEvent,
        _: &mut Window,
        cx: &mut Context<Self>,
    ) {
        if !self.selecting {
            return;
        }
        let (Some(layout), Some(session)) = (self.layout, &self.session) else {
            return;
        };
        let mut term = session.term.lock();
        let (point, side) = layout.hit(e.position, term.grid().display_offset());
        if let Some(selection) = &mut term.selection {
            selection.update(point, side);
        }
        cx.notify();
    }

    pub(super) fn finish_selection(
        &mut self,
        _: &MouseUpEvent,
        _: &mut Window,
        _: &mut Context<Self>,
    ) {
        self.selecting = false;
    }

    pub(super) fn scroll(&mut self, e: &ScrollEvent, _: &mut Window, cx: &mut Context<Self>) {
        let (Some(layout), Some(session)) = (self.layout, &self.session) else {
            return;
        };
        self.wheel += e.delta.pixel_delta(layout.height).y / layout.height;
        let lines = self.wheel as i32;
        self.wheel -= lines as f32;
        session.term.lock().scroll_display(Scroll::Delta(lines));
        cx.stop_propagation();
        cx.notify();
    }
}
