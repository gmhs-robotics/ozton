use super::*;

pub(in crate::workspaces::behaviors) fn with_controls(
    card: Div,
    node: &Node,
    zoom: f32,
    form: Option<Div>,
    cx: &Context<Hub>,
) -> Div {
    let Some(form) = form else { return card };
    let id = node.id.clone();
    let measured = id.clone();
    let hub = cx.weak_entity();
    card.child(
        canvas(
            move |bounds, _, cx| {
                let height = f32::from(bounds.size.height) / zoom;
                let _ = hub.update(cx, |hub, cx| {
                    if hub.model.behaviors.set_card_height(measured, height) {
                        cx.notify();
                    }
                });
            },
            |_, _, _, _| (),
        )
        .absolute()
        .inset_0(),
    )
    .child(
        div()
            .pt(px(graph::height(node) * zoom))
            .px(px(10. * zoom))
            .pb(px(10. * zoom))
            .child(ScaledControls {
                rem_size: crate::theme::ui_rem_size(zoom),
                child: div()
                    .id(SharedString::from(format!("controls-{id}")))
                    .cursor_default()
                    .capture_any_mouse_down(cx.listener(
                        move |hub, event: &MouseDownEvent, _, cx| {
                            if event.button == MouseButton::Left {
                                let editor = &mut hub.model.behaviors;
                                editor.view.cancel();
                                editor.preview.start = false;
                                editor.selected.clone_from(&id);
                                cx.notify();
                            }
                        },
                    ))
                    .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                    .on_mouse_down(MouseButton::Right, |_, _, cx| cx.stop_propagation())
                    .text_size(ui_px(12.))
                    .child(form)
                    .into_any_element(),
            }),
    )
}

struct ScaledControls {
    rem_size: Pixels,
    child: AnyElement,
}

impl Element for ScaledControls {
    type RequestLayoutState = ();
    type PrepaintState = ();

    fn id(&self) -> Option<ElementId> {
        None
    }

    fn source_location(&self) -> Option<&'static std::panic::Location<'static>> {
        None
    }

    fn request_layout(
        &mut self,
        _: Option<&GlobalElementId>,
        _: Option<&InspectorElementId>,
        window: &mut Window,
        cx: &mut App,
    ) -> (LayoutId, ()) {
        (
            window.with_rem_size(Some(self.rem_size), |window| {
                self.child.request_layout(window, cx)
            }),
            (),
        )
    }

    fn prepaint(
        &mut self,
        _: Option<&GlobalElementId>,
        _: Option<&InspectorElementId>,
        _: Bounds<Pixels>,
        _: &mut (),
        window: &mut Window,
        cx: &mut App,
    ) {
        window.with_rem_size(Some(self.rem_size), |window| {
            self.child.prepaint(window, cx);
        });
    }

    fn paint(
        &mut self,
        _: Option<&GlobalElementId>,
        _: Option<&InspectorElementId>,
        _: Bounds<Pixels>,
        _: &mut (),
        _: &mut (),
        window: &mut Window,
        cx: &mut App,
    ) {
        window.with_rem_size(Some(self.rem_size), |window| {
            self.child.paint(window, cx);
        });
    }
}
