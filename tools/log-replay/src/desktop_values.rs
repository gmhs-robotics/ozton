//! Form controls for the extensible values stored in legacy project settings.
use std::collections::BTreeMap;

use egui_macroquad::egui as eg;
use serde_json::{Map, Number, Value};

pub(crate) fn settings(ui: &mut eg::Ui, id: &str, values: &mut BTreeMap<String, Value>) -> bool {
    ui.push_id(id, |ui| {
        let (mut changed, remove) = properties(ui, values.iter_mut());
        if let Some(key) = remove {
            values.remove(&key);
            changed = true;
        }
        if let Some((key, value)) = add_property(ui, |key| values.contains_key(key)) {
            values.insert(key, value);
            changed = true;
        }
        changed
    })
    .inner
}

fn properties<'a>(
    ui: &mut eg::Ui,
    values: impl Iterator<Item = (&'a String, &'a mut Value)>,
) -> (bool, Option<String>) {
    let mut changed = false;
    let mut remove = None;
    for (key, value) in values {
        ui.push_id(("property", key), |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.strong(key);
                if ui
                    .small_button("×")
                    .on_hover_text("Remove property")
                    .clicked()
                {
                    remove = Some(key.clone());
                }
                changed |= field(ui, value);
            });
        });
    }
    (changed, remove)
}

fn add_property(ui: &mut eg::Ui, contains: impl Fn(&str) -> bool) -> Option<(String, Value)> {
    let id = ui.id().with("new_property");
    let mut name = ui.data_mut(|data| data.get_temp::<String>(id).unwrap_or_default());
    let added = ui
        .horizontal_wrapped(|ui| {
            ui.add(
                eg::TextEdit::singleline(&mut name)
                    .hint_text("Property name")
                    .desired_width(135.0),
            );
            let key = name.trim();
            ui.add_enabled_ui(!key.is_empty() && !contains(key), |ui| {
                add_value(ui, "Add property").map(|value| (key.to_owned(), value))
            })
            .inner
        })
        .inner;
    if added.is_some() {
        name.clear();
    }
    ui.data_mut(|data| data.insert_temp(id, name));
    added
}

fn add_value(ui: &mut eg::Ui, label: &str) -> Option<Value> {
    ui.menu_button(label, |ui| {
        for (name, value) in [
            ("Text", Value::String(String::new())),
            ("Number", Value::Number(0.into())),
            (
                "Decimal",
                Value::Number(Number::from_f64(0.0).expect("finite zero")),
            ),
            ("Toggle", Value::Bool(false)),
            ("Group", Value::Object(Map::new())),
            ("List", Value::Array(Vec::new())),
            ("Null", Value::Null),
        ] {
            if ui.button(name).clicked() {
                ui.close_menu();
                return Some(value);
            }
        }
        None
    })
    .inner
    .flatten()
}

fn field(ui: &mut eg::Ui, value: &mut Value) -> bool {
    match value {
        Value::String(text) => ui.text_edit_singleline(text).changed(),
        Value::Bool(enabled) => ui.checkbox(enabled, "Enabled").changed(),
        Value::Number(number) => number_field(ui, number),
        Value::Null => {
            ui.weak("Null");
            false
        }
        Value::Object(values) => eg::CollapsingHeader::new(format!("Group ({})", values.len()))
            .id_salt("group")
            .show(ui, |ui| {
                let (mut changed, remove) = properties(ui, values.iter_mut());
                if let Some(key) = remove {
                    values.remove(&key);
                    changed = true;
                }
                if let Some((key, value)) = add_property(ui, |key| values.contains_key(key)) {
                    values.insert(key, value);
                    changed = true;
                }
                changed
            })
            .body_returned
            .unwrap_or_default(),
        Value::Array(values) => eg::CollapsingHeader::new(format!("List ({})", values.len()))
            .id_salt("list")
            .show(ui, |ui| list(ui, values))
            .body_returned
            .unwrap_or_default(),
    }
}

fn list(ui: &mut eg::Ui, values: &mut Vec<Value>) -> bool {
    let mut changed = false;
    let mut remove = None;
    let mut move_up = None;
    for (index, value) in values.iter_mut().enumerate() {
        ui.push_id(index, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.weak(format!("{}", index + 1));
                if ui
                    .add_enabled(index > 0, eg::Button::new("↑").small())
                    .on_hover_text("Move item up")
                    .clicked()
                {
                    move_up = Some(index);
                }
                if ui.small_button("×").on_hover_text("Remove item").clicked() {
                    remove = Some(index);
                }
                changed |= field(ui, value);
            });
        });
    }
    if let Some(index) = move_up {
        values.swap(index, index - 1);
        changed = true;
    }
    if let Some(index) = remove {
        values.remove(index);
        changed = true;
    }
    if let Some(value) = add_value(ui, "Add item") {
        values.push(value);
        changed = true;
    }
    changed
}

fn number_field(ui: &mut eg::Ui, number: &mut Number) -> bool {
    let edit = if let Some(mut signed) = number.as_i64() {
        ui.add(eg::DragValue::new(&mut signed))
            .changed()
            .then(|| Number::from(signed))
    } else if let Some(mut unsigned) = number.as_u64() {
        ui.add(eg::DragValue::new(&mut unsigned))
            .changed()
            .then(|| Number::from(unsigned))
    } else if let Some(mut decimal) = number.as_f64() {
        ui.add(eg::DragValue::new(&mut decimal).speed(0.01))
            .changed()
            .then(|| Number::from_f64(decimal))
            .flatten()
    } else {
        None
    };
    if let Some(edit) = edit {
        *number = edit;
        return true;
    }
    false
}
