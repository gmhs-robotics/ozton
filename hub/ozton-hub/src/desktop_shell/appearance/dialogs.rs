//! Create/Edit and Add (TOML import) theme dialogs.
use std::collections::HashMap;

use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState, Textarea, TextareaState};

use super::{AppearanceDialog, ThemeEditor};
use crate::{
    desktop_shell::{icons::icon_sized, Hub},
    theme::{
        self, format_hex, parse_hex, ui_px, Palette, ThemeAccents, ThemeColors, ThemeDef,
        VariantMode,
    },
};

impl ThemeEditor {
    pub(super) fn new(
        editing_id: Option<String>,
        name: String,
        light: Option<ThemeColors>,
        dark: Option<ThemeColors>,
        start_light: bool,
        window: &mut Window,
        cx: &mut Context<Hub>,
    ) -> Self {
        let name_input = cx.new(|cx| {
            InputState::new(window, cx)
                .default_value(name)
                .placeholder("Theme name")
        });
        cx.observe(&name_input, |_, _, cx| cx.notify()).detach();
        let edit_light = if start_light && light.is_some() {
            true
        } else {
            dark.is_none()
        };
        Self {
            editing_id,
            name_input,
            light,
            dark,
            edit_light,
            hex_inputs: HashMap::new(),
            error: None,
        }
    }

    pub(super) fn ensure_hex_inputs(&mut self, window: &mut Window, cx: &mut Context<Hub>) {
        let colors = if self.edit_light {
            self.light
        } else {
            self.dark
        };
        let Some(colors) = colors else {
            return;
        };
        for (key, _) in ThemeColors::FIELDS {
            let map_key = (self.edit_light, key);
            if let std::collections::hash_map::Entry::Vacant(e) = self.hex_inputs.entry(map_key) {
                let initial = format_hex(colors.get(key));
                let input = cx.new(|cx| {
                    InputState::new(window, cx)
                        .default_value(initial)
                        .placeholder("#RRGGBB")
                });
                cx.observe(&input, |_, _, cx| cx.notify()).detach();
                e.insert(input);
            }
        }
    }

    pub(super) fn apply_preset(
        &mut self,
        is_light: bool,
        preset: ThemeColors,
        window: &mut Window,
        cx: &mut Context<Hub>,
    ) {
        if is_light {
            self.light = Some(preset);
            self.edit_light = true;
        } else {
            self.dark = Some(preset);
            self.edit_light = false;
        }
        for (key, _) in ThemeColors::FIELDS {
            let hex = format_hex(preset.get(key));
            if let Some(input) = self.hex_inputs.get(&(is_light, key)) {
                input.update(cx, |state, cx| state.set_value(hex, window, cx));
            }
        }
        self.error = None;
    }

    /// Reads all active hex input fields back into `light`/`dark`, returning any parse errors.
    pub(super) fn sync_from_inputs(&mut self, cx: &App) -> Result<(), String> {
        let mut parse_err = None;
        for (is_light, colors_opt) in [(true, &mut self.light), (false, &mut self.dark)] {
            let Some(colors) = colors_opt else {
                continue;
            };
            for (key, label) in ThemeColors::FIELDS {
                if let Some(input) = self.hex_inputs.get(&(is_light, key)) {
                    let raw = input.read(cx).value().to_string();
                    match parse_hex(&raw) {
                        Ok(val) => colors.set(key, val),
                        Err(_) if parse_err.is_none() => {
                            parse_err = Some(format!(
                                "Invalid {} color '{raw}' (use #RRGGBB).",
                                label.to_lowercase()
                            ));
                        }
                        Err(_) => {}
                    }
                }
            }
        }
        if let Some(err) = parse_err {
            Err(err)
        } else {
            Ok(())
        }
    }
}

impl Hub {
    pub(super) fn open_create_theme(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let (base_light, base_dark) = self.model.themes.base_pair(self.model.prefs.accent);
        let start_light = self
            .model
            .prefs
            .resolved_is_light(&mut self.model.themes, self.system_light);
        let editor = ThemeEditor::new(
            None,
            "My Theme".into(),
            Some(base_light),
            Some(base_dark),
            start_light,
            window,
            cx,
        );
        self.appearance.dialog = Some(AppearanceDialog::Editor(Box::new(editor)));
    }

    pub(super) fn open_edit_theme(
        &mut self,
        theme: ThemeDef,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        let start_light = self
            .model
            .prefs
            .resolved_is_light(&mut self.model.themes, self.system_light);
        let editor = ThemeEditor::new(
            Some(theme.id),
            theme.name,
            theme.light,
            theme.dark,
            start_light,
            window,
            cx,
        );
        self.appearance.dialog = Some(AppearanceDialog::Editor(Box::new(editor)));
    }

    pub(super) fn open_duplicate_theme(
        &mut self,
        name: String,
        light: Option<ThemeColors>,
        dark: Option<ThemeColors>,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        let start_light = self
            .model
            .prefs
            .resolved_is_light(&mut self.model.themes, self.system_light);
        let editor = ThemeEditor::new(
            None,
            format!("{name} Copy"),
            light,
            dark,
            start_light,
            window,
            cx,
        );
        self.appearance.dialog = Some(AppearanceDialog::Editor(Box::new(editor)));
    }

    pub(super) fn open_add_theme(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let textarea = cx.new(|cx| {
            TextareaState::new(window, cx)
                .auto_grow(6, 12)
                .placeholder("name = \"Nord\"\n\n[dark]\nbg = \"#2E3440\"\npanel = \"#3B4252\"\naccent = \"#88C0D0\"\ntext = \"#ECEFF4\"")
        });
        cx.observe(&textarea, |_, _, cx| cx.notify()).detach();
        self.appearance.dialog = Some(AppearanceDialog::Import {
            textarea,
            error: None,
        });
    }

    pub(in crate::desktop_shell) fn appearance_dialog(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Option<Div> {
        let presets = collect_presets(&mut self.model.themes, self.model.prefs.accent);
        let dialog = self.appearance.dialog.as_mut()?;
        let body = match dialog {
            AppearanceDialog::Editor(editor) => {
                editor.ensure_hex_inputs(window, cx);
                let _ = editor.sync_from_inputs(cx);
                render_editor(editor, presets, p, cx)
            }
            AppearanceDialog::Import { textarea, error } => {
                render_import(textarea, error.as_deref(), p, cx)
            }
        };
        Some(
            div()
                .absolute()
                .inset_0()
                .bg(rgba(0x00000088))
                .flex()
                .items_center()
                .justify_center()
                .occlude()
                .on_mouse_down(
                    MouseButton::Left,
                    cx.listener(|hub, _, _, cx| {
                        hub.appearance.dialog = None;
                        cx.notify();
                    }),
                )
                .child(
                    div()
                        .id("appearance-dialog")
                        .w(ui_px(620.))
                        .max_w(relative(0.92))
                        .max_h(relative(0.88))
                        .overflow_y_scroll()
                        .bg(p.panel)
                        .border_1()
                        .border_color(p.border)
                        .rounded_xl()
                        .p_5()
                        .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                        .child(body),
                ),
        )
    }
}

/// Collects preset palettes directly from loaded TOML themes (Ozton + any variants).
fn collect_presets(
    catalog: &mut theme::ThemeCatalog,
    accent: theme::Accent,
) -> Vec<(String, bool, ThemeColors)> {
    let mut out = Vec::new();
    let (ozton_l, ozton_d) = catalog.base_pair(accent);
    out.push(("Ozton Light".into(), true, ozton_l));
    out.push(("Ozton Dark".into(), false, ozton_d));
    for def in catalog.list_all() {
        for var in def.variants {
            out.push((var.label, var.mode == VariantMode::Light, var.colors));
        }
    }
    out
}

fn render_editor(
    editor: &mut ThemeEditor,
    presets: Vec<(String, bool, ThemeColors)>,
    p: Palette,
    cx: &mut Context<Hub>,
) -> Div {
    let title = if editor.editing_id.is_some() {
        "Edit theme"
    } else {
        "Create theme"
    };
    let has_light = editor.light.is_some();
    let has_dark = editor.dark.is_some();
    let edit_light = editor.edit_light;
    let active_colors = if edit_light {
        editor.light
    } else {
        editor.dark
    };

    let header = div()
        .flex()
        .items_center()
        .justify_between()
        .pb_3()
        .border_b_1()
        .border_color(p.border)
        .child(
            div()
                .flex()
                .items_center()
                .gap_2()
                .child(icon_sized("brush", p.accent, 16.))
                .child(
                    div()
                        .text_size(ui_px(16.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.text)
                        .child(title),
                ),
        )
        .child(
            div()
                .id("editor-close")
                .px_2()
                .py_1()
                .rounded_md()
                .cursor_pointer()
                .text_color(p.dim)
                .hover(move |s| s.bg(p.raised).text_color(p.text))
                .child("Esc")
                .on_click(cx.listener(|hub, _, _, cx| {
                    hub.appearance.dialog = None;
                    cx.notify();
                })),
        );

    let mode_tabs = div()
        .flex()
        .items_center()
        .gap_2()
        .child(
            div()
                .id("ed-tab-light")
                .flex()
                .items_center()
                .gap_1p5()
                .px_3()
                .py_1p5()
                .rounded_md()
                .border_1()
                .border_color(if edit_light { p.accent } else { p.border })
                .bg(if edit_light { p.raised } else { p.panel })
                .text_color(if edit_light { p.text } else { p.muted })
                .cursor_pointer()
                .child(icon_sized("sun", p.text, 13.))
                .child(if has_light { "Light" } else { "+ Light" })
                .on_click(cx.listener(|hub, _, w, cx| {
                    let (base_l, _) = hub.model.themes.base_pair(hub.model.prefs.accent);
                    if let Some(AppearanceDialog::Editor(ed)) = hub.appearance.dialog.as_mut() {
                        if ed.light.is_none() {
                            ed.light = Some(base_l);
                        }
                        ed.edit_light = true;
                        ed.ensure_hex_inputs(w, cx);
                    }
                    cx.notify();
                })),
        )
        .child(
            div()
                .id("ed-tab-dark")
                .flex()
                .items_center()
                .gap_1p5()
                .px_3()
                .py_1p5()
                .rounded_md()
                .border_1()
                .border_color(if !edit_light { p.accent } else { p.border })
                .bg(if !edit_light { p.raised } else { p.panel })
                .text_color(if !edit_light { p.text } else { p.muted })
                .cursor_pointer()
                .child(icon_sized("moon", p.text, 13.))
                .child(if has_dark { "Dark" } else { "+ Dark" })
                .on_click(cx.listener(|hub, _, w, cx| {
                    let (_, base_d) = hub.model.themes.base_pair(hub.model.prefs.accent);
                    if let Some(AppearanceDialog::Editor(ed)) = hub.appearance.dialog.as_mut() {
                        if ed.dark.is_none() {
                            ed.dark = Some(base_d);
                        }
                        ed.edit_light = false;
                        ed.ensure_hex_inputs(w, cx);
                    }
                    cx.notify();
                })),
        )
        .when(has_light && has_dark, |el| {
            el.child(
                div()
                    .id("ed-remove-variant")
                    .px_2()
                    .py_1p5()
                    .rounded_md()
                    .cursor_pointer()
                    .text_size(ui_px(12.))
                    .text_color(p.dim)
                    .hover(move |s| s.text_color(p.danger))
                    .child(if edit_light {
                        "Remove light"
                    } else {
                        "Remove dark"
                    })
                    .on_click(cx.listener(|hub, _, _, cx| {
                        if let Some(AppearanceDialog::Editor(ed)) = hub.appearance.dialog.as_mut() {
                            if ed.edit_light && ed.dark.is_some() {
                                ed.light = None;
                                ed.edit_light = false;
                            } else if !ed.edit_light && ed.light.is_some() {
                                ed.dark = None;
                                ed.edit_light = true;
                            }
                        }
                        cx.notify();
                    })),
            )
        });

    let preset_row = div()
        .flex()
        .items_center()
        .flex_wrap()
        .gap_1p5()
        .child(
            div()
                .text_size(ui_px(11.))
                .text_color(p.dim)
                .child("Preset:"),
        )
        .children(
            presets
                .into_iter()
                .enumerate()
                .map(|(i, (label, is_light, colors))| {
                    preset_btn(("preset", i), label, p, cx, move |hub, w, cx| {
                        if let Some(AppearanceDialog::Editor(ed)) = hub.appearance.dialog.as_mut() {
                            ed.apply_preset(is_light, colors, w, cx);
                        }
                    })
                }),
        );

    let preview = active_colors.map(|c| {
        let lp = c.to_palette(edit_light);
        div()
            .flex()
            .items_center()
            .justify_between()
            .p_3()
            .rounded_lg()
            .bg(lp.bg)
            .border_1()
            .border_color(lp.border)
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_0p5()
                    .child(
                        div()
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(lp.text)
                            .child("Live preview"),
                    )
                    .child(
                        div()
                            .text_size(ui_px(11.))
                            .text_color(lp.dim)
                            .child("Secondary text & border contrast"),
                    ),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(
                        div()
                            .px_2p5()
                            .py_1()
                            .rounded_md()
                            .bg(lp.raised)
                            .border_1()
                            .border_color(lp.border)
                            .text_size(ui_px(12.))
                            .text_color(lp.text)
                            .child("Secondary"),
                    )
                    .child(
                        div()
                            .px_2p5()
                            .py_1()
                            .rounded_md()
                            .bg(lp.accent)
                            .text_size(ui_px(12.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(lp.on_action)
                            .child("Primary"),
                    ),
            )
    });

    let mut token_grid = div().flex().flex_wrap().gap_2();
    if let Some(colors) = active_colors {
        for (key, label) in ThemeColors::FIELDS {
            if let Some(input) = editor.hex_inputs.get(&(edit_light, key)) {
                let swatch = rgb(colors.get(key));
                let raw = input.read(cx).value().to_string();
                let invalid = parse_hex(&raw).is_err();
                token_grid = token_grid.child(
                    div()
                        .w(ui_px(180.))
                        .flex()
                        .flex_col()
                        .gap_1()
                        .p_2()
                        .rounded_md()
                        .bg(p.bg)
                        .border_1()
                        .border_color(if invalid { p.danger } else { p.border })
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_1p5()
                                .child(
                                    div()
                                        .size(ui_px(14.))
                                        .rounded_sm()
                                        .bg(swatch)
                                        .border_1()
                                        .border_color(p.outline),
                                )
                                .child(
                                    div()
                                        .text_size(ui_px(11.))
                                        .text_color(p.muted)
                                        .truncate()
                                        .child(label),
                                ),
                        )
                        .child(
                            div()
                                .font_family(theme::mono_font())
                                .child(Input::new(input)),
                        ),
                );
            }
        }
    }

    let footer = div()
        .flex()
        .items_center()
        .justify_between()
        .pt_3()
        .border_t_1()
        .border_color(p.border)
        .child(
            div()
                .text_size(ui_px(12.))
                .text_color(p.danger)
                .child(editor.error.clone().unwrap_or_default()),
        )
        .child(
            div()
                .flex()
                .items_center()
                .gap_2()
                .child(
                    div()
                        .id("ed-cancel")
                        .px_3()
                        .py_1p5()
                        .rounded_md()
                        .border_1()
                        .border_color(p.border)
                        .bg(p.raised)
                        .text_color(p.text)
                        .cursor_pointer()
                        .child("Cancel")
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.appearance.dialog = None;
                            cx.notify();
                        })),
                )
                .child(
                    div()
                        .id("ed-save")
                        .px_3()
                        .py_1p5()
                        .rounded_md()
                        .bg(p.accent)
                        .text_color(p.on_action)
                        .font_weight(FontWeight::SEMIBOLD)
                        .cursor_pointer()
                        .child("Save theme")
                        .on_click(cx.listener(|hub, _, _, cx| {
                            let result = (|| {
                                let Some(AppearanceDialog::Editor(ed)) =
                                    hub.appearance.dialog.as_mut()
                                else {
                                    return Err("Editor closed".into());
                                };
                                ed.sync_from_inputs(cx)?;
                                let name = ed.name_input.read(cx).value().trim().to_owned();
                                let id = ed
                                    .editing_id
                                    .clone()
                                    .unwrap_or_else(|| hub.model.themes.unique_id(&name));
                                let def = ThemeDef {
                                    id,
                                    name,
                                    builtin: false,
                                    default_light_variant: None,
                                    default_dark_variant: None,
                                    light: ed.light,
                                    dark: ed.dark,
                                    accents: ThemeAccents::default(),
                                    variants: vec![],
                                    source_path: None,
                                };
                                hub.model.themes.save_user_theme(def.clone())?;
                                Ok::<ThemeDef, String>(def)
                            })();
                            match result {
                                Ok(saved) => {
                                    let label = saved.name.clone();
                                    let id = saved.id.clone();
                                    hub.model.prefs.set_active_theme(id);
                                    hub.model.persist_preferences();
                                    hub.model.succeed(format!("Saved theme “{label}” as TOML"));
                                    hub.appearance.dialog = None;
                                }
                                Err(err) => {
                                    if let Some(AppearanceDialog::Editor(ed)) =
                                        hub.appearance.dialog.as_mut()
                                    {
                                        ed.error = Some(err);
                                    }
                                }
                            }
                            cx.notify();
                        })),
                ),
        );

    div()
        .flex()
        .flex_col()
        .gap_3()
        .child(header)
        .child(
            div()
                .flex()
                .flex_col()
                .gap_1()
                .child(
                    div()
                        .text_size(ui_px(12.))
                        .text_color(p.muted)
                        .child("Name"),
                )
                .child(Input::new(&editor.name_input)),
        )
        .child(mode_tabs)
        .child(preset_row)
        .children(preview)
        .child(token_grid)
        .child(footer)
}

fn preset_btn(
    id: impl Into<ElementId>,
    label: String,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> Stateful<Div> {
    div()
        .id(id)
        .px_2()
        .py_1()
        .rounded_md()
        .border_1()
        .border_color(p.border)
        .bg(p.bg)
        .text_size(ui_px(11.))
        .text_color(p.muted)
        .cursor_pointer()
        .hover(move |s| s.bg(p.raised).text_color(p.text))
        .child(label)
        .on_click(cx.listener(move |hub, _, w, cx| {
            on_click(hub, w, cx);
            cx.notify();
        }))
}

fn render_import(
    textarea: &Entity<TextareaState>,
    error: Option<&str>,
    p: Palette,
    cx: &mut Context<Hub>,
) -> Div {
    let sample = "name = \"Nord\"\n[dark]\nbg = \"#2E3440\"\npanel = \"#3B4252\"\naccent = \"#88C0D0\"\ntext = \"#ECEFF4\"";
    div()
        .flex()
        .flex_col()
        .gap_3()
        .child(
            div()
                .flex()
                .items_center()
                .justify_between()
                .pb_3()
                .border_b_1()
                .border_color(p.border)
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(icon_sized("plus", p.accent, 16.))
                        .child(
                            div()
                                .text_size(ui_px(16.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.text)
                                .child("Add theme"),
                        ),
                )
                .child(
                    div()
                        .id("imp-file")
                        .px_2p5()
                        .py_1()
                        .rounded_md()
                        .border_1()
                        .border_color(p.border)
                        .bg(p.raised)
                        .text_size(ui_px(12.))
                        .text_color(p.text)
                        .cursor_pointer()
                        .hover(move |s| s.border_color(p.outline))
                        .child("Import TOML file…")
                        .on_click(cx.listener(|hub, _, w, cx| {
                            if let Some(path) = rfd::FileDialog::new()
                                .add_filter("Ozton theme TOML", &["toml"])
                                .pick_file()
                            {
                                match std::fs::read_to_string(&path) {
                                    Ok(contents) => {
                                        if let Some(AppearanceDialog::Import { textarea, error }) =
                                            hub.appearance.dialog.as_mut()
                                        {
                                            textarea.update(cx, |s, cx| {
                                                s.set_value(contents, w, cx);
                                            });
                                            *error = None;
                                        }
                                    }
                                    Err(err) => {
                                        if let Some(AppearanceDialog::Import { error, .. }) =
                                            hub.appearance.dialog.as_mut()
                                        {
                                            *error = Some(format!("Could not read file: {err}"));
                                        }
                                    }
                                }
                            }
                            cx.notify();
                        })),
                ),
        )
        .child(
            div()
                .text_size(ui_px(12.))
                .text_color(p.muted)
                .child("Import a .toml theme file or paste a full or partial Ozton theme below. Omitted colors inherit from ozton.toml."),
        )
        .child(
            div()
                .p_2()
                .rounded_md()
                .bg(p.bg)
                .border_1()
                .border_color(p.border)
                .font_family(theme::mono_font())
                .text_size(ui_px(11.))
                .text_color(p.dim)
                .child(sample),
        )
        .child(
            div()
                .font_family(theme::mono_font())
                .child(Textarea::new(textarea).h(ui_px(180.))),
        )
        .when_some(error, |el, msg| {
            el.child(div().text_size(ui_px(12.)).text_color(p.danger).child(msg.to_owned()))
        })
        .child(
            div()
                .flex()
                .justify_end()
                .gap_2()
                .pt_2()
                .border_t_1()
                .border_color(p.border)
                .child(
                    div()
                        .id("imp-cancel")
                        .px_3()
                        .py_1p5()
                        .rounded_md()
                        .border_1()
                        .border_color(p.border)
                        .bg(p.raised)
                        .text_color(p.text)
                        .cursor_pointer()
                        .child("Cancel")
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.appearance.dialog = None;
                            cx.notify();
                        })),
                )
                .child(
                    div()
                        .id("imp-add")
                        .px_3()
                        .py_1p5()
                        .rounded_md()
                        .bg(p.accent)
                        .text_color(p.on_action)
                        .font_weight(FontWeight::SEMIBOLD)
                        .cursor_pointer()
                        .child("Add theme")
                        .on_click(cx.listener(|hub, _, _, cx| {
                            let raw = match hub.appearance.dialog.as_ref() {
                                Some(AppearanceDialog::Import { textarea, .. }) => {
                                    textarea.read(cx).value().to_string()
                                }
                                _ => return,
                            };
                            match hub.model.themes.import_toml(&raw) {
                                Ok(theme) => {
                                    let name = theme.name.clone();
                                    let id = theme.id.clone();
                                    hub.model.prefs.set_active_theme(id);
                                    hub.model.persist_preferences();
                                    hub.model.succeed(format!("Added theme “{name}”"));
                                    hub.appearance.dialog = None;
                                }
                                Err(err) => {
                                    if let Some(AppearanceDialog::Import { error, .. }) =
                                        hub.appearance.dialog.as_mut()
                                    {
                                        *error = Some(err);
                                    }
                                }
                            }
                            cx.notify();
                        })),
                ),
        )
}
