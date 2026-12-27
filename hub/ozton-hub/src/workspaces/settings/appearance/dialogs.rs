//! Create/Edit and Add (TOML import) theme dialogs.
use std::collections::HashMap;

use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState, Textarea, TextareaState};

use super::{AppearanceDialog, ThemeEditor};
use crate::{
    shell::Hub,
    theme::{
        self, format_hex, parse_hex, ui_px, Palette, ThemeAccents, ThemeColors, ThemeDef,
        VariantMode,
    },
    ui::{self as controls, icons::icon_sized, Button},
};

impl ThemeEditor {
    fn variant_label(&self, light: bool) -> String {
        let (id, colors, mode) = if light {
            (&self.light_variant, self.light, "Light")
        } else {
            (&self.dark_variant, self.dark, "Dark")
        };
        if let (Some(theme), Some(id)) = (&self.original, id) {
            if let Some(variant) = theme.variants.iter().find(|variant| variant.id == *id) {
                return variant.label.clone();
            }
        }
        if colors.is_some() {
            mode.into()
        } else {
            format!("+ {mode}")
        }
    }

    pub(super) fn new(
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
            original: None,
            light_variant: None,
            dark_variant: None,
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
        for (key, _) in ThemeColors::fields() {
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
        for (key, _) in ThemeColors::fields() {
            let hex = format_hex(preset.get(key));
            if let Some(input) = self.hex_inputs.get(&(is_light, key)) {
                input.update(cx, |state, cx| state.set_value(hex, window, cx));
            }
        }
        self.error = None;
    }

    /// Reads all active hex input fields back into `light`/`dark`, returning any parse errors.
    pub(super) fn sync_from_inputs(&mut self, cx: &App) -> Result<(), crate::HubError> {
        let mut parse_err = None;
        for (is_light, colors_opt) in [(true, &mut self.light), (false, &mut self.dark)] {
            let Some(colors) = colors_opt else {
                continue;
            };
            for (key, label) in ThemeColors::fields() {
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
            Err(err.into())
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
        let selected = self
            .model
            .prefs
            .theme_variants
            .get(&theme.id)
            .map(String::as_str);
        let light = theme.light_variant(selected);
        let dark = theme.dark_variant(selected);
        let mut editor = ThemeEditor::new(
            theme.name.clone(),
            light.map(|(_, colors)| colors),
            dark.map(|(_, colors)| colors),
            start_light,
            window,
            cx,
        );
        editor.light_variant = light.and_then(|(variant, _)| variant.map(|v| v.id.clone()));
        editor.dark_variant = dark.and_then(|(variant, _)| variant.map(|v| v.id.clone()));
        editor.original = Some(theme);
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
        let editor = ThemeEditor::new(format!("{name} Copy"), light, dark, start_light, window, cx);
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

    pub(super) fn appearance_editor(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Option<Div> {
        let dialog = self.appearance.dialog.as_mut()?;
        let body = match dialog {
            AppearanceDialog::Editor(editor) => {
                editor.ensure_hex_inputs(window, cx);
                let _ = editor.sync_from_inputs(cx);
                let presets = collect_presets(&mut self.model.themes, self.model.prefs.accent);
                render_editor(editor, presets, p, cx)
            }
            AppearanceDialog::Import { textarea, error } => {
                render_import(textarea, error.as_deref(), p, cx)
            }
        };
        Some(body)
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
    let title = if editor.original.is_some() {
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
            Button::Quiet
                .component("editor-close", true, p)
                .w(ui_px(32.))
                .px_0()
                .accessibility_label("Close theme editor")
                .tooltip("Close (Esc)")
                .child(icon_sized("close", p.muted, 14.))
                .on_click(cx.listener(|hub, _, _, cx| {
                    hub.appearance.dialog = None;
                    cx.notify();
                })),
        );

    let mode_tabs = div()
        .flex()
        .flex_wrap()
        .items_center()
        .gap_2()
        .child(
            controls::segments(p)
                .child(
                    controls::segment("ed-tab-light", edit_light, true)
                        .gap_1p5()
                        .child(icon_sized("sun", p.text, 13.))
                        .child(editor.variant_label(true))
                        .on_click(cx.listener(|hub, _, w, cx| {
                            let (base_l, _) = hub.model.themes.base_pair(hub.model.prefs.accent);
                            if let Some(AppearanceDialog::Editor(ed)) =
                                hub.appearance.dialog.as_mut()
                            {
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
                    controls::segment("ed-tab-dark", !edit_light, true)
                        .gap_1p5()
                        .child(icon_sized("moon", p.text, 13.))
                        .child(editor.variant_label(false))
                        .on_click(cx.listener(|hub, _, w, cx| {
                            let (_, base_d) = hub.model.themes.base_pair(hub.model.prefs.accent);
                            if let Some(AppearanceDialog::Editor(ed)) =
                                hub.appearance.dialog.as_mut()
                            {
                                if ed.dark.is_none() {
                                    ed.dark = Some(base_d);
                                }
                                ed.edit_light = false;
                                ed.ensure_hex_inputs(w, cx);
                            }
                            cx.notify();
                        })),
                ),
        )
        .when(
            has_light
                && has_dark
                && editor.light_variant.is_none()
                && editor.dark_variant.is_none(),
            |el| {
                el.child(
                    Button::Quiet
                        .component("ed-remove-variant", true, p)
                        .text_color(p.danger)
                        .child(if edit_light {
                            "Remove light"
                        } else {
                            "Remove dark"
                        })
                        .on_click(cx.listener(|hub, _, _, cx| {
                            if let Some(AppearanceDialog::Editor(ed)) =
                                hub.appearance.dialog.as_mut()
                            {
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
            },
        );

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
        for (key, label) in ThemeColors::fields() {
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
                    Button::Secondary
                        .component("ed-cancel", true, p)
                        .label("Cancel")
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.appearance.dialog = None;
                            cx.notify();
                        })),
                )
                .child(
                    Button::Primary
                        .component("ed-save", true, p)
                        .label("Save theme")
                        .on_click(cx.listener(|hub, _, _, cx| {
                            let result = (|| {
                                let Some(AppearanceDialog::Editor(ed)) =
                                    hub.appearance.dialog.as_mut()
                                else {
                                    return Err("Editor closed".into());
                                };
                                ed.sync_from_inputs(cx)?;
                                let name = ed.name_input.read(cx).value().trim().to_owned();
                                let mut def = ed.original.clone().unwrap_or_else(|| ThemeDef {
                                    id: hub.model.themes.unique_id(&name),
                                    name: String::new(),
                                    builtin: false,
                                    default_light_variant: None,
                                    default_dark_variant: None,
                                    light: None,
                                    dark: None,
                                    accents: ThemeAccents::default(),
                                    variants: vec![],
                                    source_path: None,
                                });
                                def.name = name;
                                if ed.light_variant.is_none() {
                                    def.light = ed.light;
                                }
                                if ed.dark_variant.is_none() {
                                    def.dark = ed.dark;
                                }
                                for variant in &mut def.variants {
                                    for (id, colors) in
                                        [(&ed.light_variant, ed.light), (&ed.dark_variant, ed.dark)]
                                    {
                                        if id.as_ref() == Some(&variant.id) {
                                            if let Some(colors) = colors {
                                                variant.colors = colors;
                                            }
                                        }
                                    }
                                }
                                hub.model.themes.save_user_theme(def.clone())?;
                                Ok::<ThemeDef, crate::HubError>(def)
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
                                        ed.error = Some(err.to_string());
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
) -> gpui_component::button::Button {
    Button::Secondary
        .component(id, true, p)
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
                    Button::Secondary
                        .component("imp-file", true, p)
                        .label("Import TOML file…")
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
            div().text_size(ui_px(12.)).text_color(p.muted).child(
                "Choose a TOML file or paste a theme below. Missing colors inherit from Ozton.",
            ),
        )
        .child(
            div()
                .font_family(theme::mono_font())
                .child(Textarea::new(textarea).h(ui_px(146.))),
        )
        .when_some(error, |el, msg| {
            el.child(
                div()
                    .text_size(ui_px(12.))
                    .text_color(p.danger)
                    .child(msg.to_owned()),
            )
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
                    Button::Secondary
                        .component("imp-cancel", true, p)
                        .label("Cancel")
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.appearance.dialog = None;
                            cx.notify();
                        })),
                )
                .child(
                    Button::Primary
                        .component("imp-add", true, p)
                        .label("Add theme")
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
                                        *error = Some(err.to_string());
                                    }
                                }
                            }
                            cx.notify();
                        })),
                ),
        )
}
