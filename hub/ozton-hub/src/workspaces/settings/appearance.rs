//! Settings Appearance page driven by on-demand TOML theme definitions.
mod dialogs;
mod previews;

use std::collections::HashMap;

use gpui::{prelude::*, *};
use gpui_component::input::{InputState, TextareaState};
use previews::{scheme_mockup, swatch_orb, system_mockup};

use crate::{
    shell::Hub,
    theme::{
        ui_px, Accent, ColorScheme, Palette, ThemeCatalog, ThemeColors, ThemeDef, VariantMode,
        OZTON_THEME_ID,
    },
    ui::{self as controls, icons::icon_sized, Button},
};

#[derive(Default)]
pub(crate) struct AppearanceUi {
    pub(super) loading_world: Option<std::path::PathBuf>,
    pub(crate) dialog: Option<AppearanceDialog>,
}

pub(crate) enum AppearanceDialog {
    Editor(Box<ThemeEditor>),
    Import {
        textarea: Entity<TextareaState>,
        error: Option<String>,
    },
}

pub(crate) struct ThemeEditor {
    pub(crate) original: Option<ThemeDef>,
    pub(crate) light_variant: Option<String>,
    pub(crate) dark_variant: Option<String>,
    pub(crate) name_input: Entity<InputState>,
    pub(crate) light: Option<ThemeColors>,
    pub(crate) dark: Option<ThemeColors>,
    pub(crate) edit_light: bool,
    pub(crate) hex_inputs: HashMap<(bool, ColorKey), Entity<InputState>>,
    pub(crate) error: Option<String>,
}

impl Hub {
    pub(crate) fn appearance_settings_body(
        &mut self,
        p: Palette,
        compact: bool,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        if let Some(editor) = self.appearance_editor(p, window, cx) {
            return editor;
        }
        let active_scheme = self.model.prefs.scheme();
        let active_theme_id = self.model.prefs.active_theme_id().to_owned();
        let active_accent = self.model.prefs.accent;
        let selected_variants = self.model.prefs.theme_variants.clone();
        let themes_dir = ThemeCatalog::user_dir();
        let resolved_light = p.is_light;

        // Discover and reload changed `.toml` files on demand when viewing Settings.
        let themes = self.model.themes.list_all();
        let active_theme = themes
            .iter()
            .find(|t| t.id == active_theme_id)
            .or_else(|| themes.iter().find(|t| t.id == OZTON_THEME_ID))
            .cloned();
        let (base_light, base_dark) = self.model.themes.base_pair(active_accent);

        let (preview_light, preview_dark) =
            active_theme
                .as_ref()
                .map_or((base_light, base_dark), |def| {
                    let sel = selected_variants.get(&def.id).map(String::as_str);
                    let mut l = def.light_variant(sel).map(|(_, c)| c).unwrap_or(base_light);
                    let mut d = def.dark_variant(sel).map(|(_, c)| c).unwrap_or(base_dark);
                    if let Some(hex) = def.accents.color_for(true, active_accent) {
                        l.set(ColorKey::Accent, hex);
                    }
                    if let Some(hex) = def.accents.color_for(false, active_accent) {
                        d.set(ColorKey::Accent, hex);
                    }
                    (l, d)
                });

        let scheme_cards = if compact {
            controls::segments(p).children(ColorScheme::ALL.map(|(scheme, label)| {
                controls::segment(("scheme", scheme as usize), active_scheme == scheme, true)
                    .flex_1()
                    .px_0p5()
                    .child(label)
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.model.prefs.set_scheme(scheme);
                        hub.model.persist_preferences();
                        cx.notify();
                    }))
            }))
        } else {
            div()
                .flex()
                .gap_3()
                .w_full()
                .children(ColorScheme::ALL.into_iter().map(|(scheme, label)| {
                    let selected = active_scheme == scheme;
                    let preview = match scheme {
                        ColorScheme::System => system_mockup(preview_light, preview_dark),
                        ColorScheme::Light => scheme_mockup(preview_light, true),
                        ColorScheme::Dark => scheme_mockup(preview_dark, false),
                    };
                    div()
                        .id(("scheme", scheme as usize))
                        .map(|el| controls::interactive(el, p))
                        .role(Role::RadioButton)
                        .aria_label(label)
                        .aria_selected(selected)
                        .flex()
                        .flex_col()
                        .flex_1()
                        .min_w_0()
                        .p_2()
                        .gap_2()
                        .rounded_xl()
                        .bg(p.panel)
                        .border(px(if selected { 2. } else { 1. }))
                        .border_color(if selected { p.accent } else { p.border })
                        .cursor_pointer()
                        .hover(move |s| {
                            if selected {
                                s
                            } else {
                                s.border_color(p.outline)
                            }
                        })
                        .child(
                            div()
                                .h(ui_px(116.))
                                .w_full()
                                .rounded_lg()
                                .border_1()
                                .border_color(p.border)
                                .overflow_hidden()
                                .child(preview),
                        )
                        .child(
                            div()
                                .w_full()
                                .text_center()
                                .text_size(ui_px(13.))
                                .font_weight(if selected {
                                    FontWeight::SEMIBOLD
                                } else {
                                    FontWeight::MEDIUM
                                })
                                .text_color(if selected { p.text } else { p.muted })
                                .child(label),
                        )
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.prefs.set_scheme(scheme);
                            hub.model.persist_preferences();
                            cx.notify();
                        }))
                }))
        };

        let themes_dir_open = themes_dir.clone();
        let themes_header = div()
            .flex()
            .items_center()
            .justify_between()
            .flex_wrap()
            .gap_3()
            .child(
                div()
                    .text_size(ui_px(15.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_color(p.text)
                    .child("Themes"),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .flex_wrap()
                    .child(icon_btn(
                        "themes-folder",
                        "folder",
                        "Open user themes folder",
                        p,
                        cx,
                        move |hub, _, cx| {
                            if let Err(err) = std::fs::create_dir_all(&themes_dir_open) {
                                hub.model.fail(err);
                            } else {
                                cx.open_with_system(&themes_dir_open);
                            }
                        },
                    ))
                    .child(theme_action(
                        "create-theme",
                        "brush",
                        "Create theme",
                        p,
                        cx,
                        |hub, w, cx| {
                            hub.open_create_theme(w, cx);
                        },
                    ))
                    .child(theme_action(
                        "add-theme",
                        "plus",
                        "Add theme",
                        p,
                        cx,
                        |hub, w, cx| {
                            hub.open_add_theme(w, cx);
                        },
                    )),
            );

        let mut theme_grid = div().flex().flex_wrap().gap_3();
        for (idx, def) in themes.iter().enumerate() {
            let selected = active_theme.as_ref().is_some_and(|a| a.id == def.id);
            let sel_var = selected_variants.get(&def.id).map(String::as_str);
            let light_pair = def.light_variant(sel_var);
            let dark_pair = def.dark_variant(sel_var);
            let mut previews = Vec::new();
            if let Some((None, colors)) = light_pair {
                previews.push((None, "Light", VariantMode::Light, colors));
            }
            if let Some((None, colors)) = dark_pair {
                previews.push((None, "Dark", VariantMode::Dark, colors));
            }
            previews.extend(def.variants.iter().map(|variant| {
                (
                    Some(variant.id.as_str()),
                    variant.label.as_str(),
                    variant.mode,
                    variant.colors,
                )
            }));
            let orbs = div().flex().flex_wrap().justify_center().gap_4().children(
                previews.into_iter().enumerate().map(
                    |(index, (variant, label, mode, mut colors))| {
                        let light = mode == VariantMode::Light;
                        if let Some(accent) = def.accents.color_for(light, active_accent) {
                            colors.set(ColorKey::Accent, accent);
                        }
                        let resolved = if light { light_pair } else { dark_pair };
                        let chosen = resolved.and_then(|(meta, _)| meta.map(|v| v.id.as_str()));
                        let showing = selected && resolved_light == light && chosen == variant;
                        let theme = def.id.clone();
                        let variant = variant.map(str::to_owned);
                        div()
                            .id(("theme-preview", index))
                            .cursor_pointer()
                            .child(swatch_orb(
                                colors,
                                light,
                                showing,
                                Some(if light { "sun" } else { "moon" }),
                                Some((label, None)),
                                p,
                            ))
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                cx.stop_propagation();
                                hub.model.prefs.set_active_theme(theme.clone());
                                if let Some(variant) = &variant {
                                    hub.model.prefs.set_variant(&theme, variant.clone());
                                }
                                hub.model.prefs.set_scheme(if light {
                                    ColorScheme::Light
                                } else {
                                    ColorScheme::Dark
                                });
                                hub.model.persist_preferences();
                                cx.notify();
                            }))
                    },
                ),
            );

            let for_dup = def.clone();
            let dup_light = light_pair.map(|(_, c)| c);
            let dup_dark = dark_pair.map(|(_, c)| c);
            let mut actions = vec![icon_btn(
                ("dup", idx),
                "copy",
                "Duplicate theme",
                p,
                cx,
                move |hub, w, cx| {
                    hub.open_duplicate_theme(for_dup.name.clone(), dup_light, dup_dark, w, cx);
                },
            )];
            if !def.builtin {
                let for_edit = def.clone();
                let for_export = def.clone();
                let id_delete = def.id.clone();
                let name_delete = def.name.clone();
                actions.push(icon_btn(
                    ("edit", idx),
                    "edit",
                    "Edit theme",
                    p,
                    cx,
                    move |hub, w, cx| {
                        hub.open_edit_theme(for_edit.clone(), w, cx);
                    },
                ));
                actions.push(icon_btn(
                    ("exp", idx),
                    "export",
                    "Export theme TOML",
                    p,
                    cx,
                    move |hub, _, cx| {
                        export_theme_toml(hub, &for_export, cx);
                    },
                ));
                actions.push(icon_btn(
                    ("del", idx),
                    "trash",
                    "Delete theme",
                    p,
                    cx,
                    move |hub, _, _| match hub.model.themes.delete_user_theme(&id_delete) {
                        Ok(()) => {
                            if hub.model.prefs.active_theme_id() == id_delete {
                                hub.model.prefs.set_active_theme(OZTON_THEME_ID);
                                hub.model.persist_preferences();
                            }
                            hub.model.succeed(format!("Removed theme “{name_delete}”"));
                        }
                        Err(err) => hub.model.fail(err),
                    },
                ));
            }

            theme_grid = theme_grid.child(theme_card(idx, def, selected, orbs, actions, p, cx));
        }

        let accent_card =
            active_theme
                .as_ref()
                .filter(|def| !def.accents.light.is_empty() || !def.accents.dark.is_empty())
                .map(|def| {
                    let accents = def.accents.clone();
                    let theme_name = def.name.clone();
                    div()
                        .flex()
                        .flex_col()
                        .gap_2()
                        .p_3()
                        .rounded_xl()
                        .bg(p.panel)
                        .border_1()
                        .border_color(p.border)
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .justify_between()
                                .child(
                                    div()
                                        .text_size(ui_px(13.))
                                        .font_weight(FontWeight::SEMIBOLD)
                                        .text_color(p.text)
                                        .child(format!("{theme_name} accent")),
                                )
                                .child(
                                    div()
                                        .text_size(ui_px(11.))
                                        .text_color(p.dim)
                                        .child("Defined in the active theme TOML"),
                                ),
                        )
                        .child(div().flex().flex_wrap().gap_2().children(
                            Accent::ALL.into_iter().map(|(accent, label)| {
                                let selected = active_accent == accent;
                                let dot = accents
                                    .color_for(p.is_light, accent)
                                    .map(rgb)
                                    .unwrap_or(p.accent);
                                div()
                                    .id(("accent", accent as usize))
                                    .flex()
                                    .items_center()
                                    .gap_2()
                                    .px_3()
                                    .py_1p5()
                                    .rounded_md()
                                    .bg(if selected { p.raised } else { p.bg })
                                    .border_1()
                                    .border_color(if selected { p.accent } else { p.border })
                                    .cursor_pointer()
                                    .hover(move |s| s.border_color(p.outline))
                                    .child(div().size(ui_px(10.)).rounded_full().bg(dot))
                                    .child(
                                        div()
                                            .text_size(ui_px(12.))
                                            .font_weight(if selected {
                                                FontWeight::SEMIBOLD
                                            } else {
                                                FontWeight::NORMAL
                                            })
                                            .text_color(p.text)
                                            .child(label),
                                    )
                                    .on_click(cx.listener(move |hub, _, _, cx| {
                                        hub.model.prefs.accent = accent;
                                        hub.model.persist_preferences();
                                        cx.notify();
                                    }))
                            }),
                        ))
                });

        let hi = self.settings.highlighted_id;
        let themes_folder_section = super::primitives::section_block(
            "Custom themes storage",
            Some("Drop `.toml` theme files here to load them automatically."),
            vec![super::primitives::path_row(
                "path-themes",
                "User themes folder",
                themes_dir.clone(),
                themes_dir,
                hi == Some("storage-themes"),
                p,
                cx,
            )],
            p,
        );

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_6()
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_2p5()
                    .child(
                        div()
                            .px_1()
                            .text_size(ui_px(15.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.text)
                            .child("Color scheme"),
                    )
                    .child(scheme_cards),
            )
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_3()
                    .child(themes_header)
                    .child(theme_grid),
            )
            .children(accent_card)
            .child(self.world_settings(p, cx))
            .child(themes_folder_section)
    }
}

fn export_theme_toml(hub: &mut Hub, theme: &ThemeDef, cx: &gpui::App) {
    let toml_text = match theme.to_toml() {
        Ok(text) => text,
        Err(err) => {
            hub.model.fail(err);
            return;
        }
    };
    let filename = format!("{}.toml", theme.id);
    if let Some(path) = rfd::FileDialog::new()
        .set_file_name(&filename)
        .add_filter("Ozton theme TOML", &["toml"])
        .save_file()
    {
        match std::fs::write(&path, &toml_text) {
            Ok(()) => hub
                .model
                .succeed(format!("Exported theme to {}", path.display())),
            Err(err) => hub.model.fail(format!("Export failed: {err}")),
        }
    } else {
        crate::clipboard::set_text(cx, &toml_text);
        hub.model.succeed("Theme TOML copied to clipboard");
    }
}

fn theme_card(
    idx: usize,
    def: &ThemeDef,
    selected: bool,
    orbs: Div,
    actions: Vec<gpui_component::button::Button>,
    p: Palette,
    cx: &Context<Hub>,
) -> Stateful<Div> {
    let theme_id = def.id.clone();
    let name = def.name.clone();
    div()
        .id(("theme-card", idx))
        .flex()
        .flex_col()
        .justify_between()
        .w(ui_px(310.))
        .max_w_full()
        .min_h(ui_px(126.))
        .p_4()
        .gap_3()
        .rounded_xl()
        .bg(p.panel)
        .border(px(if selected { 2. } else { 1. }))
        .border_color(if selected { p.accent } else { p.border })
        .cursor_pointer()
        .hover(move |s| {
            if selected {
                s
            } else {
                s.border_color(p.outline)
            }
        })
        .child(
            div()
                .flex()
                .items_center()
                .justify_center()
                .flex_1()
                .child(orbs),
        )
        .child(
            div()
                .flex()
                .items_center()
                .justify_between()
                .gap_2()
                .child(
                    div()
                        .min_w_0()
                        .truncate()
                        .text_size(ui_px(13.))
                        .font_weight(if selected {
                            FontWeight::SEMIBOLD
                        } else {
                            FontWeight::MEDIUM
                        })
                        .text_color(p.text)
                        .child(name),
                )
                .child(div().flex().items_center().gap_1().children(actions)),
        )
        .on_click(cx.listener(move |hub, _, _, cx| {
            hub.model.prefs.set_active_theme(theme_id.clone());
            hub.model.persist_preferences();
            cx.notify();
        }))
}

fn icon_btn(
    id: impl Into<ElementId>,
    glyph: &'static str,
    tip: &'static str,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> gpui_component::button::Button {
    Button::Quiet
        .component(id, true, p)
        .min_h(ui_px(28.))
        .w(ui_px(28.))
        .px_0()
        .accessibility_label(tip)
        .tooltip(tip)
        .child(icon_sized(glyph, p.dim, 13.))
        .on_click(cx.listener(move |hub, _, w, cx| {
            cx.stop_propagation();
            on_click(hub, w, cx);
            cx.notify();
        }))
}

fn theme_action(
    id: impl Into<ElementId>,
    glyph: &'static str,
    label: &'static str,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> gpui_component::button::Button {
    Button::Secondary
        .component(id, true, p)
        .child(icon_sized(glyph, p.muted, 13.))
        .child(label)
        .on_click(cx.listener(move |hub, _, w, cx| {
            on_click(hub, w, cx);
            cx.notify();
        }))
}

use crate::theme::colors::ColorKey;
