//! Global `Ctrl+K` / `Cmd+K` Command Palette Modal for Hainbuch CAD.
//!
//! Provides instant fuzzy & DE/EN synonym search across the unified [`COMMAND_CATALOG`],
//! keyboard navigation (`Up` / `Down` / `Enter` / `Escape`), favorite pinning (`*`),
//! recently used history, and context-sensitive enabling.

use crate::ui::command_registry::{search_commands, CommandTarget, COMMAND_CATALOG};
use crate::ui::icons::draw_inline_icon;
use crate::ui::ribbon::RibbonContext;
use crate::ui::theme::active_theme_tokens;
use crate::ui::{tr, UiLanguage};
use egui::{CornerRadius, Frame, Margin, RichText, Stroke};

/// Persistent UI state for the global `Ctrl+K` Command Palette.
#[derive(Debug, Clone, Default)]
pub struct CommandPaletteState {
    pub open: bool,
    pub query: String,
    pub selected_idx: usize,
    pub favorites: Vec<String>,
    pub recent_ids: Vec<String>,
    just_opened: bool,
}

impl CommandPaletteState {
    pub fn open_palette(&mut self) {
        self.open = true;
        self.query.clear();
        self.selected_idx = 0;
        self.just_opened = true;
    }

    pub fn close_palette(&mut self) {
        self.open = false;
        self.just_opened = false;
    }

    pub fn toggle(&mut self) {
        if self.open {
            self.close_palette();
        } else {
            self.open_palette();
        }
    }

    pub fn toggle_favorite(&mut self, id: &str) {
        if let Some(pos) = self.favorites.iter().position(|f| f == id) {
            self.favorites.remove(pos);
        } else {
            self.favorites.push(id.to_string());
        }
    }

    pub fn record_recent(&mut self, id: &str) {
        self.recent_ids.retain(|r| r != id);
        self.recent_ids.insert(0, id.to_string());
        if self.recent_ids.len() > 10 {
            self.recent_ids.truncate(10);
        }
    }
}

/// Renders the global `Ctrl+K` Command Palette when open and returns an executed [`CommandTarget`].
pub fn draw_command_palette(
    ctx: &egui::Context,
    state: &mut CommandPaletteState,
    ribbon_ctx: &RibbonContext,
    lang: UiLanguage,
) -> Option<CommandTarget> {
    if !state.open {
        return None;
    }

    let tk = active_theme_tokens();
    let results = search_commands(
        &state.query,
        lang,
        ribbon_ctx,
        &state.favorites,
        &state.recent_ids,
    );
    if !results.is_empty() {
        state.selected_idx = state.selected_idx.min(results.len() - 1);
    } else {
        state.selected_idx = 0;
    }

    let mut execute_cmd_id: Option<&'static str> = None;
    let mut close_now = false;

    let (esc_pressed, down_pressed, up_pressed, enter_pressed) = ctx.input(|i| {
        (
            i.key_pressed(egui::Key::Escape),
            i.key_pressed(egui::Key::ArrowDown),
            i.key_pressed(egui::Key::ArrowUp),
            i.key_pressed(egui::Key::Enter),
        )
    });
    if esc_pressed {
        state.close_palette();
        return None;
    }
    let mut keyboard_navigated = false;
    if down_pressed && !results.is_empty() {
        state.selected_idx = (state.selected_idx + 1) % results.len();
        keyboard_navigated = true;
    }
    if up_pressed && !results.is_empty() {
        state.selected_idx = if state.selected_idx == 0 {
            results.len() - 1
        } else {
            state.selected_idx - 1
        };
        keyboard_navigated = true;
    }
    let pointer_moved = ctx.input(|i| i.pointer.delta().length_sq() > 0.01);
    if enter_pressed {
        if let Some(rc) = results.get(state.selected_idx) {
            if rc.enabled {
                execute_cmd_id = Some(COMMAND_CATALOG[rc.index].id);
                close_now = true;
            }
        }
    }

    let mut fav_toggle_id: Option<&'static str> = None;

    egui::Window::new("command_palette_window")
        .title_bar(false)
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_TOP, [0.0, 72.0])
        .default_width(520.0)
        .min_width(520.0)
        .max_width(520.0)
        .frame(
            Frame::window(&ctx.global_style())
                .fill(tk.surface_bg)
                .stroke(Stroke::new(1.5_f32, tk.accent_primary))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(10)),
        )
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new("Ctrl+K").strong().monospace(),
                );
                let hint = tr(
                    lang,
                    "Befehl, Feature, Ansicht oder Theme suchen (z.B. Verrundung, FEM, Dunkel)...",
                    "Search command, feature, view, or theme (e.g. Fillet, FEM, Dark)...",
                );
                let resp = ui.add_sized(
                    [ui.available_width() - 32.0, 26.0],
                    egui::TextEdit::singleline(&mut state.query).hint_text(hint),
                );
                if state.just_opened {
                    resp.request_focus();
                    state.just_opened = false;
                }
                if resp.changed() {
                    state.selected_idx = 0;
                }
                if ui.small_button("X").clicked() {
                    close_now = true;
                }
            });

            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!(
                        "{} {}  |  Up/Down  Enter  Esc",
                        results.len(),
                        tr(lang, "Befehle", "commands")
                    ))
                    .small()
                    .color(tk.text_muted),
                );
            });
            ui.separator();

            if results.is_empty() {
                ui.add_space(8.0);
                ui.centered_and_justified(|ui| {
                    ui.label(
                        RichText::new(tr(
                            lang,
                            "Kein passender CAD-Befehl gefunden.",
                            "No matching CAD command found.",
                        ))
                        .color(tk.text_muted),
                    );
                });
                ui.add_space(8.0);
            } else {
                egui::ScrollArea::vertical()
                    .max_height(340.0)
                    .show(ui, |ui| {
                        for (row_idx, rc) in results.iter().enumerate() {
                            let entry = &COMMAND_CATALOG[rc.index];
                            let is_sel = row_idx == state.selected_idx;
                            let row_bg = if is_sel {
                                tk.hover_bg
                            } else {
                                egui::Color32::TRANSPARENT
                            };
                            let row_stroke = if is_sel {
                                Stroke::new(1.0_f32, tk.accent_info)
                            } else {
                                Stroke::NONE
                            };

                            let frame_resp = Frame::new()
                                .fill(row_bg)
                                .stroke(row_stroke)
                                .corner_radius(CornerRadius::same(4))
                                .inner_margin(Margin::symmetric(6, 4))
                                .show(ui, |ui| {
                                    ui.horizontal(|ui| {
                                        let star_txt = if rc.is_favorite { "[*]" } else { "[ ]" };
                                        let star_col = if rc.is_favorite {
                                            tk.accent_warning
                                        } else {
                                            tk.text_muted
                                        };
                                        if ui
                                            .add(
                                                egui::Button::new(
                                                    RichText::new(star_txt)
                                                        .small()
                                                        .monospace()
                                                        .color(star_col),
                                                )
                                                .frame(false),
                                            )
                                            .on_hover_text(tr(
                                                lang,
                                                "Als Favorit anheften",
                                                "Pin favorite",
                                            ))
                                            .clicked()
                                        {
                                            fav_toggle_id = Some(entry.id);
                                        }

                                        draw_inline_icon(ui, entry.icon, 15.0, None);
                                        let lbl_col = if rc.enabled {
                                            tk.text_primary
                                        } else {
                                            tk.text_muted
                                        };
                                        let mut lbl =
                                            RichText::new(entry.label(lang)).color(lbl_col);
                                        if is_sel {
                                            lbl = lbl.strong();
                                        }
                                        let click_resp = ui.add_enabled(
                                            rc.enabled,
                                            egui::Button::new(lbl).frame(false),
                                        );
                                        if let Some(reason) =
                                            entry.disabled_reason(ribbon_ctx, lang)
                                        {
                                            let _ =
                                                click_resp.clone().on_disabled_hover_text(reason);
                                        }
                                        if click_resp.clicked() {
                                            execute_cmd_id = Some(entry.id);
                                            close_now = true;
                                        }

                                        ui.with_layout(
                                            egui::Layout::right_to_left(egui::Align::Center),
                                            |ui| {
                                                if let Some(sc) = entry.shortcut {
                                                    ui.label(
                                                        RichText::new(sc)
                                                            .small()
                                                            .monospace()
                                                            .color(tk.accent_info),
                                                    );
                                                }
                                                let cat_tag = if rc.is_recent {
                                                    format!(
                                                        "{} · {}",
                                                        tr(lang, "Zuletzt", "Recent"),
                                                        entry.category.label(lang)
                                                    )
                                                } else {
                                                    entry.category.label(lang).to_string()
                                                };
                                                ui.label(
                                                    RichText::new(cat_tag)
                                                        .small()
                                                        .color(tk.text_muted),
                                                );
                                            },
                                        );
                                    });
                                })
                                .response;
                            if keyboard_navigated && is_sel {
                                frame_resp.scroll_to_me(None);
                            }
                            if pointer_moved && frame_resp.hovered() {
                                state.selected_idx = row_idx;
                            }
                        }
                    });
            }
        });

    if let Some(fid) = fav_toggle_id {
        state.toggle_favorite(fid);
    }
    if close_now {
        state.close_palette();
    }
    if let Some(exec_id) = execute_cmd_id {
        state.record_recent(exec_id);
        return COMMAND_CATALOG
            .iter()
            .find(|e| e.id == exec_id)
            .map(|e| (e.build_target)());
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn palette_state_tracks_favorites_and_bounded_recency_history() {
        let mut st = CommandPaletteState::default();
        st.open_palette();
        assert!(st.open);
        st.toggle_favorite("feature.fillet");
        assert!(st.favorites.iter().any(|f| f == "feature.fillet"));
        st.toggle_favorite("feature.fillet");
        assert!(st.favorites.is_empty());

        for i in 0..14 {
            st.record_recent(&format!("cmd.{i}"));
        }
        assert_eq!(st.recent_ids.len(), 10);
        assert_eq!(st.recent_ids[0], "cmd.13");
        st.record_recent("cmd.10");
        assert_eq!(st.recent_ids[0], "cmd.10");
        assert_eq!(st.recent_ids.len(), 10);
    }
}
