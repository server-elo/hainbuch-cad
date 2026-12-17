//! SOLIDWORKS-Style Collapsible Right-Edge Task Pane:
//! - Permanent 28px right-edge vertical icon/label rail (`Lib`, `Dat`, `Opt`)
//! - Collapsible docked 265px drawer with 3 tabs:
//!   1. Design Library (DIN/ISO standard features from `hainbuch_core::library::builtin_library`)
//!   2. Datei-Explorer (local CAD file browser for `.hcpart`/`.hcad`/`.hcproj`/`.step`/`.stp`/`.iges`)
//!   3. Erscheinungsbilder (8 industrial PBR appearance presets with 1-click apply)

#![allow(dead_code)]

use crate::ui::theme::{
    CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED, SW_BORDER, SW_PANEL_BG,
    SW_SURFACE_WHITE, SW_TAB_ACTIVE_BG,
};
use crate::ui::{PanelVisibility, TaskPaneTab};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Sense, Stroke, Vec2};
use hainbuch_core::library::{builtin_library, DesignLibraryItem};
use hainbuch_core::MaterialKind;
use std::path::PathBuf;

/// Industrial PBR surface appearance preset for the SOLIDWORKS Appearances tab.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AppearancePreset {
    pub name: &'static str,
    pub rgb: [f32; 3],
    pub metallic: f32,
    pub roughness: f32,
    pub material_hint: Option<MaterialKind>,
}

/// Built-in 8 industrial appearance presets (HAINBUCH & SOLIDWORKS workshop palette).
pub const APPEARANCE_PRESETS: [AppearancePreset; 8] = [
    AppearancePreset {
        name: "Stahl blank",
        rgb: [0.72, 0.74, 0.77],
        metallic: 0.90,
        roughness: 0.25,
        material_hint: Some(MaterialKind::AlloySteel42CrMo4),
    },
    AppearancePreset {
        name: "Edelstahl gebuerstet",
        rgb: [0.78, 0.80, 0.82],
        metallic: 0.92,
        roughness: 0.34,
        material_hint: Some(MaterialKind::Stainless304),
    },
    AppearancePreset {
        name: "Aluminium eloxiert",
        rgb: [0.82, 0.85, 0.89],
        metallic: 0.85,
        roughness: 0.28,
        material_hint: Some(MaterialKind::Aluminum6061),
    },
    AppearancePreset {
        name: "Messing poliert",
        rgb: [0.85, 0.70, 0.30],
        metallic: 0.94,
        roughness: 0.18,
        material_hint: Some(MaterialKind::BrassCuZn39Pb3),
    },
    AppearancePreset {
        name: "Titan matt",
        rgb: [0.58, 0.57, 0.55],
        metallic: 0.82,
        roughness: 0.45,
        material_hint: Some(MaterialKind::TitaniumTi6Al4V),
    },
    AppearancePreset {
        name: "Gusseisen dunkel",
        rgb: [0.32, 0.34, 0.37],
        metallic: 0.65,
        roughness: 0.62,
        material_hint: Some(MaterialKind::AlloySteel42CrMo4),
    },
    AppearancePreset {
        name: "Kunststoff Anthrazit",
        rgb: [0.22, 0.24, 0.27],
        metallic: 0.05,
        roughness: 0.55,
        material_hint: Some(MaterialKind::PomDelrin),
    },
    AppearancePreset {
        name: "HAINBUCH Signalrot",
        rgb: [0.82, 0.07, 0.10],
        metallic: 0.18,
        roughness: 0.32,
        material_hint: None,
    },
];

/// Returns all built-in industrial appearance presets.
pub fn builtin_appearances() -> &'static [AppearancePreset] {
    &APPEARANCE_PRESETS
}

/// Entry displayed inside the Task Pane File Explorer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TaskFileEntry {
    pub name: String,
    pub path: PathBuf,
    pub is_dir: bool,
    pub extension: String,
}

/// Persistent UI state for the collapsible right-edge Task Pane.
#[derive(Debug, Clone)]
pub struct TaskPaneState {
    pub current_dir: PathBuf,
    pub dir_entries: Vec<TaskFileEntry>,
    pub dir_loaded: bool,
    pub library_filter: String,
    pub active_appearance: usize,
}

impl Default for TaskPaneState {
    fn default() -> Self {
        let current_dir = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
        Self {
            current_dir,
            dir_entries: Vec::new(),
            dir_loaded: false,
            library_filter: String::new(),
            active_appearance: 0,
        }
    }
}

/// Supported CAD file extensions shown in the Task Pane File Explorer.
pub const CAD_FILE_EXTENSIONS: [&str; 10] = [
    "hcpart", "hcad", "hcproj", "step", "stp", "iges", "igs", "brep", "brp", "stl",
];

/// Returns `true` when `ext` (case-insensitive, without leading dot) is a supported CAD file type.
pub fn is_supported_cad_extension(ext: &str) -> bool {
    let lower = ext.to_ascii_lowercase();
    CAD_FILE_EXTENSIONS.iter().any(|&e| e == lower)
}

impl TaskPaneState {
    /// Reloads directory entries for `self.current_dir`, keeping visible folders and CAD files.
    pub fn refresh_dir(&mut self) {
        self.dir_entries.clear();
        if let Ok(rd) = std::fs::read_dir(&self.current_dir) {
            for entry in rd.flatten() {
                let path = entry.path();
                let name = entry.file_name().to_string_lossy().to_string();
                if name.starts_with('.') {
                    continue;
                }
                let is_dir = path.is_dir();
                let extension = path
                    .extension()
                    .and_then(|e| e.to_str())
                    .map(|e| e.to_ascii_lowercase())
                    .unwrap_or_default();
                if is_dir || is_supported_cad_extension(&extension) {
                    self.dir_entries.push(TaskFileEntry {
                        name,
                        path,
                        is_dir,
                        extension,
                    });
                }
            }
        }
        self.dir_entries.sort_by(|a, b| {
            b.is_dir
                .cmp(&a.is_dir)
                .then_with(|| a.name.to_ascii_lowercase().cmp(&b.name.to_ascii_lowercase()))
        });
        self.dir_loaded = true;
    }

    /// Navigates to the parent directory (if available) and reloads entries.
    pub fn navigate_up(&mut self) -> bool {
        if let Some(parent) = self.current_dir.parent().map(|p| p.to_path_buf()) {
            self.current_dir = parent;
            self.refresh_dir();
            true
        } else {
            false
        }
    }

    /// Navigates into `dir` and reloads entries.
    pub fn navigate_to(&mut self, dir: PathBuf) {
        self.current_dir = dir;
        self.refresh_dir();
    }

    /// Returns built-in Design Library items matching `self.library_filter` (case-insensitive).
    pub fn filtered_library_items(&self) -> Vec<DesignLibraryItem> {
        let q = self.library_filter.trim().to_ascii_lowercase();
        let all = builtin_library();
        if q.is_empty() {
            return all;
        }
        all.into_iter()
            .filter(|it| {
                it.name_de.to_ascii_lowercase().contains(&q)
                    || it.category.to_ascii_lowercase().contains(&q)
                    || it.standard.to_ascii_lowercase().contains(&q)
                    || it.description_de.to_ascii_lowercase().contains(&q)
                    || it.id.to_ascii_lowercase().contains(&q)
            })
            .collect()
    }
}

/// Actions emitted by the right-edge Task Pane.
#[derive(Debug, Clone, PartialEq)]
pub enum TaskPaneAction {
    None,
    InsertLibraryItem(String),
    OpenPartFile(PathBuf),
    ImportStepFile(PathBuf),
    ApplyAppearance(AppearancePreset),
    Toast(String),
}

/// Compact ASCII rail label for each Task Pane tab.
pub fn task_tab_rail_label(tab: TaskPaneTab) -> &'static str {
    match tab {
        TaskPaneTab::DesignLibrary => "Lib",
        TaskPaneTab::FileExplorer => "Dat",
        TaskPaneTab::Appearances => "Opt",
    }
}

/// Full German drawer title for each Task Pane tab (strictly ASCII/Latin-1).
pub fn task_tab_title_de(tab: TaskPaneTab) -> &'static str {
    match tab {
        TaskPaneTab::DesignLibrary => "Design Library",
        TaskPaneTab::FileExplorer => "Datei-Explorer",
        TaskPaneTab::Appearances => "Erscheinungsbilder",
    }
}

/// Renders the permanent 28px right-edge SOLIDWORKS Task Pane icon rail and, when expanded,
/// the docked 265px Task Pane drawer.
pub fn draw_task_pane(
    ctx: &egui::Context,
    panels: &mut PanelVisibility,
    state: &mut TaskPaneState,
) -> TaskPaneAction {
    let mut action = TaskPaneAction::None;

    // 1. Permanent 28px Right-Edge Vertical Icon/Label Rail (`Lib`, `Dat`, `Opt`)
    let rail_frame = Frame::NONE
        .fill(SW_PANEL_BG)
        .stroke(Stroke::new(1.0_f32, SW_BORDER))
        .inner_margin(Margin::symmetric(2, 6));

    egui::SidePanel::right("sw_task_pane_rail")
        .resizable(false)
        .exact_width(28.0)
        .frame(rail_frame)
        .show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                for (tab, tip) in [
                    (
                        TaskPaneTab::DesignLibrary,
                        "Design Library (DIN/ISO Norm-Bausteine)",
                    ),
                    (
                        TaskPaneTab::FileExplorer,
                        "Datei-Explorer (.hcad / .hcproj / .step / .iges / .brep / .stl)",
                    ),
                    (
                        TaskPaneTab::Appearances,
                        "Erscheinungsbilder (PBR Oberflaechen)",
                    ),
                ] {
                    let is_active = panels.show_task_pane && panels.active_task_tab == tab;
                    let txt = RichText::new(task_tab_rail_label(tab))
                        .size(10.0)
                        .strong()
                        .color(if is_active { HAINBUCH_RED } else { CAD_NAVY });
                    let btn = egui::Button::new(txt)
                        .min_size(Vec2::new(22.0, 28.0))
                        .fill(if is_active {
                            SW_TAB_ACTIVE_BG
                        } else {
                            Color32::TRANSPARENT
                        })
                        .stroke(if is_active {
                            Stroke::new(1.0_f32, SW_BORDER)
                        } else {
                            Stroke::NONE
                        })
                        .corner_radius(CornerRadius::same(3));
                    let resp = ui.add(btn).on_hover_text(tip);
                    if is_active {
                        let r = resp.rect;
                        ui.painter().line_segment(
                            [
                                egui::pos2(r.right() - 1.0, r.top() + 2.0),
                                egui::pos2(r.right() - 1.0, r.bottom() - 2.0),
                            ],
                            Stroke::new(2.0_f32, HAINBUCH_RED),
                        );
                    }
                    if resp.clicked() {
                        panels.toggle_task_pane(tab);
                    }
                    ui.add_space(4.0);
                }
            });
        });

    if !panels.show_task_pane {
        return action;
    }

    // 2. Collapsible Docked 265px Task Pane Drawer
    let drawer_frame = Frame::NONE
        .fill(SW_PANEL_BG)
        .stroke(Stroke::new(1.0_f32, SW_BORDER))
        .inner_margin(Margin::symmetric(8, 6));

    egui::SidePanel::right("sw_task_pane_drawer")
        .resizable(true)
        .default_width(265.0)
        .min_width(225.0)
        .max_width(380.0)
        .frame(drawer_frame)
        .show(ctx, |ui| {
            // Drawer title bar + close button
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(task_tab_title_de(panels.active_task_tab))
                        .size(13.5)
                        .strong()
                        .color(CAD_NAVY),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .small_button(">>")
                        .on_hover_text("Task Pane einklappen")
                        .clicked()
                    {
                        panels.show_task_pane = false;
                    }
                });
            });
            ui.separator();

            match panels.active_task_tab {
                TaskPaneTab::DesignLibrary => {
                    action = draw_design_library_tab(ui, state);
                }
                TaskPaneTab::FileExplorer => {
                    action = draw_file_explorer_tab(ui, state);
                }
                TaskPaneTab::Appearances => {
                    action = draw_appearances_tab(ui, state);
                }
            }
        });

    action
}

fn draw_design_library_tab(ui: &mut egui::Ui, state: &mut TaskPaneState) -> TaskPaneAction {
    let mut action = TaskPaneAction::None;

    ui.horizontal(|ui| {
        ui.label(RichText::new("Suche:").small().color(CAD_MUTED));
        ui.add(
            egui::TextEdit::singleline(&mut state.library_filter)
                .desired_width(155.0)
                .hint_text("DIN / ISO / Nut / M8..."),
        );
        if !state.library_filter.is_empty()
            && ui
                .small_button("X")
                .on_hover_text("Suchfilter leeren")
                .clicked()
        {
            state.library_filter.clear();
        }
    });
    ui.add_space(4.0);

    let items = state.filtered_library_items();
    if items.is_empty() {
        ui.label(
            RichText::new("Keine Norm-Bausteine fuer diesen Suchbegriff gefunden.")
                .small()
                .color(CAD_MUTED),
        );
        return action;
    }

    // Group items by category in deterministic order of first appearance
    let mut categories: Vec<String> = Vec::new();
    for it in &items {
        if !categories.contains(&it.category) {
            categories.push(it.category.clone());
        }
    }

    egui::ScrollArea::vertical()
        .id_salt("sw_task_design_library_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            for cat in &categories {
                egui::CollapsingHeader::new(
                    RichText::new(format!("[K] {cat}"))
                        .strong()
                        .color(CAD_NAVY),
                )
                .default_open(true)
                .show(ui, |ui| {
                    for it in items.iter().filter(|x| &x.category == cat) {
                        Frame::NONE
                            .fill(SW_SURFACE_WHITE)
                            .stroke(Stroke::new(1.0_f32, SW_BORDER))
                            .corner_radius(CornerRadius::same(3))
                            .inner_margin(Margin::symmetric(6, 4))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.label(
                                        RichText::new(&it.name_de)
                                            .small()
                                            .strong()
                                            .color(CAD_NAVY),
                                    );
                                });
                                ui.label(
                                    RichText::new(format!("Norm: {}", it.standard))
                                        .small()
                                        .color(CAD_BLUE),
                                );
                                ui.label(
                                    RichText::new(&it.description_de)
                                        .small()
                                        .color(CAD_MUTED),
                                );
                                ui.horizontal(|ui| {
                                    if ui
                                        .small_button(
                                            RichText::new("+ Einfuegen")
                                                .strong()
                                                .color(CAD_GREEN),
                                        )
                                        .on_hover_text(format!(
                                            "{} in das aktuelle Bauteil einfuegen",
                                            it.name_de
                                        ))
                                        .clicked()
                                    {
                                        action = TaskPaneAction::InsertLibraryItem(it.id.clone());
                                    }
                                });
                            });
                        ui.add_space(3.0);
                    }
                });
            }
        });

    action
}

fn draw_file_explorer_tab(ui: &mut egui::Ui, state: &mut TaskPaneState) -> TaskPaneAction {
    let mut action = TaskPaneAction::None;

    if !state.dir_loaded {
        state.refresh_dir();
    }

    // Breadcrumb + navigation buttons
    let full_path = state.current_dir.display().to_string();
    let short_path = if full_path.len() > 34 {
        format!("...{}", &full_path[full_path.len() - 31..])
    } else {
        full_path.clone()
    };

    ui.horizontal(|ui| {
        if ui
            .small_button("..")
            .on_hover_text("Eine Ordnerebene nach oben")
            .clicked()
        {
            state.navigate_up();
        }
        if ui
            .small_button("Aktual.")
            .on_hover_text("Verzeichnis neu einlesen")
            .clicked()
        {
            state.refresh_dir();
        }
        ui.label(RichText::new(short_path).small().color(CAD_NAVY))
            .on_hover_text(full_path);
    });
    ui.label(
        RichText::new("Filter: .hcpart .hcad .hcproj .step .iges .brep .stl")
            .small()
            .color(CAD_MUTED),
    );
    ui.separator();

    let mut nav_target: Option<PathBuf> = None;

    egui::ScrollArea::vertical()
        .id_salt("sw_task_file_explorer_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            if state.dir_entries.is_empty() {
                ui.label(
                    RichText::new("(Keine Unterordner oder CAD-Dateien in diesem Verzeichnis)")
                        .small()
                        .color(CAD_MUTED),
                );
                return;
            }
            for entry in &state.dir_entries {
                if entry.is_dir {
                    let resp = ui
                        .selectable_label(
                            false,
                            RichText::new(format!("[Ordner] {}", entry.name))
                                .small()
                                .strong()
                                .color(CAD_NAVY),
                        )
                        .on_hover_text(format!("Ordner oeffnen: {}", entry.path.display()));
                    if resp.clicked() {
                        nav_target = Some(entry.path.clone());
                    }
                } else {
                    let is_step_like = matches!(
                        entry.extension.as_str(),
                        "step" | "stp" | "iges" | "igs" | "brep" | "brp" | "stl"
                    );
                    let badge = match entry.extension.as_str() {
                        "hcproj" => "[PROJ]",
                        "step" | "stp" => "[STEP]",
                        "iges" | "igs" => "[IGES]",
                        "brep" | "brp" => "[BREP]",
                        "stl" => "[STL]",
                        _ => "[CAD]",
                    };
                    let col = if is_step_like { CAD_BLUE } else { HAINBUCH_RED };
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(badge).small().strong().color(col));
                        let resp = ui
                            .selectable_label(false, RichText::new(&entry.name).small().color(CAD_NAVY))
                            .on_hover_text(format!(
                                "{}\nKlicken zum {}",
                                entry.path.display(),
                                if is_step_like { "Importieren" } else { "Oeffnen" }
                            ));
                        if resp.clicked() {
                            action = if is_step_like {
                                TaskPaneAction::ImportStepFile(entry.path.clone())
                            } else {
                                TaskPaneAction::OpenPartFile(entry.path.clone())
                            };
                        }
                    });
                }
            }
        });

    if let Some(dir) = nav_target {
        state.navigate_to(dir);
    }

    action
}

fn draw_appearances_tab(ui: &mut egui::Ui, state: &mut TaskPaneState) -> TaskPaneAction {
    let mut action = TaskPaneAction::None;

    ui.label(
        RichText::new("PBR-Oberflaechen (1-Klick Zuweisung):")
            .small()
            .color(CAD_MUTED),
    );
    ui.add_space(4.0);

    egui::ScrollArea::vertical()
        .id_salt("sw_task_appearances_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            let presets = builtin_appearances();
            egui::Grid::new("sw_appearances_swatch_grid")
                .num_columns(2)
                .spacing([6.0, 6.0])
                .show(ui, |ui| {
                    for (idx, preset) in presets.iter().enumerate() {
                        let is_active = state.active_appearance == idx;
                        let border_col = if is_active { HAINBUCH_RED } else { SW_BORDER };
                        let border_w = if is_active { 1.8_f32 } else { 1.0_f32 };

                        let resp = Frame::NONE
                            .fill(SW_SURFACE_WHITE)
                            .stroke(Stroke::new(border_w, border_col))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(5, 5))
                            .show(ui, |ui| {
                                ui.set_width(108.0);
                                // Swatch color preview box with specular sheen stripe
                                let (swatch_rect, swatch_resp) =
                                    ui.allocate_exact_size(Vec2::new(104.0, 32.0), Sense::click());
                                let base_col = Color32::from_rgb(
                                    (preset.rgb[0].clamp(0.0, 1.0) * 255.0) as u8,
                                    (preset.rgb[1].clamp(0.0, 1.0) * 255.0) as u8,
                                    (preset.rgb[2].clamp(0.0, 1.0) * 255.0) as u8,
                                );
                                ui.painter().rect_filled(swatch_rect, 3.0, base_col);
                                // Specular highlight band proportional to shininess (1 - roughness)
                                let sheen = ((1.0 - preset.roughness) * 95.0).clamp(15.0, 95.0) as u8;
                                let highlight_rect = egui::Rect::from_min_max(
                                    swatch_rect.left_top() + Vec2::new(4.0, 4.0),
                                    egui::pos2(
                                        swatch_rect.right() - 4.0,
                                        swatch_rect.top() + 11.0,
                                    ),
                                );
                                ui.painter().rect_filled(
                                    highlight_rect,
                                    2.0,
                                    Color32::from_rgba_unmultiplied(255, 255, 255, sheen),
                                );
                                ui.painter().rect_stroke(
                                    swatch_rect,
                                    3.0_f32,
                                    Stroke::new(1.0_f32, SW_BORDER),
                                    egui::StrokeKind::Inside,
                                );

                                ui.add_space(3.0);
                                ui.label(
                                    RichText::new(preset.name)
                                        .small()
                                        .strong()
                                        .color(if is_active { HAINBUCH_RED } else { CAD_NAVY }),
                                );
                                ui.label(
                                    RichText::new(format!(
                                        "Met {:.0}% | Rau {:.0}%",
                                        preset.metallic * 100.0,
                                        preset.roughness * 100.0
                                    ))
                                    .size(9.5)
                                    .color(CAD_MUTED),
                                );
                                if swatch_resp.clicked() {
                                    state.active_appearance = idx;
                                    action = TaskPaneAction::ApplyAppearance(*preset);
                                }
                                if ui
                                    .small_button("Zuweisen")
                                    .on_hover_text(format!(
                                        "Erscheinungsbild '{}' zuweisen",
                                        preset.name
                                    ))
                                    .clicked()
                                {
                                    state.active_appearance = idx;
                                    action = TaskPaneAction::ApplyAppearance(*preset);
                                }
                            })
                            .response;
                        let _ = resp;

                        if idx % 2 == 1 {
                            ui.end_row();
                        }
                    }
                });
        });

    action
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn appearance_presets_have_all_eight_valid_industrial_materials() {
        let presets = builtin_appearances();
        assert_eq!(presets.len(), 8);
        let expected_names = [
            "Stahl blank",
            "Edelstahl gebuerstet",
            "Aluminium eloxiert",
            "Messing poliert",
            "Titan matt",
            "Gusseisen dunkel",
            "Kunststoff Anthrazit",
            "HAINBUCH Signalrot",
        ];
        for (p, &exp) in presets.iter().zip(expected_names.iter()) {
            assert_eq!(p.name, exp);
            for c in p.rgb {
                assert!((0.0..=1.0).contains(&c));
            }
            assert!((0.0..=1.0).contains(&p.metallic));
            assert!((0.0..=1.0).contains(&p.roughness));
            assert!(
                p.name.chars().all(|ch| (ch as u32) <= 0xFF),
                "Preset name must be ASCII/Latin-1: {}",
                p.name
            );
        }
    }

    #[test]
    fn task_pane_library_filtering_and_cad_extension_check() {
        let mut st = TaskPaneState::default();
        let all = st.filtered_library_items();
        assert!(all.len() >= 7);

        st.library_filter = "DIN 6885".to_string();
        let filtered = st.filtered_library_items();
        assert_eq!(filtered.len(), 1);
        assert_eq!(filtered[0].id, "din6885_keyway");

        st.library_filter = "m8".to_string();
        let m8_items = st.filtered_library_items();
        assert!(m8_items.len() >= 2);

        st.library_filter = "unbekanntes_teil_xyz".to_string();
        assert!(st.filtered_library_items().is_empty());

        // CAD file extension filter
        assert!(is_supported_cad_extension("hcpart"));
        assert!(is_supported_cad_extension("HCAD"));
        assert!(is_supported_cad_extension("hcproj"));
        assert!(is_supported_cad_extension("STEP"));
        assert!(is_supported_cad_extension("stp"));
        assert!(is_supported_cad_extension("iges"));
        assert!(is_supported_cad_extension("brep"));
        assert!(is_supported_cad_extension("BRP"));
        assert!(is_supported_cad_extension("stl"));
        assert!(!is_supported_cad_extension("txt"));
        assert!(!is_supported_cad_extension("rs"));
    }

    #[test]
    fn task_pane_ui_labels_are_strictly_ascii_or_latin1() {
        for tab in [
            TaskPaneTab::DesignLibrary,
            TaskPaneTab::FileExplorer,
            TaskPaneTab::Appearances,
        ] {
            let rail = task_tab_rail_label(tab);
            let title = task_tab_title_de(tab);
            assert!(rail.is_ascii());
            assert!(title.chars().all(|c| (c as u32) <= 0xFF));
        }
    }

    #[test]
    fn task_pane_renders_rail_and_all_three_drawer_tabs_without_panic() {
        let ctx = egui::Context::default();
        let mut panels = PanelVisibility::default();
        let mut state = TaskPaneState::default();
        state.refresh_dir();
        assert!(state.dir_loaded);

        // Collapsed (rail only)
        panels.show_task_pane = false;
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            let act = draw_task_pane(ctx, &mut panels, &mut state);
            assert_eq!(act, TaskPaneAction::None);
        });

        // Expanded across all 3 tabs
        for tab in [
            TaskPaneTab::DesignLibrary,
            TaskPaneTab::FileExplorer,
            TaskPaneTab::Appearances,
        ] {
            panels.show_task_pane = true;
            panels.active_task_tab = tab;
            let _ = ctx.run(egui::RawInput::default(), |ctx| {
                let act = draw_task_pane(ctx, &mut panels, &mut state);
                assert_eq!(act, TaskPaneAction::None);
            });
        }
    }
}
