//! Hainbuch CAD Collapsible Right-Edge Task Pane:
//! - Permanent 28px right-edge vertical icon/label rail (`Lib`, `Dat`, `Opt`)
//! - Collapsible docked 265px drawer with 3 tabs:
//!   1. Design Library (DIN/ISO standard features from `hainbuch_core::library::builtin_library`)
//!   2. Datei-Explorer (local CAD file browser for `.hcpart`/`.hcad`/`.hcproj`/`.step`/`.stp`/`.iges`)
//!   3. Erscheinungsbilder (8 industrial PBR appearance presets with 1-click apply)

use crate::document::PdmRepoStatus;
use crate::ui::i18n::t;
use crate::ui::icons::{draw_icon_chip, draw_inline_icon, CadIcon};
use crate::ui::theme::active_theme_tokens;
use crate::ui::{PanelVisibility, TaskPaneTab};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Sense, Stroke, Vec2};
use hainbuch_core::library::{builtin_library, DesignLibraryItem};
use hainbuch_core::toolbox::{BEARING_CODES, METRIC_SIZES};
use hainbuch_core::{list_toolbox_catalog, MaterialKind, ToolboxSpec};
use std::path::PathBuf;

/// Industrial PBR surface appearance preset for the Hainbuch CAD Appearances tab.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AppearancePreset {
    pub name: &'static str,
    pub rgb: [f32; 3],
    pub metallic: f32,
    pub roughness: f32,
    pub material_hint: Option<MaterialKind>,
}

/// Built-in 8 industrial appearance presets (Hainbuch CAD workshop palette).
pub const APPEARANCE_PRESETS: [AppearancePreset; 8] = [
    AppearancePreset {
        name: "Stahl blank",
        rgb: [0.72, 0.74, 0.77],
        metallic: 0.90,
        roughness: 0.25,
        material_hint: Some(MaterialKind::AlloySteel42CrMo4),
    },
    AppearancePreset {
        name: "Edelstahl gebürstet",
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
    pub toolbox_metric_size: u32,
    pub toolbox_length_mm: f64,
    pub toolbox_pin_dia_mm: f64,
    pub toolbox_bearing_code: String,
    pub pdm_status: PdmRepoStatus,
    pub pdm_loaded: bool,
    pub pdm_commit_msg: String,
    pub pdm_tag_name: String,
    pub has_saved_file: bool,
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
            toolbox_metric_size: 8,
            toolbox_length_mm: 30.0,
            toolbox_pin_dia_mm: 6.0,
            toolbox_bearing_code: "6204".to_string(),
            pdm_status: PdmRepoStatus::default(),
            pdm_loaded: false,
            pdm_commit_msg: "Revisionsstand".to_string(),
            pdm_tag_name: String::new(),
            has_saved_file: false,
        }
    }
}

/// Supported CAD file extensions shown in the Task Pane File Explorer.
pub const CAD_FILE_EXTENSIONS: [&str; 12] = [
    "hcpart", "hcad", "hcproj", "hcasm", "hcdrw", "step", "stp", "iges", "igs", "brep", "brp",
    "stl",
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
            b.is_dir.cmp(&a.is_dir).then_with(|| {
                a.name
                    .to_ascii_lowercase()
                    .cmp(&b.name.to_ascii_lowercase())
            })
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

    /// Resets document-bound Git-PDM status when switching or creating CAD documents.
    pub fn reset_pdm_state(&mut self) {
        self.pdm_loaded = false;
        self.pdm_status = PdmRepoStatus::default();
        self.pdm_tag_name.clear();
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
    CreateToolboxPart(ToolboxSpec),
    InsertToolboxIntoAssembly(ToolboxSpec),
    OpenPartFile(PathBuf),
    ImportStepFile(PathBuf),
    ApplyAppearance(AppearancePreset),
    PdmInitRepo,
    PdmRefresh,
    PdmSaveRevision { message: String, tag: String },
    PdmDiffAgainstCommit { commit_hash: String, label: String },
}

/// Compact ASCII rail label for each Task Pane tab.
#[cfg(test)]
pub fn task_tab_rail_label(tab: TaskPaneTab) -> &'static str {
    match tab {
        TaskPaneTab::DesignLibrary => "Lib",
        TaskPaneTab::Toolbox => "Norm",
        TaskPaneTab::FileExplorer => "Dat",
        TaskPaneTab::Appearances => "Opt",
        TaskPaneTab::VersionsPdm => "PDM",
    }
}

/// Full German drawer title for each Task Pane tab (strictly ASCII/Latin-1).
pub fn task_tab_title_de(tab: TaskPaneTab) -> &'static str {
    match tab {
        TaskPaneTab::DesignLibrary => "Design Library",
        TaskPaneTab::Toolbox => "DIN/ISO Normteile",
        TaskPaneTab::FileExplorer => "Datei-Explorer",
        TaskPaneTab::Appearances => "Erscheinungsbilder",
        TaskPaneTab::VersionsPdm => "Versionen / Git-PDM",
    }
}

/// Maps each Task Pane tab to its crisp vector `CadIcon`.
pub fn task_tab_icon(tab: TaskPaneTab) -> CadIcon {
    match tab {
        TaskPaneTab::DesignLibrary => CadIcon::Library,
        TaskPaneTab::Toolbox => CadIcon::Toolbox,
        TaskPaneTab::FileExplorer => CadIcon::FileExplorer,
        TaskPaneTab::Appearances => CadIcon::Appearances,
        TaskPaneTab::VersionsPdm => CadIcon::Config,
    }
}

/// Renders the permanent 28px right-edge Hainbuch CAD Task Pane icon rail and, when expanded,
/// the docked 265px Task Pane drawer.
pub fn draw_task_pane(
    ctx: &egui::Context,
    panels: &mut PanelVisibility,
    state: &mut TaskPaneState,
) -> TaskPaneAction {
    let mut action = TaskPaneAction::None;

    let tk = crate::ui::theme::active_theme_tokens();
    // 1. Permanent 28px Right-Edge Vertical Icon/Label Rail (`Lib`, `Dat`, `Opt`)
    let rail_frame = Frame::NONE
        .fill(tk.panel_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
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
                        t(
                            "Design Library (DIN/ISO Norm-Bausteine)",
                            "Design Library (DIN/ISO Standard Blocks)",
                        ),
                    ),
                    (
                        TaskPaneTab::Toolbox,
                        t(
                            "DIN/ISO Normteil-Toolbox (Schrauben, Muttern, Scheiben, Stifte, Lager)",
                            "DIN/ISO Standard Parts Toolbox (Screws, Nuts, Washers, Pins, Bearings)",
                        ),
                    ),
                    (
                        TaskPaneTab::FileExplorer,
                        t(
                            "Datei-Explorer (.hcad / .hcproj / .step / .iges / .brep / .stl)",
                            "File Explorer (.hcad / .hcproj / .step / .iges / .brep / .stl)",
                        ),
                    ),
                    (
                        TaskPaneTab::Appearances,
                        t(
                            "Erscheinungsbilder (PBR Oberflächen)",
                            "Appearances (PBR Materials)",
                        ),
                    ),
                    (
                        TaskPaneTab::VersionsPdm,
                        t(
                            "Versionen / Git-PDM (Revisionen & 1-Klick 3D-Diff)",
                            "Versions / Git-PDM (Revisions & 1-Click 3D Diff)",
                        ),
                    ),
                ] {
                    let is_active = panels.show_task_pane && panels.active_task_tab == tab;
                    let resp =
                        draw_icon_chip(ui, task_tab_icon(tab), 22.0, is_active, false, true, tip);
                    if is_active {
                        let r = resp.rect;
                        ui.painter().line_segment(
                            [
                                egui::pos2(r.right() - 1.0, r.top() + 2.0),
                                egui::pos2(r.right() - 1.0, r.bottom() - 2.0),
                            ],
                            Stroke::new(2.0_f32, tk.accent_primary),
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
        .fill(tk.panel_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
        .inner_margin(Margin::symmetric(8, 6));

    egui::SidePanel::right("sw_task_pane_drawer")
        .resizable(true)
        .default_width(265.0)
        .min_width(225.0)
        .max_width(380.0)
        .frame(drawer_frame)
        .show(ctx, |ui| {
            // Drawer title bar with vector icon + close button
            ui.horizontal(|ui| {
                draw_inline_icon(ui, task_tab_icon(panels.active_task_tab), 15.0, None);
                ui.label(
                    RichText::new(task_tab_title_de(panels.active_task_tab))
                        .size(13.5)
                        .strong()
                        .color(tk.text_primary),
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
                TaskPaneTab::Toolbox => {
                    action = draw_toolbox_tab(ui, state);
                }
                TaskPaneTab::FileExplorer => {
                    action = draw_file_explorer_tab(ui, state);
                }
                TaskPaneTab::Appearances => {
                    action = draw_appearances_tab(ui, state);
                }
                TaskPaneTab::VersionsPdm => {
                    action = draw_versions_pdm_tab(ui, state);
                }
            }
        });

    action
}

fn draw_design_library_tab(ui: &mut egui::Ui, state: &mut TaskPaneState) -> TaskPaneAction {
    let mut action = TaskPaneAction::None;
    let tk = active_theme_tokens();

    ui.horizontal(|ui| {
        ui.label(RichText::new("Suche:").small().color(tk.text_muted));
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
            RichText::new("Keine Norm-Bausteine für diesen Suchbegriff gefunden.")
                .small()
                .color(tk.text_muted),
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
                        .color(tk.text_primary),
                )
                .default_open(true)
                .show(ui, |ui| {
                    for it in items.iter().filter(|x| &x.category == cat) {
                        Frame::NONE
                            .fill(tk.surface_bg)
                            .stroke(Stroke::new(1.0_f32, tk.border))
                            .corner_radius(CornerRadius::same(3))
                            .inner_margin(Margin::symmetric(6, 4))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.label(
                                        RichText::new(&it.name_de)
                                            .small()
                                            .strong()
                                            .color(tk.text_primary),
                                    );
                                });
                                ui.label(
                                    RichText::new(format!("Norm: {}", it.standard))
                                        .small()
                                        .color(tk.accent_info),
                                );
                                ui.label(
                                    RichText::new(&it.description_de)
                                        .small()
                                        .color(tk.text_muted),
                                );
                                ui.horizontal(|ui| {
                                    if ui
                                        .small_button(
                                            RichText::new("+ Einfügen")
                                                .strong()
                                                .color(tk.accent_success),
                                        )
                                        .on_hover_text(format!(
                                            "{} in das aktuelle Bauteil einfügen",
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

fn draw_toolbox_tab(ui: &mut egui::Ui, state: &mut TaskPaneState) -> TaskPaneAction {
    let mut action = TaskPaneAction::None;
    let tk = active_theme_tokens();

    ui.label(
        RichText::new("Parametrische DIN/ISO Normteile (3D B-Rep):")
            .small()
            .color(tk.text_muted),
    );
    ui.add_space(4.0);

    // Parameter selectors shared cleanly across DIN families
    Frame::NONE
        .fill(tk.surface_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
        .corner_radius(CornerRadius::same(3))
        .inner_margin(Margin::symmetric(6, 5))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new("Gewinde:").small().strong());
                egui::ComboBox::from_id_salt("tb_metric_size_cb")
                    .selected_text(format!("M{}", state.toolbox_metric_size))
                    .width(64.0)
                    .show_ui(ui, |ui| {
                        for m in METRIC_SIZES {
                            ui.selectable_value(&mut state.toolbox_metric_size, m, format!("M{m}"));
                        }
                    });
                ui.label(RichText::new(t("L:", "L:")).small().strong());
                crate::ui::i18n::drag_length_mm(ui, &mut state.toolbox_length_mm, 1.0, 4.0..=300.0);
            });
            ui.horizontal(|ui| {
                ui.label(RichText::new(t("Stift-D:", "Pin-D:")).small().strong());
                crate::ui::i18n::drag_length_mm(ui, &mut state.toolbox_pin_dia_mm, 0.5, 2.0..=50.0);
                ui.label(RichText::new(t("Lager:", "Bearing:")).small().strong());
                egui::ComboBox::from_id_salt("tb_bearing_code_cb")
                    .selected_text(&state.toolbox_bearing_code)
                    .width(68.0)
                    .show_ui(ui, |ui| {
                        for code in BEARING_CODES {
                            ui.selectable_value(
                                &mut state.toolbox_bearing_code,
                                code.to_string(),
                                code,
                            );
                        }
                    });
            });
        });
    ui.add_space(5.0);

    let catalog = list_toolbox_catalog();
    egui::ScrollArea::vertical()
        .id_salt("sw_task_toolbox_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            for entry in &catalog {
                let spec = match entry.id.as_str() {
                    "din912" => ToolboxSpec::Din912SocketScrew {
                        metric_size: state.toolbox_metric_size,
                        length_mm: state.toolbox_length_mm,
                    },
                    "din933" => ToolboxSpec::Din933HexBolt {
                        metric_size: state.toolbox_metric_size,
                        length_mm: state.toolbox_length_mm,
                    },
                    "din934" => ToolboxSpec::Din934HexNut {
                        metric_size: state.toolbox_metric_size,
                    },
                    "din125" => ToolboxSpec::Din125Washer {
                        metric_size: state.toolbox_metric_size,
                    },
                    "din7" => ToolboxSpec::Din7DowelPin {
                        diameter_mm: state.toolbox_pin_dia_mm,
                        length_mm: state.toolbox_length_mm,
                    },
                    "din625" => ToolboxSpec::Din625BallBearing {
                        code: state.toolbox_bearing_code.clone(),
                    },
                    _ => entry.default_spec.clone(),
                };
                Frame::NONE
                    .fill(tk.surface_bg)
                    .stroke(Stroke::new(1.0_f32, tk.border))
                    .corner_radius(CornerRadius::same(3))
                    .inner_margin(Margin::symmetric(6, 4))
                    .show(ui, |ui| {
                        ui.label(
                            RichText::new(format!("{} - {}", entry.standard, entry.name_de))
                                .small()
                                .strong()
                                .color(tk.text_primary),
                        );
                        ui.label(
                            RichText::new(format!("Auswahl: {}", spec.display_name()))
                                .small()
                                .color(tk.accent_info),
                        );
                        ui.label(
                            RichText::new(&entry.description_de)
                                .small()
                                .color(tk.text_muted),
                        );
                        ui.horizontal_wrapped(|ui| {
                            if ui
                                .small_button(
                                    RichText::new("Als Teil öffnen")
                                        .strong()
                                        .color(tk.accent_success),
                                )
                                .on_hover_text("Normteil als neues aktives 3D-Bauteil erzeugen")
                                .clicked()
                            {
                                action = TaskPaneAction::CreateToolboxPart(spec.clone());
                            }
                            if ui
                                .small_button(
                                    RichText::new("+ In Baugruppe")
                                        .strong()
                                        .color(tk.accent_info),
                                )
                                .on_hover_text("Normteil direkt in die aktive Baugruppe einfügen")
                                .clicked()
                            {
                                action = TaskPaneAction::InsertToolboxIntoAssembly(spec.clone());
                            }
                        });
                    });
                ui.add_space(4.0);
            }
        });

    action
}

fn draw_file_explorer_tab(ui: &mut egui::Ui, state: &mut TaskPaneState) -> TaskPaneAction {
    let mut action = TaskPaneAction::None;
    let tk = active_theme_tokens();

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
            .on_hover_text(t("Eine Ordnerebene nach oben", "Up one folder"))
            .clicked()
        {
            state.navigate_up();
        }
        if ui
            .small_button(t("Beispiele", "Examples"))
            .on_hover_text(t(
                "Hainbuch-Beispieldateien (examples/) unabhängig vom Arbeitsverzeichnis öffnen",
                "Open Hainbuch example files (examples/) regardless of working directory",
            ))
            .clicked()
        {
            if let Some(ex_dir) = crate::ui::dialogs::resolve_examples_dir() {
                state.navigate_to(ex_dir);
            }
        }
        if ui
            .small_button(t("Aktual.", "Refresh"))
            .on_hover_text(t("Verzeichnis neu einlesen", "Reload folder"))
            .clicked()
        {
            state.refresh_dir();
        }
        ui.label(RichText::new(short_path).small().color(tk.text_primary))
            .on_hover_text(full_path);
    });
    ui.label(
        RichText::new("Filter: .hcpart .hcad .hcproj .step .iges .brep .stl")
            .small()
            .color(tk.text_muted),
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
                        .color(tk.text_muted),
                );
                return;
            }
            for entry in &state.dir_entries {
                if entry.is_dir {
                    ui.horizontal(|ui| {
                        draw_inline_icon(ui, CadIcon::Folder, 13.0, None);
                        let resp = ui
                            .selectable_label(
                                false,
                                RichText::new(&entry.name)
                                    .small()
                                    .strong()
                                    .color(tk.text_primary),
                            )
                            .on_hover_text(format!("Ordner öffnen: {}", entry.path.display()));
                        if resp.clicked() {
                            nav_target = Some(entry.path.clone());
                        }
                    });
                } else {
                    let is_step_like = matches!(
                        entry.extension.as_str(),
                        "step" | "stp" | "iges" | "igs" | "brep" | "brp" | "stl"
                    );
                    let file_icon = if is_step_like {
                        CadIcon::Import
                    } else {
                        CadIcon::Open
                    };
                    ui.horizontal(|ui| {
                        draw_inline_icon(ui, file_icon, 13.0, None);
                        let resp = ui
                            .selectable_label(
                                false,
                                RichText::new(&entry.name).small().color(tk.text_primary),
                            )
                            .on_hover_text(format!(
                                "{}\nKlicken zum {}",
                                entry.path.display(),
                                if is_step_like {
                                    "Importieren"
                                } else {
                                    "Öffnen"
                                }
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
    let tk = active_theme_tokens();

    ui.label(
        RichText::new("PBR-Oberflächen (1-Klick Zuweisung):")
            .small()
            .color(tk.text_muted),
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
                        let border_col = if is_active {
                            tk.accent_primary
                        } else {
                            tk.border
                        };
                        let border_w = if is_active { 1.8_f32 } else { 1.0_f32 };

                        let resp = Frame::NONE
                            .fill(tk.surface_bg)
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
                                let sheen =
                                    ((1.0 - preset.roughness) * 95.0).clamp(15.0, 95.0) as u8;
                                let highlight_rect = egui::Rect::from_min_max(
                                    swatch_rect.left_top() + Vec2::new(4.0, 4.0),
                                    egui::pos2(swatch_rect.right() - 4.0, swatch_rect.top() + 11.0),
                                );
                                ui.painter().rect_filled(
                                    highlight_rect,
                                    2.0,
                                    Color32::from_rgba_unmultiplied(255, 255, 255, sheen),
                                );
                                ui.painter().rect_stroke(
                                    swatch_rect,
                                    3.0_f32,
                                    Stroke::new(1.0_f32, tk.border),
                                    egui::StrokeKind::Inside,
                                );

                                ui.add_space(3.0);
                                ui.label(RichText::new(preset.name).small().strong().color(
                                    if is_active {
                                        tk.accent_primary
                                    } else {
                                        tk.text_primary
                                    },
                                ));
                                ui.label(
                                    RichText::new(format!(
                                        "Met {:.0}% | Rau {:.0}%",
                                        preset.metallic * 100.0,
                                        preset.roughness * 100.0
                                    ))
                                    .size(9.5)
                                    .color(tk.text_muted),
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

fn draw_versions_pdm_tab(ui: &mut egui::Ui, state: &mut TaskPaneState) -> TaskPaneAction {
    let mut action = TaskPaneAction::None;
    let tk = active_theme_tokens();
    if !state.has_saved_file {
        ui.add_space(4.0);
        ui.colored_label(
            tk.text_muted,
            RichText::new(t(
                "Bitte Bauteil zuerst speichern",
                "Please save the part first",
            ))
            .strong(),
        );
        ui.add_space(4.0);
        ui.label(
            RichText::new(t(
                "Speichere das aktive Bauteil als .hcad / .hcpart Datei (Ctrl+S), um dateibezogene Git-PDM Revisionen und 3D-Diffs zu nutzen.",
                "Save the active part as a .hcad / .hcpart file (Ctrl+S) to manage file-scoped Git-PDM revisions and 3D diffs.",
            ))
            .small()
            .color(tk.text_muted),
        );
        return action;
    }
    if !state.pdm_loaded {
        state.pdm_loaded = true;
        action = TaskPaneAction::PdmRefresh;
    }

    ui.horizontal(|ui| {
        if state.pdm_status.is_git_repo {
            ui.colored_label(
                tk.accent_success,
                RichText::new(format!("Git-PDM [{}]", state.pdm_status.branch))
                    .small()
                    .strong(),
            );
        } else {
            ui.colored_label(
                tk.text_muted,
                RichText::new(t("Kein Git-PDM aktiv", "No Git-PDM active")).small(),
            );
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.small_button(t("Aktualisieren", "Refresh")).clicked() {
                action = TaskPaneAction::PdmRefresh;
            }
        });
    });

    if !state.pdm_status.is_git_repo {
        ui.add_space(4.0);
        ui.label(
            RichText::new(t(
                "Initialisiert ein lokales Git-PDM Repository für Revisionsstände & 1-Klick 3D-Diff.",
                "Initializes a local Git-PDM repository for CAD revisions & 1-click 3D diff.",
            ))
            .small()
            .color(tk.text_muted),
        );
        if ui
            .button(t("Git-PDM initialisieren", "Initialize Git-PDM"))
            .clicked()
        {
            action = TaskPaneAction::PdmInitRepo;
        }
        return action;
    }

    ui.separator();
    ui.label(
        RichText::new(t("Neue Revision speichern:", "Save New Revision:"))
            .small()
            .strong()
            .color(tk.text_primary),
    );
    ui.add(
        egui::TextEdit::singleline(&mut state.pdm_commit_msg)
            .hint_text(t("Änderungsbeschreibung...", "Revision note..."))
            .desired_width(f32::INFINITY),
    );
    ui.horizontal(|ui| {
        ui.label(RichText::new("Tag:").small());
        ui.add(
            egui::TextEdit::singleline(&mut state.pdm_tag_name)
                .hint_text("Rev_A")
                .desired_width(90.0),
        );
        if ui
            .button(t("Speichern", "Commit"))
            .on_hover_text(t(
                "Aktuelle Datei sichern und als Git-PDM Revision einchecken",
                "Save current file and commit as Git-PDM revision",
            ))
            .clicked()
        {
            action = TaskPaneAction::PdmSaveRevision {
                message: state.pdm_commit_msg.clone(),
                tag: state.pdm_tag_name.clone(),
            };
        }
    });

    if let Some(ref err) = state.pdm_status.last_error {
        ui.colored_label(tk.accent_primary, RichText::new(err).small());
    }

    ui.separator();
    ui.label(
        RichText::new(format!(
            "{} ({}):",
            t("Revisionshistorie", "Revision History"),
            state.pdm_status.revisions.len()
        ))
        .small()
        .strong(),
    );

    egui::ScrollArea::vertical()
        .id_salt("task_pane_pdm_revs_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            if state.pdm_status.revisions.is_empty() {
                ui.label(
                    RichText::new(t(
                        "Noch keine Commits für diese Datei.",
                        "No commits recorded for this file yet.",
                    ))
                    .small()
                    .color(tk.text_muted),
                );
            }
            for rev in &state.pdm_status.revisions {
                Frame::NONE
                    .fill(tk.surface_bg)
                    .stroke(Stroke::new(1.0_f32, tk.border))
                    .corner_radius(CornerRadius::same(3))
                    .inner_margin(Margin::same(5))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            let badge = rev.tag.as_deref().unwrap_or(rev.short_hash.as_str());
                            ui.colored_label(tk.accent_info, RichText::new(badge).small().strong());
                            ui.label(RichText::new(&rev.date).size(10.0).color(tk.text_muted));
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    if ui
                                        .small_button("3D-Diff")
                                        .on_hover_text(t(
                                            "1-Klick visueller 3D-Vergleich gegen diese Revision",
                                            "1-click visual 3D diff against this revision",
                                        ))
                                        .clicked()
                                    {
                                        let label = rev
                                            .tag
                                            .clone()
                                            .unwrap_or_else(|| rev.short_hash.clone());
                                        action = TaskPaneAction::PdmDiffAgainstCommit {
                                            commit_hash: rev.full_hash.clone(),
                                            label,
                                        };
                                    }
                                },
                            );
                        });
                        ui.label(RichText::new(&rev.subject).size(11.0));
                    });
                ui.add_space(3.0);
            }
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
            "Edelstahl gebürstet",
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
            TaskPaneTab::Toolbox,
            TaskPaneTab::FileExplorer,
            TaskPaneTab::Appearances,
            TaskPaneTab::VersionsPdm,
        ] {
            let rail = task_tab_rail_label(tab);
            let title = task_tab_title_de(tab);
            assert!(rail.is_ascii());
            assert!(title.chars().all(|c| (c as u32) <= 0xFF));
        }
    }

    #[test]
    fn task_pane_renders_rail_and_all_four_drawer_tabs_without_panic() {
        let ctx = egui::Context::default();
        let mut panels = PanelVisibility::default();
        let mut state = TaskPaneState::default();
        state.refresh_dir();
        state.pdm_loaded = true;
        assert!(state.dir_loaded);

        // Collapsed (rail only)
        panels.show_task_pane = false;
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            let act = draw_task_pane(ctx, &mut panels, &mut state);
            assert_eq!(act, TaskPaneAction::None);
        });

        // Expanded across all 5 tabs including DIN/ISO Toolbox & Git-PDM
        for tab in [
            TaskPaneTab::DesignLibrary,
            TaskPaneTab::Toolbox,
            TaskPaneTab::FileExplorer,
            TaskPaneTab::Appearances,
            TaskPaneTab::VersionsPdm,
        ] {
            panels.show_task_pane = true;
            panels.active_task_tab = tab;
            let _ = ctx.run(egui::RawInput::default(), |ctx| {
                let act = draw_task_pane(ctx, &mut panels, &mut state);
                assert_eq!(act, TaskPaneAction::None);
            });
        }
    }

    #[test]
    fn c19c7_bug17_task_pane_examples_button_resolves_examples_dir_from_tmp_cwd() {
        use egui::{Pos2, Rect};

        fn collect_texts(out: &egui::FullOutput) -> Vec<(String, Rect)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = Rect::from_min_size(ts.pos, ts.galley.size());
                        acc.push((ts.galley.text().to_string(), rect));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        let ctx = egui::Context::default();
        let mut panels = PanelVisibility {
            show_task_pane: true,
            active_task_tab: TaskPaneTab::FileExplorer,
            ..Default::default()
        };
        let mut state = TaskPaneState {
            current_dir: std::env::temp_dir(),
            ..Default::default()
        };
        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(600.0, 700.0))),
            ..Default::default()
        };
        let out = ctx.run(raw.clone(), |ctx| {
            let _ = draw_task_pane(ctx, &mut panels, &mut state);
        });
        let texts = collect_texts(&out);
        let btn_rect = texts
            .iter()
            .find(|(t, _)| t == "Beispiele")
            .unwrap_or_else(|| {
                panic!("TaskPane FileExplorer must expose a 'Beispiele' quick-jump button, got: {texts:?}")
            })
            .1;
        let mut click = raw;
        let pos = btn_rect.center();
        click.events.push(egui::Event::PointerMoved(pos));
        click.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        click.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = ctx.run(click, |ctx| {
            let _ = draw_task_pane(ctx, &mut panels, &mut state);
        });
        assert!(
            state.current_dir.join("spannflansch_dn110.hcad").is_file(),
            "Clicking 'Beispiele' in TaskPane from /tmp must navigate to real examples/ dir, got: {:?}",
            state.current_dir
        );
    }
}
