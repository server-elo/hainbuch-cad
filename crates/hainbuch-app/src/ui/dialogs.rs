//! Floating CAD Dialogs: Measure Inspector, Mass Properties, View Orientation (Space),
//! and Crash-Recovery startup dialog.

use crate::document::file_loader::FileLoadProgress;
use crate::document::DocumentController;
use crate::ui::i18n::{
    active_unit_system, display_version_about_subtitle, display_version_about_title,
    localize_error_message_de, t,
};
use crate::ui::theme::{active_theme_tokens, ThemeMode, CAD_BLUE};
use crate::ui::ViewportTool;
use crate::viewport::{OrbitCamera, PickPrecision, StandardView};
use egui::{Color32, RichText, Vec2};
use hainbuch_core::featureworks::{
    FeatureWorksRecognitionStatus, FeatureWorksReport, RecognizedHole,
};
use hainbuch_core::library::builtin_library;
use hainbuch_core::metrology::{compute_balancing_report, BalancingAxis, Iso1940Grade};
use hainbuch_core::{GeometrySourceProvenance, HoleClassification, MeshQualityGrade};
use std::path::{Path, PathBuf};

/// Persistent UI controls for the upgraded Mass Properties dialog (ISO 1940-1 balancing).
#[derive(Debug, Clone)]
pub struct MassPropsDialogState {
    pub balancing_axis: BalancingAxis,
    pub balancing_rpm: f64,
    pub balancing_grade: Iso1940Grade,
}

impl Default for MassPropsDialogState {
    fn default() -> Self {
        Self {
            balancing_axis: BalancingAxis::Y,
            balancing_rpm: 6000.0,
            balancing_grade: Iso1940Grade::G2_5,
        }
    }
}

pub const ALL_ISO1940_GRADES: [Iso1940Grade; 6] = [
    Iso1940Grade::G0_4,
    Iso1940Grade::G1_0,
    Iso1940Grade::G2_5,
    Iso1940Grade::G6_3,
    Iso1940Grade::G16,
    Iso1940Grade::G40,
];

/// Returns `(label, color)` for a `MeshQualityGrade` badge (strictly ASCII).
pub fn mesh_quality_grade_badge(grade: MeshQualityGrade) -> (&'static str, egui::Color32) {
    let tk = active_theme_tokens();
    match grade {
        MeshQualityGrade::Excellent => ("Excellent", tk.accent_success),
        MeshQualityGrade::Good => ("Good", tk.accent_info),
        MeshQualityGrade::Warning => ("Warning", tk.accent_warning),
        MeshQualityGrade::Defective => ("Defective", tk.accent_primary),
    }
}

#[derive(Debug, Clone)]
pub struct MeasurePick {
    pub label: String,
    /// Exact `f64` world-space measured point (mm), preserved without global `f32` round-trip.
    pub point_mm_f64: [f64; 3],
    /// Precision provenance of the geometry underlying this measurement pick.
    pub precision: PickPrecision,
    pub extra: String,
}

/// Computes exact `f64` axis deltas `(dx, dy, dz)` and Euclidean distance (mm) between two
/// interactive 3D measurement picks without `f32` cancellation at large world coordinates.
pub fn measure_picks_delta_mm(a: &MeasurePick, b: &MeasurePick) -> ([f64; 3], f64) {
    let d = [
        b.point_mm_f64[0] - a.point_mm_f64[0],
        b.point_mm_f64[1] - a.point_mm_f64[1],
        b.point_mm_f64[2] - a.point_mm_f64[2],
    ];
    let dist = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    (d, dist)
}

/// Explicit, immutable identity binding a `FeatureWorksReport` to the exact document,
/// mesh revision, canonical B-Rep SHA-256, and feature count it was analyzed on.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeatureWorksScanIdentity {
    pub doc_name: String,
    pub mesh_revision: u64,
    pub canonical_brep_sha256: String,
    pub feature_count: usize,
}

impl FeatureWorksScanIdentity {
    /// Captures the live immutable identity of `ctrl`'s active solid, or `None` when no valid
    /// current solid is available (e.g. empty body or stale geometry).
    pub fn capture(ctrl: &DocumentController) -> Option<Self> {
        if ctrl.geometry_stale {
            return None;
        }
        let solid = ctrl.solid.as_ref()?;
        let canonical_brep_sha256 = solid.canonical_brep_sha256().ok()?;
        Some(Self {
            doc_name: ctrl.doc.name.clone(),
            mesh_revision: ctrl.mesh_revision,
            canonical_brep_sha256,
            feature_count: ctrl.doc.features.len(),
        })
    }
}

/// Read-only freshness & async-telemetry snapshot passed into the FeatureWorks modal.
#[derive(Debug, Clone, Copy, Default)]
pub struct FeatureWorksDialogStatus<'a> {
    pub scan_identity: Option<&'a FeatureWorksScanIdentity>,
    pub live_identity: Option<&'a FeatureWorksScanIdentity>,
    pub scan_running: bool,
    pub last_submit_ms: f64,
    pub last_compute_ms: f64,
    pub last_error: Option<&'a str>,
}

impl FeatureWorksDialogStatus<'_> {
    /// Returns `true` when a report exists but no longer matches the live immutable B-Rep identity.
    pub fn is_report_stale(&self, has_report: bool) -> bool {
        has_report && (self.live_identity.is_none() || self.scan_identity != self.live_identity)
    }

    /// Returns `true` ONLY when a report exists, no scan is running, and its scan identity matches
    /// the live immutable B-Rep identity exactly.
    pub fn is_report_current(&self, has_report: bool) -> bool {
        has_report
            && !self.scan_running
            && self.live_identity.is_some()
            && self.scan_identity == self.live_identity
    }
}

/// German display label for every `HoleClassification` variant.
pub fn hole_classification_label_de(cls: HoleClassification) -> &'static str {
    match cls {
        HoleClassification::Through => "Durchgang",
        HoleClassification::BlindFlat => "Sackloch (Flachboden)",
        HoleClassification::BlindRoundedSphere => "Sackloch (Rundboden)",
        HoleClassification::BlindFilletedFlat => "Sackloch (Verrundet)",
        HoleClassification::BlindConical => "Sackloch (Kegelboden)",
        HoleClassification::Uncertain => "Unsicher",
    }
}

pub enum DialogAction {
    None,
    RecoverAutosave,
    DiscardAutosave,
    SaveAndClose,
    DiscardAndClose,
    HighlightFace(u32),
    HighlightFaceGroup(Vec<u32>),
    RunFeatureWorksScan,
    StartEditRecognizedHole(Box<RecognizedHole>),
    InsertLibraryItem(String),
    RunDeepHeal,
}

/// Pending destructive document transition guarded by the generalized Unsaved-Changes modal.
#[derive(Debug, Clone, PartialEq, Eq)]
#[allow(dead_code)]
pub enum UnsavedPromptReason {
    CloseWindow,
    NewEmptyPart,
    LoadSampleFlange,
    OpenFileDialog,
    OpenProjectDialog,
    OpenPath(String),
}

impl UnsavedPromptReason {
    /// Returns `true` when this prompt guards closing the application window.
    pub fn is_close(&self) -> bool {
        matches!(self, Self::CloseWindow)
    }

    /// Idiomatic German action phrase embedded in `"Möchten Sie vor dem {action} speichern?"`.
    pub fn action_label_de(&self) -> String {
        match self {
            Self::CloseWindow => "Beenden".to_string(),
            Self::NewEmptyPart => "Erstellen eines neuen leeren Bauteils".to_string(),
            Self::LoadSampleFlange => "Laden der Vorlage (HAINBUCH Spannflansch)".to_string(),
            Self::OpenFileDialog => "Öffnen einer anderen Datei".to_string(),
            Self::OpenProjectDialog => "Öffnen eines anderen Projektpakets".to_string(),
            Self::OpenPath(raw_path) => {
                let display = Path::new(raw_path)
                    .file_name()
                    .and_then(|n| n.to_str())
                    .filter(|s| !s.is_empty())
                    .unwrap_or(raw_path.as_str());
                if display.trim().is_empty() {
                    "Öffnen der Datei".to_string()
                } else {
                    format!("Öffnen von '{display}'")
                }
            }
        }
    }
}

/// User selection emitted by [`draw_unsaved_changes_modal`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum UnsavedPromptChoice {
    #[default]
    None,
    SaveAndContinue,
    DiscardAndContinue,
    Cancel,
}

/// Backwards-compatible alias for [`UnsavedPromptChoice`].
#[allow(dead_code)]
pub type UnsavedChangesChoice = UnsavedPromptChoice;

/// Renders the generalized German unsaved-changes confirmation modal for closing or switching
/// documents (`CloseWindow`, `NewEmptyPart`, `LoadSampleFlange`, `OpenFileDialog`,
/// `OpenProjectDialog`, `OpenPath`).
pub fn draw_unsaved_changes_modal(
    ctx: &egui::Context,
    doc_name: &str,
    reason: &UnsavedPromptReason,
) -> UnsavedPromptChoice {
    let tk = active_theme_tokens();
    let mut choice = UnsavedPromptChoice::None;
    let action_label = reason.action_label_de();
    let (save_lbl, discard_lbl) = if reason.is_close() {
        (
            t("Speichern & Beenden", "Save & Quit"),
            t("Ohne Speichern beenden", "Quit Without Saving"),
        )
    } else {
        (
            t("Speichern & fortfahren", "Save & Continue"),
            t("Änderungen verwerfen", "Discard Changes"),
        )
    };

    egui::Window::new(t("Ungespeicherte Änderungen", "Unsaved Changes"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ctx, |ui| {
            let prompt_msg = if crate::ui::i18n::active_language() == crate::ui::UiLanguage::En {
                format!("The part '{doc_name}' has unsaved changes. Save before continuing?")
            } else {
                format!(
                    "Das Bauteil '{doc_name}' enthält ungespeicherte Änderungen. Möchten Sie vor dem {action_label} speichern?"
                )
            };
            ui.label(prompt_msg);
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if ui
                    .button(RichText::new(save_lbl).strong().color(tk.accent_success))
                    .clicked()
                {
                    choice = UnsavedPromptChoice::SaveAndContinue;
                }
                if ui
                    .button(RichText::new(discard_lbl).color(tk.accent_primary))
                    .clicked()
                {
                    choice = UnsavedPromptChoice::DiscardAndContinue;
                }
                if ui.button(t("Abbrechen", "Cancel")).clicked() {
                    choice = UnsavedPromptChoice::Cancel;
                }
            });
        });

    choice
}

/// User selection emitted by [`draw_second_instance_warning_modal`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(dead_code)]
pub enum SecondInstanceChoice {
    #[default]
    None,
    ContinueAnyway,
    CloseThisInstance,
}

/// Renders the German multi-instance startup warning modal when another Hainbuch CAD desktop
/// instance is already active.
#[allow(dead_code)]
pub fn draw_second_instance_warning_modal(
    ctx: &egui::Context,
    existing_pid: Option<u32>,
) -> SecondInstanceChoice {
    let tk = active_theme_tokens();
    let mut choice = SecondInstanceChoice::None;
    let running_line = match existing_pid {
        Some(pid) => format!("Es läuft bereits eine andere Instanz von Hainbuch CAD (PID {pid})."),
        None => "Es läuft bereits eine andere Instanz von Hainbuch CAD.".to_string(),
    };

    egui::Window::new("Zweite Instanz erkannt")
        .collapsible(false)
        .resizable(false)
        .default_width(430.0)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ctx, |ui| {
            ui.colored_label(
                tk.accent_warning,
                RichText::new(&running_line).strong(),
            );
            ui.add_space(4.0);
            ui.label(
                "Hinweis: Gemeinsame Live-Sync-Dateien und gleichzeitig geöffnete Projektdateien können sich zwischen zwei Instanzen gegenseitig überschreiben.",
            );
            ui.label(
                RichText::new(
                    "Automatische Sicherungen (Autosave) werden in dieser zweiten Instanz isoliert verwaltet, um die Wiederherstellung der Erstinstanz nicht zu überschreiben.",
                )
                .small()
                .color(tk.text_muted),
            );
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if ui
                    .button(
                        RichText::new("Trotzdem fortfahren")
                            .strong()
                            .color(tk.accent_warning),
                    )
                    .clicked()
                {
                    choice = SecondInstanceChoice::ContinueAnyway;
                }
                if ui
                    .button(
                        RichText::new("Diese Instanz schließen")
                            .strong()
                            .color(tk.accent_primary),
                    )
                    .clicked()
                {
                    choice = SecondInstanceChoice::CloseThisInstance;
                }
            });
        });

    choice
}

/// Computes an honest, bounded progress fraction in `[0.0, 1.0]` and optional stage caption
/// for the async file load overlay so the bar NEVER starts at 100% or flashes red.
pub fn estimate_async_load_progress(
    phase_de: &str,
    progress_0_to_1: Option<f32>,
    elapsed_s: f32,
) -> (f32, Option<String>) {
    let safe_elapsed = if elapsed_s.is_finite() && elapsed_s >= 0.0 {
        elapsed_s
    } else {
        0.0
    };
    if let Some(frac) = progress_0_to_1 {
        let clamped = if frac.is_finite() {
            frac.clamp(0.0, 1.0)
        } else {
            0.0
        };
        return (clamped, None);
    }

    let lower = phase_de.to_lowercase();
    if lower.contains("fertig") {
        (
            0.95,
            Some("Fertigstellung... (95 % — Schritt 4/4)".to_string()),
        )
    } else if lower.contains("geprüft") || lower.contains("geprueft") {
        (
            0.08,
            Some("Schritt 1/4 — Datei wird geprüft...".to_string()),
        )
    } else if lower.contains("datei wird gelesen") || lower.contains("entpackt") {
        (
            0.22,
            Some("Schritt 2/4 — Datei wird eingelesen...".to_string()),
        )
    } else if lower.contains("geometrie")
        || lower.contains("occt")
        || lower.contains("import")
        || lower.contains("aufgebaut")
        || lower.contains("baugruppe")
    {
        let pct = (0.35 + 0.47 * (1.0 - (-safe_elapsed / 18.0).exp())).clamp(0.35, 0.82);
        (
            pct,
            Some(format!(
                "Lade Geometrie... (ca. {:.0} % — Schritt 3/4)",
                pct * 100.0
            )),
        )
    } else if lower.contains("abgebrochen") {
        (0.12, None)
    } else {
        let pct = (0.12 + 0.55 * (1.0 - (-safe_elapsed / 20.0).exp())).clamp(0.12, 0.67);
        (pct, None)
    }
}

/// Renders a non-blocking centered progress overlay from a [`FileLoadProgress`] snapshot with
/// optional explicit progress fraction and stage label override. Returns `true` when the user
/// clicks `"Abbrechen"`.
#[allow(dead_code)]
pub fn draw_async_file_load_overlay_with_progress(
    ctx: &egui::Context,
    prog: &FileLoadProgress,
    progress_pct: Option<f32>,
    stage_label: Option<&str>,
) -> bool {
    let elapsed_s = prog.started_at.elapsed().as_secs_f32();
    let phase_de = if prog.cancel_requested {
        "Wird abgebrochen..."
    } else {
        stage_label.unwrap_or(prog.phase_de.as_str())
    };
    draw_async_file_load_overlay(ctx, &prog.file_name, phase_de, progress_pct, elapsed_s)
}

/// Renders a non-blocking centered progress overlay while a CAD file or project package loads in
/// the background. Returns `true` when the user clicks `"Abbrechen"`.
#[allow(dead_code)]
pub fn draw_async_file_load_overlay(
    ctx: &egui::Context,
    file_label: &str,
    phase_de: &str,
    progress_0_to_1: Option<f32>,
    elapsed_s: f32,
) -> bool {
    let tk = active_theme_tokens();
    let mut cancelled = false;
    let safe_elapsed = if elapsed_s.is_finite() && elapsed_s >= 0.0 {
        elapsed_s
    } else {
        0.0
    };
    let (pct, stage_caption) =
        estimate_async_load_progress(phase_de, progress_0_to_1, safe_elapsed);
    let pct_text = format!("{:.0} %", pct * 100.0);
    let bar_text_col = if tk.mode == ThemeMode::Light && pct < 0.06 {
        tk.text_primary
    } else {
        Color32::WHITE
    };
    let phase_line = match stage_caption {
        Some(ref cap) if !cap.contains(phase_de) && !phase_de.contains(cap.as_str()) => {
            format!("{phase_de} — {cap}")
        }
        Some(cap) => cap,
        None => phase_de.to_string(),
    };

    egui::Window::new(t("Lade Datei...", "Loading File..."))
        .collapsible(false)
        .resizable(false)
        .default_width(400.0)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ctx, |ui| {
            ui.add(
                egui::Label::new(RichText::new(file_label).strong().color(tk.text_primary))
                    .truncate(),
            )
            .on_hover_text(file_label);
            ui.add_space(4.0);
            ui.add(
                egui::Label::new(RichText::new(&phase_line).small().color(tk.accent_info))
                    .truncate(),
            )
            .on_hover_text(&phase_line);
            ui.add_space(6.0);

            let bar = egui::ProgressBar::new(pct)
                .fill(CAD_BLUE)
                .text(RichText::new(&pct_text).strong().color(bar_text_col))
                .animate(true);
            ui.add(bar);
            ui.add_space(4.0);
            ui.label(
                RichText::new(t(
                    "Hinweis: Große STEP-/STL-Dateien können im OCCT-Kernel einige Sekunden dauern.",
                    "Note: Large STEP/STL files or assemblies may take a few seconds in the OCCT kernel.",
                ))
                .small()
                .color(tk.text_muted),
            );
            ui.add_space(6.0);

            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!(
                        "{}: {safe_elapsed:.1} s",
                        t("Verstrichene Zeit", "Elapsed time")
                    ))
                    .small()
                    .color(tk.text_muted),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .button(
                            RichText::new(t("Abbrechen", "Cancel"))
                                .strong()
                                .color(tk.accent_primary),
                        )
                        .clicked()
                    {
                        cancelled = true;
                    }
                });
            });
        });

    cancelled
}

/// Dedicated export formats supported by the built-in fallback file-path dialog when native
/// system file portals are unavailable or declined.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
pub enum FallbackExportFormat {
    Step,
    Iges,
    Stl,
    Brep,
    Obj,
    Gltf,
    ThreeMf,
    Urdf,
    BomCsv,
    DrawingSvg,
    DrawingPdf,
    DrawingDxf,
}

#[allow(dead_code)]
impl FallbackExportFormat {
    pub const ALL: [Self; 12] = [
        Self::Step,
        Self::Iges,
        Self::Stl,
        Self::Brep,
        Self::Obj,
        Self::Gltf,
        Self::ThreeMf,
        Self::Urdf,
        Self::BomCsv,
        Self::DrawingSvg,
        Self::DrawingPdf,
        Self::DrawingDxf,
    ];

    pub const fn window_title_de(self) -> &'static str {
        match self {
            Self::Step => "STEP exportieren (Direktpfad)",
            Self::Iges => "IGES exportieren (Direktpfad)",
            Self::Stl => "STL exportieren (Direktpfad)",
            Self::Brep => "BREP exportieren (Direktpfad)",
            Self::Obj => "OBJ exportieren (Direktpfad)",
            Self::Gltf => "glTF exportieren (Direktpfad)",
            Self::ThreeMf => "3MF exportieren (Direktpfad)",
            Self::Urdf => "URDF exportieren (Direktpfad)",
            Self::BomCsv => "Stückliste (CSV) exportieren (Direktpfad)",
            Self::DrawingSvg => "Zeichnung (SVG) exportieren (Direktpfad)",
            Self::DrawingPdf => "Zeichnung (PDF) exportieren (Direktpfad)",
            Self::DrawingDxf => "Zeichnung (DXF) exportieren (Direktpfad)",
        }
    }

    pub const fn window_title_en(self) -> &'static str {
        match self {
            Self::Step => "Export STEP (Direct Path)",
            Self::Iges => "Export IGES (Direct Path)",
            Self::Stl => "Export STL (Direct Path)",
            Self::Brep => "Export BREP (Direct Path)",
            Self::Obj => "Export OBJ (Direct Path)",
            Self::Gltf => "Export glTF (Direct Path)",
            Self::ThreeMf => "Export 3MF (Direct Path)",
            Self::Urdf => "Export URDF (Direct Path)",
            Self::BomCsv => "Export BOM CSV (Direct Path)",
            Self::DrawingSvg => "Export Drawing SVG (Direct Path)",
            Self::DrawingPdf => "Export Drawing PDF (Direct Path)",
            Self::DrawingDxf => "Export Drawing DXF (Direct Path)",
        }
    }

    pub const fn confirm_label_de(self) -> &'static str {
        "Exportieren"
    }

    pub const fn confirm_label_en(self) -> &'static str {
        "Export"
    }

    pub const fn default_extension(self) -> &'static str {
        match self {
            Self::Step => "step",
            Self::Iges => "igs",
            Self::Stl => "stl",
            Self::Brep => "brep",
            Self::Obj => "obj",
            Self::Gltf => "gltf",
            Self::ThreeMf => "3mf",
            Self::Urdf => "urdf",
            Self::BomCsv => "csv",
            Self::DrawingSvg => "svg",
            Self::DrawingPdf => "pdf",
            Self::DrawingDxf => "dxf",
        }
    }

    pub fn matches_extension(self, ext_lower: &str) -> bool {
        match self {
            Self::Step => matches!(ext_lower, "step" | "stp"),
            Self::Iges => matches!(ext_lower, "iges" | "igs"),
            Self::Stl => ext_lower == "stl",
            Self::Brep => matches!(ext_lower, "brep" | "brp"),
            Self::Obj => ext_lower == "obj",
            Self::Gltf => matches!(ext_lower, "gltf" | "glb"),
            Self::ThreeMf => ext_lower == "3mf",
            Self::Urdf => ext_lower == "urdf",
            Self::BomCsv => ext_lower == "csv",
            Self::DrawingSvg => ext_lower == "svg",
            Self::DrawingPdf => ext_lower == "pdf",
            Self::DrawingDxf => ext_lower == "dxf",
        }
    }

    pub const fn filter_hint_de(self) -> &'static str {
        match self {
            Self::Step => "Exportformat: STEP (.step, .stp)",
            Self::Iges => "Exportformat: IGES (.igs, .iges)",
            Self::Stl => "Exportformat: STL Mesh (.stl)",
            Self::Brep => "Exportformat: OpenCASCADE BREP (.brep)",
            Self::Obj => "Exportformat: Wavefront OBJ (.obj)",
            Self::Gltf => "Exportformat: glTF 2.0 (.gltf, .glb)",
            Self::ThreeMf => "Exportformat: 3MF 3D-Druck (.3mf)",
            Self::Urdf => "Exportformat: Robotik URDF (.urdf)",
            Self::BomCsv => "Exportformat: Stückliste CSV (.csv)",
            Self::DrawingSvg => "Exportformat: 2D-Zeichnung SVG (.svg)",
            Self::DrawingPdf => "Exportformat: 2D-Zeichnung PDF (.pdf)",
            Self::DrawingDxf => "Exportformat: 2D-Zeichnung DXF (.dxf)",
        }
    }

    pub const fn filter_hint_en(self) -> &'static str {
        match self {
            Self::Step => "Export format: STEP (.step, .stp)",
            Self::Iges => "Export format: IGES (.igs, .iges)",
            Self::Stl => "Export format: STL Mesh (.stl)",
            Self::Brep => "Export format: OpenCASCADE BREP (.brep)",
            Self::Obj => "Export format: Wavefront OBJ (.obj)",
            Self::Gltf => "Export format: glTF 2.0 (.gltf, .glb)",
            Self::ThreeMf => "Export format: 3MF 3D Print (.3mf)",
            Self::Urdf => "Export format: Robotics URDF (.urdf)",
            Self::BomCsv => "Export format: Bill of Materials CSV (.csv)",
            Self::DrawingSvg => "Export format: 2D Drawing SVG (.svg)",
            Self::DrawingPdf => "Export format: 2D Drawing PDF (.pdf)",
            Self::DrawingDxf => "Export format: 2D Drawing DXF (.dxf)",
        }
    }
}

/// Operation mode for the built-in fallback file-path dialog when no native OS file portal is
/// available (e.g. minimal Linux/Wayland/headless environments).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(dead_code)]
pub enum FallbackFileDialogMode {
    #[default]
    OpenAny,
    OpenProject,
    ImportCad,
    SaveHcad,
    SaveProject,
}

#[allow(dead_code)]
impl FallbackFileDialogMode {
    pub const fn is_save(self) -> bool {
        matches!(self, Self::SaveHcad | Self::SaveProject)
    }

    pub const fn window_title_de(self) -> &'static str {
        if self.is_save() {
            "Datei speichern (Direktpfad)"
        } else {
            "Datei öffnen (Direktpfad)"
        }
    }

    pub const fn window_title_en(self) -> &'static str {
        if self.is_save() {
            "Save File (Direct Path)"
        } else {
            "Open File (Direct Path)"
        }
    }

    pub const fn confirm_label_de(self) -> &'static str {
        if self.is_save() {
            "Speichern"
        } else {
            "Öffnen"
        }
    }

    pub const fn confirm_label_en(self) -> &'static str {
        if self.is_save() {
            "Save"
        } else {
            "Open"
        }
    }

    pub const fn default_extension(self) -> Option<&'static str> {
        match self {
            Self::SaveHcad => Some("hcad"),
            Self::SaveProject => Some("hcproj"),
            Self::OpenAny | Self::OpenProject | Self::ImportCad => None,
        }
    }

    pub fn matches_extension(self, ext_lower: &str) -> bool {
        match self {
            Self::OpenAny => matches!(
                ext_lower,
                "hcad"
                    | "hcpart"
                    | "hcproj"
                    | "hcasm"
                    | "hcdrw"
                    | "step"
                    | "stp"
                    | "iges"
                    | "igs"
                    | "brep"
                    | "brp"
                    | "stl"
            ),
            Self::OpenProject | Self::SaveProject => ext_lower == "hcproj",
            Self::ImportCad => {
                matches!(
                    ext_lower,
                    "step" | "stp" | "iges" | "igs" | "brep" | "brp" | "stl"
                )
            }
            Self::SaveHcad => matches!(ext_lower, "hcad" | "hcpart"),
        }
    }

    pub const fn filter_hint_de(self) -> &'static str {
        match self {
            Self::OpenAny => {
                "Unterstützte Dateien: .hcad, .hcproj, .hcasm, .hcdrw, .step, .stp, .iges, .brep, .stl"
            }
            Self::OpenProject | Self::SaveProject => "Projektpakete: .hcproj",
            Self::ImportCad => "CAD-Importformate: .step, .stp, .iges, .brep, .stl",
            Self::SaveHcad => "Bauteildateien: .hcad",
        }
    }

    pub const fn filter_hint_en(self) -> &'static str {
        match self {
            Self::OpenAny => {
                "Supported files: .hcad, .hcproj, .hcasm, .hcdrw, .step, .stp, .iges, .brep, .stl"
            }
            Self::OpenProject | Self::SaveProject => "Project packages: .hcproj",
            Self::ImportCad => "CAD import formats: .step, .stp, .iges, .brep, .stl",
            Self::SaveHcad => "Part files: .hcad",
        }
    }
}

/// Persistent UI state for the built-in German/English fallback file-path dialog.
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct FallbackFileDialogState {
    pub open: bool,
    pub mode: FallbackFileDialogMode,
    /// Optional dedicated export format (set via [`Self::open_for_export`]) overriding title,
    /// default extension, file filter, and `"Exportieren"` / `"Export"` button label.
    pub export_format: Option<FallbackExportFormat>,
    pub path_input: String,
    pub current_dir: PathBuf,
    pub notice_de: String,
    pub error_de: Option<String>,
}

impl Default for FallbackFileDialogState {
    fn default() -> Self {
        Self {
            open: false,
            mode: FallbackFileDialogMode::OpenAny,
            export_format: None,
            path_input: String::new(),
            current_dir: std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")),
            notice_de: "Nativer System-Dateidialog nicht verfügbar — Pfad direkt eingeben oder unten auswählen.".to_string(),
            error_de: None,
        }
    }
}

#[allow(dead_code)]
impl FallbackFileDialogState {
    /// Opens the fallback modal initialized for `mode`, optional `initial_path`, and explanation.
    pub fn open_for(
        &mut self,
        mode: FallbackFileDialogMode,
        initial_path: Option<&Path>,
        notice_de: Option<&str>,
    ) {
        self.open = true;
        self.mode = mode;
        self.export_format = None;
        self.error_de = None;
        if let Some(msg) = notice_de {
            self.notice_de = msg.to_string();
        } else if self.notice_de.trim().is_empty() {
            self.notice_de =
                "Nativer System-Dateidialog nicht verfügbar — Pfad direkt eingeben oder unten auswählen."
                    .to_string();
        }
        if let Some(p) = initial_path {
            if p.is_dir() {
                self.current_dir = p.to_path_buf();
                self.path_input.clear();
            } else {
                if let Some(parent) = p.parent().filter(|par| par.is_dir()) {
                    self.current_dir = parent.to_path_buf();
                }
                self.path_input = p.display().to_string();
            }
        }
        if !self.current_dir.is_dir() {
            self.current_dir = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
        }
    }

    /// Opens the fallback modal specifically configured for exporting in `format` (`STEP`, `STL`,
    /// `IGES`, `BREP`, `OBJ`, `glTF`, `3MF`, `URDF`, `BOM CSV`, `SVG`, `PDF`, `DXF`).
    pub fn open_for_export(
        &mut self,
        format: FallbackExportFormat,
        initial_path: Option<&Path>,
        notice_de: Option<&str>,
    ) {
        self.open_for(FallbackFileDialogMode::SaveHcad, initial_path, notice_de);
        self.export_format = Some(format);
    }

    /// Returns the active [`FallbackExportFormat`] when opened via [`Self::open_for_export`].
    pub const fn active_export_format(&self) -> Option<FallbackExportFormat> {
        self.export_format
    }

    pub const fn is_save_like(&self) -> bool {
        self.export_format.is_some() || self.mode.is_save()
    }

    pub const fn effective_default_extension(&self) -> Option<&'static str> {
        match self.export_format {
            Some(fmt) => Some(fmt.default_extension()),
            None => self.mode.default_extension(),
        }
    }

    pub fn effective_matches_extension(&self, ext_lower: &str) -> bool {
        match self.export_format {
            Some(fmt) => fmt.matches_extension(ext_lower),
            None => self.mode.matches_extension(ext_lower),
        }
    }

    pub fn effective_window_title(&self) -> &'static str {
        match self.export_format {
            Some(fmt) => t(fmt.window_title_de(), fmt.window_title_en()),
            None => t(self.mode.window_title_de(), self.mode.window_title_en()),
        }
    }

    pub fn effective_confirm_label(&self) -> &'static str {
        match self.export_format {
            Some(fmt) => t(fmt.confirm_label_de(), fmt.confirm_label_en()),
            None => t(self.mode.confirm_label_de(), self.mode.confirm_label_en()),
        }
    }

    pub fn effective_filter_hint(&self) -> &'static str {
        match self.export_format {
            Some(fmt) => t(fmt.filter_hint_de(), fmt.filter_hint_en()),
            None => t(self.mode.filter_hint_de(), self.mode.filter_hint_en()),
        }
    }
}

/// Outcome returned by [`draw_fallback_file_path_modal`].
#[derive(Debug, Clone, PartialEq, Eq, Default)]
#[allow(dead_code)]
pub enum FallbackFileDialogChoice {
    #[default]
    None,
    Confirmed(PathBuf),
    Cancelled,
}

fn is_cad_examples_dir(dir: &Path) -> bool {
    if !dir.is_dir() {
        return false;
    }
    let Ok(entries) = std::fs::read_dir(dir) else {
        return false;
    };
    for entry in entries.flatten() {
        let p = entry.path();
        if !p.is_file() {
            continue;
        }
        if let Some(ext) = p.extension().and_then(|e| e.to_str()) {
            let ext_lower = ext.to_ascii_lowercase();
            if matches!(
                ext_lower.as_str(),
                "hcad" | "hcpart" | "hcasm" | "hcproj" | "hcdrw" | "step" | "stp" | "stl"
            ) {
                return true;
            }
        }
    }
    false
}

/// Resolves the Hainbuch CAD `examples/` directory independently of working directory (`cwd`),
/// skipping empty Cargo build output folders (`target/*/examples`) by verifying CAD example files:
/// 1. Relative to `exe_path` (`exe_dir/examples`, macOS `.app/Contents/Resources/examples`,
///    and up to 6 ancestor directories covering `target/release`, `target/release/build/...`, `/usr/bin`)
/// 2. Standard Linux/macOS install directories (`/usr/share/hainbuch-cad/examples`,
///    `/usr/local/share/hainbuch-cad/examples`, `/opt/hainbuch-cad/examples`)
/// 3. Compile-time workspace dev fallback (`CARGO_MANIFEST_DIR/../../examples`)
/// 4. Explicit `cwd` fallback (`cwd/examples`, `cwd/../examples`) ONLY as last resort.
pub fn resolve_examples_dir_from(exe_path: Option<&Path>, cwd: Option<&Path>) -> Option<PathBuf> {
    let mut candidates: Vec<PathBuf> = Vec::new();

    if let Some(exe) = exe_path {
        if let Some(exe_dir) = exe.parent() {
            candidates.push(exe_dir.join("examples"));
            // macOS app bundle: Foo.app/Contents/MacOS/hainbuch-cad -> Foo.app/Contents/Resources/examples
            if let Some(contents_dir) = exe_dir.parent() {
                candidates.push(contents_dir.join("Resources").join("examples"));
            }
            let mut cur = exe_dir.parent();
            for _ in 0..6 {
                if let Some(dir) = cur {
                    candidates.push(dir.join("examples"));
                    cur = dir.parent();
                }
            }
        }
    }

    for sys_dir in [
        "/usr/share/hainbuch-cad/examples",
        "/usr/local/share/hainbuch-cad/examples",
        "/opt/hainbuch-cad/examples",
    ] {
        candidates.push(PathBuf::from(sys_dir));
    }

    if let Some(manifest_dir) = option_env!("CARGO_MANIFEST_DIR") {
        candidates.push(Path::new(manifest_dir).join("../../examples"));
    }

    if let Some(dir) = cwd {
        candidates.push(dir.join("examples"));
        if let Some(parent) = dir.parent() {
            candidates.push(parent.join("examples"));
        }
    }

    candidates.into_iter().find(|p| is_cad_examples_dir(p))
}

/// Shared CWD-independent resolver for the Hainbuch CAD `examples/` directory.
pub fn resolve_examples_dir() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok();
    let cwd = std::env::current_dir().ok();
    resolve_examples_dir_from(exe.as_deref(), cwd.as_deref())
}

fn resolve_home_dir() -> Option<PathBuf> {
    std::env::var_os("HOME")
        .or_else(|| std::env::var_os("USERPROFILE"))
        .map(PathBuf::from)
        .filter(|p| p.is_dir())
}

fn validate_fallback_file_path(
    is_save: bool,
    default_ext: Option<&str>,
    current_dir: &Path,
    raw_input: &str,
) -> Result<Result<PathBuf, PathBuf>, String> {
    let trimmed = raw_input.trim();
    if trimmed.is_empty() {
        return Err(t(
            "Bitte einen Dateipfad eingeben oder unten aus der Liste auswählen.",
            "Please enter a file path or select one from the list below.",
        )
        .to_string());
    }
    let raw_path = PathBuf::from(trimmed);
    let mut resolved = if raw_path.is_absolute() {
        raw_path
    } else {
        current_dir.join(raw_path)
    };

    if !is_save {
        if resolved.is_dir() {
            // Signal directory navigation cleanly instead of failing.
            return Ok(Err(resolved));
        }
        if !resolved.exists() {
            return Err(format!(
                "{}: {}",
                t("Datei nicht gefunden", "File not found"),
                resolved.display()
            ));
        }
        return Ok(Ok(resolved));
    }

    if resolved.is_dir() {
        return Err(t(
            "Der angegebene Pfad ist ein Ordner — bitte einen Dateinamen anhängen.",
            "The specified path is a directory — please append a file name.",
        )
        .to_string());
    }
    if resolved.extension().is_none() {
        if let Some(ext) = default_ext {
            resolved.set_extension(ext);
        }
    }
    if let Some(parent) = resolved.parent() {
        if !parent.as_os_str().is_empty() && !parent.is_dir() {
            return Err(format!(
                "{}: {}",
                t(
                    "Zielordner existiert nicht",
                    "Target directory does not exist"
                ),
                parent.display()
            ));
        }
    }
    Ok(Ok(resolved))
}

/// Renders the built-in German/English fallback file-path modal (`"Datei öffnen (Direktpfad)"` /
/// `"Datei speichern (Direktpfad)"` / `"STEP exportieren (Direktpfad)"` etc.) for environments
/// where native system file portals are unavailable or declined.
#[allow(dead_code)]
pub fn draw_fallback_file_path_modal(
    ctx: &egui::Context,
    state: &mut FallbackFileDialogState,
) -> FallbackFileDialogChoice {
    if !state.open {
        return FallbackFileDialogChoice::None;
    }

    let tk = active_theme_tokens();
    let mut choice = FallbackFileDialogChoice::None;
    let mut submit_requested = false;
    let mut cancel_requested = ctx.input(|i| i.key_pressed(egui::Key::Escape));

    let mut entries: Vec<(bool, String, PathBuf)> = Vec::new();
    if let Ok(rd) = std::fs::read_dir(&state.current_dir) {
        for ent in rd.flatten() {
            let path = ent.path();
            let name = ent.file_name().to_string_lossy().to_string();
            if name.starts_with('.') {
                continue;
            }
            let is_dir = path.is_dir();
            if is_dir {
                entries.push((true, name, path));
            } else {
                let ext = path
                    .extension()
                    .and_then(|e| e.to_str())
                    .map(|e| e.to_ascii_lowercase())
                    .unwrap_or_default();
                if state.effective_matches_extension(&ext) {
                    entries.push((false, name, path));
                }
            }
        }
    }
    entries.sort_by(|a, b| {
        b.0.cmp(&a.0)
            .then_with(|| a.1.to_ascii_lowercase().cmp(&b.1.to_ascii_lowercase()))
    });

    let win_title = state.effective_window_title();
    let confirm_lbl = state.effective_confirm_label();
    let filter_hint = state.effective_filter_hint();

    egui::Window::new(win_title)
        .collapsible(false)
        .resizable(true)
        .default_width(560.0)
        .min_width(420.0)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ctx, |ui| {
            let notice = if state.notice_de.trim().is_empty() {
                t(
                    "Nativer System-Dateidialog nicht verfügbar — Pfad direkt eingeben oder unten auswählen.",
                    "Native system file dialog unavailable — enter a path directly or pick below.",
                )
            } else {
                state.notice_de.as_str()
            };
            egui::Frame::NONE
                .fill(tk.info_bg)
                .stroke(egui::Stroke::new(1.0_f32, tk.accent_info))
                .corner_radius(egui::CornerRadius::same(4))
                .inner_margin(egui::Margin::symmetric(8, 5))
                .show(ui, |ui| {
                    ui.label(RichText::new(notice).small().color(tk.text_primary));
                });

            ui.add_space(6.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(t("Schnellzugriff:", "Quick access:"))
                        .small()
                        .strong()
                        .color(tk.text_secondary),
                );
                if ui.small_button(t("Beispiele", "Examples")).clicked() {
                    if let Some(ex_dir) = resolve_examples_dir() {
                        state.current_dir = ex_dir;
                        state.error_de = None;
                    } else {
                        state.error_de = Some(
                            t(
                                "Ordner 'examples' wurde nicht gefunden.",
                                "Directory 'examples' could not be found.",
                            )
                            .to_string(),
                        );
                    }
                }
                if ui.small_button("Home").clicked() {
                    if let Some(home) = resolve_home_dir() {
                        state.current_dir = home;
                        state.error_de = None;
                    } else {
                        state.error_de = Some(
                            t(
                                "Benutzer-Home-Verzeichnis konnte nicht ermittelt werden.",
                                "Could not determine user home directory.",
                            )
                            .to_string(),
                        );
                    }
                }
                let has_parent = state.current_dir.parent().is_some();
                if ui
                    .add_enabled(
                        has_parent,
                        egui::Button::new(t("Übergeordneter Ordner", "Parent Folder")).small(),
                    )
                    .clicked()
                {
                    if let Some(parent) = state.current_dir.parent().map(|p| p.to_path_buf()) {
                        state.current_dir = parent;
                        state.error_de = None;
                    }
                }
            });

            ui.add_space(3.0);
            let cur_dir_str = state.current_dir.display().to_string();
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(t("Ordner:", "Folder:"))
                        .small()
                        .strong()
                        .color(tk.text_secondary),
                );
                ui.add(
                    egui::Label::new(RichText::new(&cur_dir_str).small().color(tk.text_primary))
                        .truncate(),
                )
                .on_hover_text(&cur_dir_str);
            });
            ui.label(
                RichText::new(filter_hint)
                    .small()
                    .color(tk.text_muted),
            );
            ui.add_space(4.0);

            let mut navigate_dir: Option<PathBuf> = None;
            egui::Frame::NONE
                .fill(tk.panel_bg)
                .stroke(egui::Stroke::new(1.0_f32, tk.border))
                .corner_radius(egui::CornerRadius::same(4))
                .inner_margin(egui::Margin::same(4))
                .show(ui, |ui| {
                    egui::ScrollArea::vertical()
                        .id_salt("fallback_file_dialog_entries_scroll")
                        .max_height(210.0)
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            if entries.is_empty() {
                                ui.label(
                                    RichText::new(t(
                                        "(Keine Unterordner oder passenden CAD-Dateien in diesem Verzeichnis)",
                                        "(No subdirectories or matching CAD files in this folder)",
                                    ))
                                    .small()
                                    .color(tk.text_muted),
                                );
                                return;
                            }
                            for (is_dir, name, path) in &entries {
                                if *is_dir {
                                    let lbl = RichText::new(format!("[DIR] {name}"))
                                        .small()
                                        .strong()
                                        .color(tk.accent_info);
                                    if ui
                                        .selectable_label(false, lbl)
                                        .on_hover_text(format!(
                                            "{}: {}",
                                            t("Ordner öffnen", "Open folder"),
                                            path.display()
                                        ))
                                        .clicked()
                                    {
                                        navigate_dir = Some(path.clone());
                                    }
                                } else {
                                    let path_str = path.display().to_string();
                                    let is_selected = state.path_input.trim() == path_str;
                                    let lbl = RichText::new(name).small().color(tk.text_primary);
                                    let resp = ui
                                        .selectable_label(is_selected, lbl)
                                        .on_hover_text(format!(
                                            "{}\n{}: {}",
                                            path.display(),
                                            t(
                                                "Klick: Pfad übernehmen | Doppelklick",
                                                "Click: select path | Double-click",
                                            ),
                                            confirm_lbl
                                        ));
                                    if resp.double_clicked() {
                                        state.path_input = path_str;
                                        state.error_de = None;
                                        submit_requested = true;
                                    } else if resp.clicked() {
                                        state.path_input = path_str;
                                        state.error_de = None;
                                    }
                                }
                            }
                        });
                });

            if let Some(dir) = navigate_dir {
                state.current_dir = dir;
                state.error_de = None;
            }

            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(t("Pfad:", "Path:"))
                        .small()
                        .strong()
                        .color(tk.text_primary),
                );
                let edit_resp = ui.add_sized(
                    [(ui.available_width() - 4.0).max(160.0), 22.0],
                    egui::TextEdit::singleline(&mut state.path_input).hint_text(t(
                        "Dateipfad eingeben (z.B. examples/spannflansch_dn110.hcad)",
                        "Enter file path (e.g. examples/spannflansch_dn110.hcad)",
                    )),
                );
                if edit_resp.changed() {
                    state.error_de = None;
                }
                if edit_resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                    submit_requested = true;
                }
            });

            if let Some(ref err) = state.error_de {
                ui.add_space(4.0);
                egui::Frame::NONE
                    .fill(tk.error_bg)
                    .stroke(egui::Stroke::new(1.0_f32, tk.accent_primary))
                    .corner_radius(egui::CornerRadius::same(3))
                    .inner_margin(egui::Margin::symmetric(6, 4))
                    .show(ui, |ui| {
                        ui.label(RichText::new(err).small().strong().color(tk.accent_primary));
                    });
            }

            ui.add_space(8.0);
            ui.horizontal(|ui| {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button(t("Abbrechen", "Cancel")).clicked() {
                        cancel_requested = true;
                    }
                    if ui
                        .button(
                            RichText::new(confirm_lbl)
                                .strong()
                                .color(tk.accent_success),
                        )
                        .clicked()
                    {
                        submit_requested = true;
                    }
                });
            });
        });

    if cancel_requested {
        state.open = false;
        state.error_de = None;
        choice = FallbackFileDialogChoice::Cancelled;
    } else if submit_requested {
        match validate_fallback_file_path(
            state.is_save_like(),
            state.effective_default_extension(),
            &state.current_dir,
            &state.path_input,
        ) {
            Ok(Ok(path)) => {
                state.open = false;
                state.error_de = None;
                choice = FallbackFileDialogChoice::Confirmed(path);
            }
            Ok(Err(dir)) => {
                state.current_dir = dir;
                state.error_de = None;
            }
            Err(msg) => {
                state.error_de = Some(msg);
            }
        }
    }

    choice
}

#[allow(clippy::too_many_arguments)]
pub fn draw_dialogs(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    camera: &mut OrbitCamera,
    new_view_name: &mut String,
    tool: ViewportTool,
    measure_picks: &mut Vec<MeasurePick>,
    show_mass_modal: &mut bool,
    mass_dialog_state: &mut MassPropsDialogState,
    show_profiler_modal: &mut bool,
    show_featureworks_modal: &mut bool,
    featureworks_report: Option<&FeatureWorksReport>,
    featureworks_status: FeatureWorksDialogStatus<'_>,
    show_library_modal: &mut bool,
    show_view_popup: &mut bool,
    show_shortcuts_modal: &mut bool,
    show_about_modal: &mut bool,
    show_recovery_prompt: &mut bool,
    show_unsaved_close_confirm: &mut bool,
) -> DialogAction {
    let tk = active_theme_tokens();
    let mut action = DialogAction::None;

    let unit = active_unit_system();
    if tool == ViewportTool::Measure {
        egui::Window::new(format!(
            "{} ({})",
            t("Messen", "Measure"),
            unit.short_code()
        ))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::LEFT_BOTTOM, Vec2::new(305.0, -38.0))
        .show(ctx, |ui| {
            if measure_picks.is_empty() {
                ui.label(t(
                    "Klicke 1 oder 2 Flächen/Kanten im 3D-Viewport.",
                    "Click 1 or 2 faces/edges in the 3D viewport.",
                ));
            } else {
                for (i, pick) in measure_picks.iter().enumerate() {
                    ui.label(
                        RichText::new(format!("{}. {} - {}", i + 1, pick.label, pick.extra))
                            .strong(),
                    );
                }
                if measure_picks.len() == 2 {
                    let (delta, dist_mm) =
                        measure_picks_delta_mm(&measure_picks[0], &measure_picks[1]);
                    ui.separator();
                    ui.label(
                        RichText::new(format!(
                            "{}: {}",
                            t("Abstand", "Distance"),
                            unit.format_length_measure(dist_mm)
                        ))
                        .size(15.0)
                        .strong()
                        .color(tk.accent_info),
                    );
                    ui.label(format!(
                        "dX: {}   dY: {}   dZ: {}",
                        unit.format_length_measure(delta[0].abs()),
                        unit.format_length_measure(delta[1].abs()),
                        unit.format_length_measure(delta[2].abs())
                    ));
                    let has_legacy = measure_picks
                        .iter()
                        .any(|p| p.precision == PickPrecision::LegacyWorldF32);
                    let far_origin = measure_picks.iter().any(|p| {
                        p.point_mm_f64
                            .iter()
                            .any(|c| c.is_finite() && c.abs() > 1_000.0)
                    });
                    if has_legacy && far_origin {
                        ui.label(
                            RichText::new(t(
                                "Hinweis: Legacy-f32-Mesh — keine Submikrometer-Garantie bei großer Weltkoordinate.",
                                "Note: Legacy f32 mesh — sub-micron accuracy not guaranteed at large world coordinates.",
                            ))
                            .small()
                            .color(tk.accent_warning),
                        );
                    }
                }
                if ui.small_button(t("Zurücksetzen", "Reset")).clicked() {
                    measure_picks.clear();
                }
            }
        });
    }

    if *show_mass_modal {
        let mut open = *show_mass_modal;
        egui::Window::new(t("Masseneigenschaften", "Mass Properties"))
            .open(&mut open)
            .default_width(480.0)
            .resizable(true)
            .show(ctx, |ui| {
                let mp = ctrl.mass_props;
                let linked_drift = ctrl.linked_source_drift_info();
                let mat_verified = ctrl.doc.has_verified_material() && linked_drift.is_none();
                let verified_mass_kg = ctrl.verified_mass_kg();
                let prov = ctrl.doc.material_provenance_effective();
                egui::ScrollArea::vertical()
                    .max_height(560.0)
                    .show(ui, |ui| {
                        if mat_verified {
                            ui.label(
                                RichText::new(format!(
                                    "{} [{:?}]",
                                    ctrl.doc.material_display_name(),
                                    ctrl.doc.material_status
                                ))
                                .strong()
                                .color(tk.text_primary),
                            );
                            if !prov.source_detail.is_empty() {
                                ui.label(
                                    RichText::new(&prov.source_detail)
                                        .small()
                                        .color(tk.text_muted),
                                );
                            }
                        } else {
                            egui::Frame::NONE
                                .fill(tk.error_bg)
                                .stroke(egui::Stroke::new(1.2_f32, tk.accent_primary))
                                .corner_radius(egui::CornerRadius::same(4))
                                .inner_margin(egui::Margin::symmetric(8, 5))
                                .show(ui, |ui| {
                                    if let Some(ref drift) = linked_drift {
                                        ui.colored_label(
                                            tk.accent_primary,
                                            RichText::new(
                                                "DRIFT: Verknuepfte CAD-Quelle geaendert (NOT_VERIFIED)",
                                            )
                                            .strong(),
                                        );
                                        ui.label(
                                            RichText::new(format!("Ursache: {}", drift.reason))
                                                .small()
                                                .color(tk.text_primary),
                                        );
                                        if let Some(ref live_sha) = drift.live_source_sha256 {
                                            let old_sha = drift
                                                .recorded_source_sha256
                                                .as_deref()
                                                .map(|s| &s[..s.len().min(12)])
                                                .unwrap_or("ungebunden");
                                            let live_short = &live_sha[..live_sha.len().min(12)];
                                            ui.label(
                                                RichText::new(format!(
                                                    "SHA-256: alt {old_sha} -> live {live_short}"
                                                ))
                                                .small()
                                                .color(tk.text_muted),
                                            );
                                        }
                                        if let Some(live_mat) = drift.detected_live_material {
                                            ui.label(
                                                RichText::new(format!(
                                                    "Erkanntes Live-Material: {}",
                                                    live_mat.name()
                                                ))
                                                .small()
                                                .color(tk.text_primary),
                                            );
                                        }
                                    }
                                    ui.colored_label(
                                        tk.accent_primary,
                                        RichText::new(
                                            "Material: UNBEKANNT / nicht zugeordnet — Masse nicht verifiziert",
                                        )
                                        .strong(),
                                    );
                                    if !prov.source_detail.is_empty() {
                                        ui.label(
                                            RichText::new(&prov.source_detail)
                                                .small()
                                                .color(tk.text_primary),
                                        );
                                    }
                                    if let Some(ref rej) = prov.sidecar_rejection_reason {
                                        ui.colored_label(
                                            tk.accent_primary,
                                            RichText::new(format!("Sidecar abgelehnt: {rej}"))
                                                .small(),
                                        );
                                    }
                                });
                        }
                        if let Some(ref rej) = prov.sidecar_rejection_reason {
                            if mat_verified {
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(format!("Sidecar-Hinweis: {rej}")).small(),
                                );
                            }
                        }
                        ui.separator();
                        egui::Grid::new("mass_props_basic_grid")
                            .striped(true)
                            .spacing([12.0, 3.0])
                            .show(ui, |ui| {
                                ui.strong(t("Masse:", "Mass:"));
                                if let Some(kg) = verified_mass_kg {
                                    ui.label(unit.format_mass_grams(kg * 1000.0));
                                } else {
                                    ui.colored_label(
                                        tk.accent_primary,
                                        RichText::new(
                                            "Masse nicht verifiziert (Werkstoff unbekannt)",
                                        )
                                        .strong(),
                                    );
                                }
                                ui.end_row();
                                ui.strong(t("Volumen:", "Volume:"));
                                ui.label(unit.format_volume_mm3(mp.volume_mm3));
                                ui.end_row();
                                ui.strong(t("Oberfläche:", "Surface Area:"));
                                ui.label(unit.format_area_mm2(mp.surface_area_mm2));
                                ui.end_row();
                                ui.strong(t("Schwerpunkt:", "Center of Mass:"));
                                ui.label(format!(
                                    "({}, {}, {})",
                                    unit.format_length(mp.center_of_mass[0]),
                                    unit.format_length(mp.center_of_mass[1]),
                                    unit.format_length(mp.center_of_mass[2])
                                ));
                                ui.end_row();
                                ui.strong(t("Hüllquader:", "Bounding Box:"));
                                ui.label(format!(
                                    "{} x {} x {}",
                                    unit.format_length(mp.bbox_max[0] - mp.bbox_min[0]),
                                    unit.format_length(mp.bbox_max[1] - mp.bbox_min[1]),
                                    unit.format_length(mp.bbox_max[2] - mp.bbox_min[2]),
                                ));
                                ui.end_row();
                                ui.strong("Topologie:");
                                ui.label(format!(
                                    "{} Körper, {} Flächen, {} Kanten",
                                    mp.num_solids, mp.num_faces, mp.num_edges
                                ));
                                ui.end_row();
                            });

                        ui.add_space(6.0);
                        ui.separator();

                        // 1. Mass Inertia Tensor & Principal Moments
                        egui::CollapsingHeader::new(
                            RichText::new("Trägheits-Tensor (kg*mm^2) & Hauptträgheitsmomente")
                                .strong()
                                .color(tk.text_primary),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            if !mat_verified {
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(
                                        "NOT_VERIFIED — Werkstoff unbekannt. Bitte zuerst Werkstoff manuell zuweisen.",
                                    )
                                    .small()
                                    .strong(),
                                );
                            } else if let Some(ref tensor) = ctrl.inertia_tensor {
                                let density = ctrl.doc.material.density_g_cm3();
                                if tensor.valid {
                                    let mi = tensor.mass_inertia_kg_mm2(density);
                                    let rg = tensor.radii_of_gyration_mm(mp.volume_mm3);
                                    egui::Grid::new("mass_props_inertia_grid")
                                        .striped(true)
                                        .spacing([12.0, 3.0])
                                        .show(ui, |ui| {
                                            ui.strong("Ixx / Iyy / Izz:");
                                            ui.label(format!(
                                                "{:.3} / {:.3} / {:.3} kg*mm^2",
                                                mi.ixx, mi.iyy, mi.izz
                                            ));
                                            ui.end_row();
                                            ui.strong("Ixy / Ixz / Iyz:");
                                            ui.label(format!(
                                                "{:.3} / {:.3} / {:.3} kg*mm^2",
                                                mi.ixy, mi.ixz, mi.iyz
                                            ));
                                            ui.end_row();
                                            ui.strong("Hauptmomente (I1, I2, I3):");
                                            ui.label(format!(
                                                "{:.3} / {:.3} / {:.3} kg*mm^2",
                                                mi.i1, mi.i2, mi.i3
                                            ));
                                            ui.end_row();
                                            ui.strong("Trägheitsradien (r1, r2, r3):");
                                            ui.label(format!(
                                                "{:.2} / {:.2} / {:.2} mm",
                                                rg[0], rg[1], rg[2]
                                            ));
                                            ui.end_row();
                                        });
                                } else {
                                    ui.label(
                                        RichText::new("Trägheits-Tensor nicht verfügbar (leerer oder ungültiger Körper).")
                                            .small()
                                            .color(tk.text_muted),
                                    );
                                }
                            } else {
                                ui.label(
                                    RichText::new("Kein 3D-Volumenkörper für Trägheits-Tensor vorhanden.")
                                        .small()
                                        .color(tk.text_muted),
                                );
                            }
                        });

                        ui.add_space(6.0);
                        ui.separator();

                        // 2. Interactive ISO 1940-1 Dynamic Rotor Balancing Calculator
                        egui::CollapsingHeader::new(
                            RichText::new("ISO 1940-1 Wuchtgüte-Rechner (Dynamische Auswuchtung)")
                                .strong()
                                .color(tk.text_primary),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            ui.horizontal_wrapped(|ui| {
                                ui.label("Drehachse:");
                                egui::ComboBox::from_id_salt("mass_bal_axis_cb")
                                    .selected_text(mass_dialog_state.balancing_axis.label())
                                    .width(48.0)
                                    .show_ui(ui, |ui| {
                                        for ax in [BalancingAxis::X, BalancingAxis::Y, BalancingAxis::Z]
                                        {
                                            ui.selectable_value(
                                                &mut mass_dialog_state.balancing_axis,
                                                ax,
                                                ax.label(),
                                            );
                                        }
                                    });
                                ui.label("Drehzahl:");
                                ui.add(
                                    egui::DragValue::new(&mut mass_dialog_state.balancing_rpm)
                                        .speed(50.0)
                                        .range(100.0..=25_000.0)
                                        .suffix(" 1/min"),
                                );
                                ui.label("Zielgrad:");
                                egui::ComboBox::from_id_salt("mass_bal_grade_cb")
                                    .selected_text(mass_dialog_state.balancing_grade.label())
                                    .width(68.0)
                                    .show_ui(ui, |ui| {
                                        for g in ALL_ISO1940_GRADES {
                                            ui.selectable_value(
                                                &mut mass_dialog_state.balancing_grade,
                                                g,
                                                g.label(),
                                            );
                                        }
                                    });
                            });

                            if !mat_verified {
                                ui.add_space(4.0);
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(
                                        "[NOT_VERIFIED] ISO 1940-1 Auswuchtung gesperrt — Werkstoff UNBEKANNT / nicht zugeordnet.",
                                    )
                                    .strong(),
                                );
                            } else if let Some(ref tensor) = ctrl.inertia_tensor {
                                let density = ctrl.doc.material.density_g_cm3();
                                let rep = compute_balancing_report(
                                    &mp,
                                    tensor,
                                    density,
                                    mass_dialog_state.balancing_axis,
                                    [0.0, 0.0, 0.0],
                                    mass_dialog_state.balancing_rpm,
                                    mass_dialog_state.balancing_grade,
                                    None,
                                );
                                ui.add_space(4.0);
                                ui.horizontal(|ui| {
                                    let (badge_txt, badge_col) = if rep.passed {
                                        ("OK", tk.accent_success)
                                    } else {
                                        ("FAIL", tk.accent_primary)
                                    };
                                    ui.label(
                                        RichText::new(format!("[{badge_txt}]"))
                                            .strong()
                                            .color(badge_col),
                                    );
                                    ui.label(
                                        RichText::new(format!(
                                            "Erreichter Grad: {} (Ziel: {} <= {:.1} mm/s)",
                                            rep.achieved_grade,
                                            rep.target_grade.label(),
                                            rep.target_grade.max_mm_s()
                                        ))
                                        .strong()
                                        .color(tk.text_primary),
                                    );
                                });
                                egui::Grid::new("mass_props_balancing_grid")
                                    .striped(true)
                                    .spacing([12.0, 3.0])
                                    .show(ui, |ui| {
                                        ui.strong("Exzentrizität e:");
                                        ui.label(format!(
                                            "{:.2} um (zul.: {:.2} um)",
                                            rep.eccentricity_um, rep.permissible_eccentricity_um
                                        ));
                                        ui.end_row();
                                        ui.strong("Unwucht U = m*e:");
                                        ui.label(format!(
                                            "{:.2} g*mm (zul.: {:.2} g*mm)",
                                            rep.static_unbalance_g_mm,
                                            rep.permissible_unbalance_g_mm
                                        ));
                                        ui.end_row();
                                        ui.strong("Wuchtgeschw. G:");
                                        ui.label(format!(
                                            "{:.3} mm/s (omega = {:.1} rad/s)",
                                            rep.g_value_mm_s, rep.omega_rad_s
                                        ));
                                        ui.end_row();
                                        ui.strong("Korrekturmasse:");
                                        ui.label(format!(
                                            "{:.3} g bei R = {:.1} mm (Winkel {:.1} deg)",
                                            rep.correction_mass_g,
                                            rep.correction_radius_mm,
                                            rep.correction_angle_deg
                                        ));
                                        ui.end_row();
                                        ui.strong("Fliehkraft Fu:");
                                        ui.label(format!(
                                            "{:.2} N | Polares J = {:.3} kg*mm^2 | Kippwinkel {:.2} deg",
                                            rep.centrifugal_unbalance_force_n,
                                            rep.polar_inertia_kg_mm2,
                                            rep.dynamic_principal_axis_tilt_deg
                                        ));
                                        ui.end_row();
                                    });
                            } else {
                                ui.label(
                                    RichText::new("Kein 3D-Volumenkörper für Wuchtgüte-Berechnung vorhanden.")
                                        .small()
                                        .color(tk.text_muted),
                                );
                            }
                        });

                        ui.add_space(6.0);
                        ui.separator();

                        // 3. Mesh Quality Audit (RenderMesh)
                        egui::CollapsingHeader::new(
                            RichText::new(format!(
                                "Mesh-Qualitäts-Audit ({})",
                                ctrl.mesh_quality_preset.label_de()
                            ))
                            .strong()
                            .color(tk.text_primary),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            if let Some(ref mq) = ctrl.mesh_quality {
                                let (grade_lbl, grade_col) = mesh_quality_grade_badge(mq.grade);
                                ui.horizontal(|ui| {
                                    ui.strong("Bewertung:");
                                    ui.colored_label(
                                        grade_col,
                                        RichText::new(format!("[{grade_lbl}]")).strong(),
                                    );
                                    ui.separator();
                                    ui.strong("Watertight:");
                                    if mq.watertight {
                                        ui.colored_label(tk.accent_success, RichText::new("OK").strong());
                                    } else {
                                        ui.colored_label(
                                            tk.accent_primary,
                                            RichText::new("FAIL").strong(),
                                        );
                                    }
                                });
                                egui::Grid::new("mass_props_mesh_audit_grid")
                                    .striped(true)
                                    .spacing([12.0, 3.0])
                                    .show(ui, |ui| {
                                        ui.strong("Dreiecke / Vertices:");
                                        ui.label(format!(
                                            "{} Dreiecke | {} Vertices ({} verschweißt)",
                                            mq.triangle_count,
                                            mq.vertex_count,
                                            mq.unique_welded_vertices
                                        ));
                                        ui.end_row();
                                        ui.strong("Randkanten / Nicht-Mannigf.:");
                                        let edge_col = if mq.boundary_edge_count == 0
                                            && mq.non_manifold_edge_count == 0
                                        {
                                            tk.accent_success
                                        } else {
                                            tk.accent_primary
                                        };
                                        ui.colored_label(
                                            edge_col,
                                            format!(
                                                "{} Randkanten | {} Nicht-Mannigfaltig | {} Degeneriert",
                                                mq.boundary_edge_count,
                                                mq.non_manifold_edge_count,
                                                mq.degenerate_triangle_count
                                            ),
                                        );
                                        ui.end_row();
                                        ui.strong("Min-Winkel / Aspektverh.:");
                                        ui.label(format!(
                                            "Min {:.2} deg | Max-Aspekt {:.2} (Mittel {:.2})",
                                            mq.min_angle_deg,
                                            mq.max_aspect_ratio,
                                            mq.mean_aspect_ratio
                                        ));
                                        ui.end_row();
                                        ui.strong("B-Rep-Volumenfehler:");
                                        if let Some(err_pct) = mq.brep_volume_error_pct {
                                            let vol_col = if err_pct <= 0.5 {
                                                tk.accent_success
                                            } else if err_pct <= 2.0 {
                                                tk.accent_warning
                                            } else {
                                                tk.accent_primary
                                            };
                                            ui.colored_label(
                                                vol_col,
                                                format!("{err_pct:.3} %"),
                                            );
                                        } else {
                                            ui.label("-");
                                        }
                                        ui.end_row();
                                    });
                                for issue in &mq.issues {
                                    ui.colored_label(
                                        tk.accent_warning,
                                        RichText::new(format!("- {issue}")).small(),
                                    );
                                }
                            } else {
                                ui.label(
                                    RichText::new("Kein Dreiecks-Netz für Audit vorhanden.")
                                        .small()
                                        .color(tk.text_muted),
                                );
                            }
                        });
                    });
            });
        *show_mass_modal = open;
    }

    if *show_profiler_modal {
        let mut open = *show_profiler_modal;
        egui::Window::new("Leistungsbewertung (Feature-Rebuild-Profiler)")
            .open(&mut open)
            .default_width(490.0)
            .resizable(true)
            .show(ctx, |ui| {
                let total_ms = ctrl.rebuild_ms;
                let cached_cnt = ctrl.feature_timings.iter().filter(|t| t.from_cache).count();
                let live_cnt = ctrl.feature_timings.len().saturating_sub(cached_cnt);
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("Gesamtaufbauzeit: {total_ms:.2} ms"))
                            .strong()
                            .color(tk.text_primary),
                    );
                    ui.separator();
                    ui.label(
                        RichText::new(format!(
                            "{} Features ({live_cnt} neu, {cached_cnt} Cache)",
                            ctrl.feature_timings.len()
                        ))
                        .small()
                        .color(tk.text_muted),
                    );
                });
                ui.separator();

                if ctrl.feature_timings.is_empty() {
                    ui.label(
                        RichText::new("Keine Feature-Zeitdaten vorhanden.").color(tk.text_muted),
                    );
                } else {
                    let max_ms = ctrl
                        .feature_timings
                        .iter()
                        .map(|t| t.elapsed_ms)
                        .fold(0.1_f64, f64::max);
                    egui::ScrollArea::vertical()
                        .max_height(320.0)
                        .show(ui, |ui| {
                            egui::Grid::new("profiler_timings_grid")
                                .striped(true)
                                .spacing([8.0, 4.0])
                                .show(ui, |ui| {
                                    ui.strong("Feature");
                                    ui.strong("Zeitanteil");
                                    ui.strong("Dauer");
                                    ui.strong("Status");
                                    ui.strong("Topologie");
                                    ui.end_row();
                                    for ft in &ctrl.feature_timings {
                                        ui.label(format!("[{}] {}", ft.icon, ft.name));
                                        let frac = (ft.elapsed_ms / max_ms).clamp(0.0, 1.0) as f32;
                                        ui.add(
                                            egui::ProgressBar::new(frac)
                                                .fill(CAD_BLUE)
                                                .desired_width(120.0)
                                                .desired_height(12.0),
                                        );
                                        ui.label(format!("{:.2} ms", ft.elapsed_ms));
                                        if ft.from_cache {
                                            ui.colored_label(tk.accent_success, "[Cache]");
                                        } else {
                                            ui.colored_label(tk.accent_info, "Live");
                                        }
                                        ui.label(
                                            RichText::new(format!(
                                                "{} Fl. / {} K.",
                                                ft.face_count, ft.edge_count
                                            ))
                                            .small()
                                            .color(tk.text_muted),
                                        );
                                        ui.end_row();
                                    }
                                });
                        });
                }
            });
        *show_profiler_modal = open;
    }

    if *show_featureworks_modal {
        let mut open = *show_featureworks_modal;
        let has_report = featureworks_report.is_some();
        let is_stale = featureworks_status.is_report_stale(has_report);
        let is_current = featureworks_status.is_report_current(has_report);
        egui::Window::new("Hainbuch CAD Geometrieprüfung & Feature-Erkennung")
            .open(&mut open)
            .default_pos(egui::pos2(360.0, 72.0))
            .default_width(580.0)
            .resizable(true)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    let rescan_enabled = ctrl.solid.is_some()
                        && !ctrl.geometry_stale
                        && !featureworks_status.scan_running;
                    if ui
                        .add_enabled(
                            rescan_enabled,
                            egui::Button::new(
                                RichText::new("Neu analysieren")
                                    .strong()
                                    .color(if is_stale { tk.accent_primary } else { tk.text_primary }),
                            ),
                        )
                        .on_hover_text(
                            "Startet eine nicht-blockierende f64-B-Rep FeatureWorks-Analyse auf dem aktuellen Körper",
                        )
                        .clicked()
                    {
                        action = DialogAction::RunFeatureWorksScan;
                    }
                    if ui
                        .add_enabled(
                            ctrl.solid.is_some(),
                            egui::Button::new(
                                RichText::new("Geometrie heilen (Deep Heal)")
                                    .strong()
                                    .color(tk.accent_success),
                            ),
                        )
                        .on_hover_text(
                            "Führt die mehrstufige B-Rep Geometrieheilung als Feature aus und aktualisiert die Prüfung",
                        )
                        .clicked()
                    {
                        action = DialogAction::RunDeepHeal;
                    }
                });

                if featureworks_status.scan_running {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_info,
                            RichText::new(
                                "Analyse läuft im Hintergrund (f64 B-Rep Topologie) — UI bleibt reaktionsfähig...",
                            )
                            .small()
                            .strong(),
                        );
                    });
                } else if is_stale {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(
                                "VERALTET / STALE — Modell wurde seit dem letzten Scan geändert. Bearbeitung gesperrt!",
                            )
                            .small()
                            .strong(),
                        );
                        ui.label(
                            RichText::new(
                                "Bitte 'Neu analysieren' klicken, um die Feature-Erkennung auf dem aktuellen B-Rep-Stand zu aktualisieren.",
                            )
                            .small()
                            .color(tk.text_muted),
                        );
                    });
                } else if is_current {
                    if let Some(id) = featureworks_status.scan_identity {
                        let sha_short = &id.canonical_brep_sha256
                            [..id.canonical_brep_sha256.len().min(12)];
                        ui.label(
                            RichText::new(format!(
                                "Aktuell | Rev {} | {} Features | B-Rep {}... | UI-Submit: {:.2} ms | Analyse: {:.1} ms",
                                id.mesh_revision,
                                id.feature_count,
                                sha_short,
                                featureworks_status.last_submit_ms,
                                featureworks_status.last_compute_ms
                            ))
                            .small()
                            .color(tk.accent_success),
                        );
                    }
                } else if ctrl.solid.is_some() && !ctrl.geometry_stale {
                    ui.label(
                        RichText::new(
                            "Noch keine FeatureWorks-Analyse vorhanden — bitte 'Neu analysieren' klicken.",
                        )
                        .small()
                        .color(tk.text_muted),
                    );
                }

                if let Some(err) = featureworks_status.last_error {
                    let err_de = localize_error_message_de(err);
                    ui.colored_label(tk.accent_primary, RichText::new(format!("[!] {err_de}")).small());
                }

                // Honest Source-Geometry Provenance Banner (Faceted STL vs Neutral IGES/STEP vs Native)
                match &ctrl.doc.geometry_provenance {
                    GeometrySourceProvenance::NativeParametricBRep => {}
                    GeometrySourceProvenance::ImportedFacetedMesh {
                        format,
                        triangle_face_count,
                        format_limitations,
                        ..
                    } => {
                        egui::Frame::NONE
                            .fill(tk.error_bg)
                            .stroke(egui::Stroke::new(1.3_f32, tk.accent_primary))
                            .corner_radius(egui::CornerRadius::same(4))
                            .inner_margin(egui::Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!(
                                        "FacetedMeshNotAnalyticBRep — {} ({triangle_face_count} Dreiecksflächen, KEIN analytischer B-Rep)",
                                        format.label()
                                    ))
                                    .small()
                                    .strong(),
                                );
                                for lim in format_limitations {
                                    ui.label(RichText::new(format!("- {lim}")).small().color(tk.text_primary));
                                }
                            });
                    }
                    GeometrySourceProvenance::ImportedNeutralBRep {
                        format,
                        has_native_feature_history,
                        format_limitations,
                        ..
                    } => {
                        egui::Frame::NONE
                            .fill(tk.warning_bg)
                            .stroke(egui::Stroke::new(1.1_f32, tk.accent_warning))
                            .corner_radius(egui::CornerRadius::same(4))
                            .inner_margin(egui::Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(format!(
                                        "Neutral-B-Rep-Import: {} | Native Feature-Historie: {}",
                                        format.label(),
                                        if *has_native_feature_history { "Ja" } else { "Nein" }
                                    ))
                                    .small()
                                    .strong(),
                                );
                                for lim in format_limitations {
                                    ui.label(RichText::new(format!("- {lim}")).small().color(tk.text_primary));
                                }
                            });
                    }
                }

                if let Some(rep) = featureworks_report {
                    if rep.recognition_status
                        == FeatureWorksRecognitionStatus::FacetedMeshNotAnalyticBRep
                    {
                        egui::Frame::NONE
                            .fill(tk.error_bg)
                            .stroke(egui::Stroke::new(1.3_f32, tk.accent_primary))
                            .corner_radius(egui::CornerRadius::same(4))
                            .inner_margin(egui::Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(
                                        "FeatureWorks-Status: FacetedMeshNotAnalyticBRep — Analytische Feature-Erkennung auf facettiertem STL-Netz blockiert (0 halluzinierte Fasen/Bohrungen)",
                                    )
                                    .small()
                                    .strong(),
                                );
                                if let Some(ref diag) = rep.recognition_diagnostic {
                                    ui.label(RichText::new(diag).small().color(tk.text_primary));
                                }
                            });
                    } else if let Some(ref diag) = rep.recognition_diagnostic {
                        ui.colored_label(tk.accent_warning, RichText::new(diag).small());
                    }
                    ui.label(RichText::new(&rep.summary_de).small().color(tk.text_muted));
                }
                if let Some(ref hr) = ctrl.last_heal_report {
                    let heal_col = if hr.is_valid_after {
                        tk.accent_success
                    } else {
                        tk.accent_primary
                    };
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.label(
                            RichText::new(format!(
                                "Letztes Deep Heal: {} -> {} Flächen, {} -> {} Kanten",
                                hr.before_faces,
                                hr.after_faces,
                                hr.before_edges,
                                hr.after_edges
                            ))
                            .small()
                            .strong()
                            .color(heal_col),
                        );
                        ui.label(
                            RichText::new(format!(
                                "Gültig: {} -> {} | Volumen: {:.1} -> {:.1} mm³",
                                if hr.was_valid_before { "Ja" } else { "Nein" },
                                if hr.is_valid_after { "Ja" } else { "Nein" },
                                hr.volume_before,
                                hr.volume_after
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                        if !hr.error.is_empty() {
                            let err_de = localize_error_message_de(&hr.error);
                            ui.colored_label(tk.accent_primary, RichText::new(err_de).small());
                        }
                    });
                }
                ui.separator();

                let audit_opt = featureworks_report
                    .map(|r| &r.geometry_audit)
                    .or(ctrl.geometry_audit.as_ref());
                if let Some(audit) = audit_opt {
                    ui.strong(RichText::new("B-Rep Geometrieprüfung (OCCT BRepCheck)").color(tk.text_primary));
                    egui::Grid::new("geom_audit_grid").striped(true).show(ui, |ui| {
                        ui.label("B-Rep Gültigkeit:");
                        if audit.is_valid && audit.open_shell_count == 0 {
                            ui.colored_label(tk.accent_success, "OK - Wasserdicht & gültig");
                        } else {
                            ui.colored_label(tk.accent_primary, "Warnung - Geometriefehler erkannt");
                        }
                        ui.end_row();
                        ui.label("Körper / Schalen:");
                        ui.label(format!(
                            "{} Körper, {} Schalen ({} offen)",
                            audit.solid_count, audit.shell_count, audit.open_shell_count
                        ));
                        ui.end_row();
                        ui.label("Topologie:");
                        ui.label(format!(
                            "{} Flächen, {} Kanten, {} Vertices",
                            audit.face_count, audit.edge_count, audit.vertex_count
                        ));
                        ui.end_row();
                        ui.label("Kurze Kanten / Sliver:");
                        let warn_col = if audit.short_edge_ids.is_empty() && audit.sliver_face_ids.is_empty() {
                            tk.accent_success
                        } else {
                            tk.accent_warning
                        };
                        ui.colored_label(
                            warn_col,
                            format!(
                                "{} kurze Kanten (<0.05mm, min {:.3}mm) | {} Sliver-Flächen (min {:.3}mm²)",
                                audit.short_edge_ids.len(),
                                audit.min_edge_length_mm,
                                audit.sliver_face_ids.len(),
                                audit.min_face_area_mm2
                            ),
                        );
                        ui.end_row();
                    });
                    for issue in &audit.issues {
                        ui.colored_label(tk.accent_primary, format!("- {issue}"));
                    }
                } else {
                    ui.label(RichText::new("Kein 3D-Körper für Geometrieprüfung vorhanden.").color(tk.text_muted));
                }

                ui.separator();
                ui.strong(
                    RichText::new("Erkannte Features (Klick markiert vollständige Flächengruppe im 3D-Viewport)")
                        .color(tk.text_primary),
                );
                if let Some(rep) = featureworks_report {
                    egui::ScrollArea::vertical()
                        .max_height(320.0)
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(format!(
                                    "Bohrungen: {} | Unsicher: {} | Gewinde: {} | Verrundungen: {} | Fasen: {} | Taschen: {}",
                                    rep.holes.len(),
                                    rep.uncertain_holes.len(),
                                    rep.threads.len(),
                                    rep.fillets.len(),
                                    rep.chamfers.len(),
                                    rep.pockets.len()
                                ))
                                .small()
                                .strong(),
                            );
                            ui.add_space(4.0);
                            for (idx, h) in rep.holes.iter().enumerate() {
                                let kind_lbl = hole_classification_label_de(h.classification);
                                let face_group = if !h.all_face_ids.is_empty() {
                                    h.all_face_ids.clone()
                                } else {
                                    h.face_ids.clone()
                                };
                                let web_txt = h
                                    .remaining_wall_mm
                                    .map(|w| format!(" | Reststeg {w:.3} mm"))
                                    .unwrap_or_default();
                                let row_txt = format!(
                                    "[Bohrung #{}] {} — Ø{:.3} x {:.3} mm{web_txt} ({} Flächen)",
                                    idx + 1,
                                    kind_lbl,
                                    h.diameter_mm,
                                    h.depth_mm,
                                    face_group.len()
                                );
                                ui.push_id(("fw_hole_row", idx), |ui| {
                                    ui.horizontal_wrapped(|ui| {
                                        if ui.selectable_label(false, row_txt).clicked()
                                            && !face_group.is_empty()
                                        {
                                            action =
                                                DialogAction::HighlightFaceGroup(face_group.clone());
                                        }
                                        let can_edit =
                                            h.editable && is_current && ctrl.solid.is_some();
                                        let edit_btn = ui.add_enabled(
                                            can_edit,
                                            egui::Button::new("Bohrung bearbeiten..."),
                                        );
                                        if edit_btn.clicked() && can_edit {
                                            action = DialogAction::StartEditRecognizedHole(
                                                Box::new(h.clone()),
                                            );
                                        }
                                        if !can_edit {
                                            let disabled_tip = if !h.editable {
                                                h.edit_blocked_reason.as_deref().unwrap_or(
                                                    "Bohrungsgeometrie nicht für direkte Bearbeitung freigegeben",
                                                )
                                            } else if is_stale {
                                                "Bericht veraltet (STALE) — bitte zuerst 'Neu analysieren' klicken"
                                            } else {
                                                "Warte auf aktuelle B-Rep-Analyse"
                                            };
                                            let _ = edit_btn.on_disabled_hover_text(disabled_tip);
                                        }
                                    });
                                    if !h.editable {
                                        let reason = h.edit_blocked_reason.as_deref().unwrap_or(
                                            "Bearbeitung gesperrt (nicht unterstützter Bohrungstyp)",
                                        );
                                        ui.colored_label(
                                            tk.accent_warning,
                                            RichText::new(format!("  Gesperrt: {reason}")).small(),
                                        );
                                    }
                                });
                            }

                            if !rep.uncertain_holes.is_empty() {
                                ui.add_space(6.0);
                                egui::Frame::group(ui.style()).show(ui, |ui| {
                                    ui.colored_label(
                                        tk.accent_primary,
                                        RichText::new(
                                            "Nicht sicher erkannt (mehrdeutig/nicht unterstützt) — Bearbeitung gesperrt",
                                        )
                                        .small()
                                        .strong(),
                                    );
                                    for (idx, uh) in rep.uncertain_holes.iter().enumerate() {
                                        let face_group = if !uh.all_face_ids.is_empty() {
                                            uh.all_face_ids.clone()
                                        } else {
                                            uh.face_ids.clone()
                                        };
                                        let txt = format!(
                                            "[Unsicher #{}] Ø{:.3} x {:.3} mm (Umfang {:.1}°, {} Flächen)",
                                            idx + 1,
                                            uh.diameter_mm,
                                            uh.depth_mm,
                                            uh.coverage_deg,
                                            face_group.len()
                                        );
                                        ui.push_id(("fw_uncertain_row", idx), |ui| {
                                            if ui.selectable_label(false, txt).clicked()
                                                && !face_group.is_empty()
                                            {
                                                action = DialogAction::HighlightFaceGroup(
                                                    face_group.clone(),
                                                );
                                            }
                                            let reason = uh.edit_blocked_reason.as_deref().unwrap_or(
                                                "Mehrdeutige oder nicht unterstützte Bohrungsgeometrie — Bearbeitung gesperrt",
                                            );
                                            ui.colored_label(
                                                tk.accent_warning,
                                                RichText::new(format!("  Grund: {reason}")).small(),
                                            );
                                        });
                                    }
                                });
                                ui.add_space(4.0);
                            }

                            for th in &rep.threads {
                                let side = if th.is_internal { "Innen" } else { "Außen" };
                                let txt = format!(
                                    "[Gewinde] {} ({side}, Ø{:.2}, P={:.2} mm, L={:.1} mm)",
                                    th.designation, th.nominal_dia_mm, th.pitch_mm, th.length_mm
                                );
                                if ui.selectable_label(false, txt).clicked() && th.face_id > 0 {
                                    action = DialogAction::HighlightFace(th.face_id);
                                }
                            }
                            for f in &rep.fillets {
                                let shape = if f.is_concave { "Innen-Verrundung" } else { "Außen-Verrundung" };
                                let txt = format!(
                                    "[Fillet] R{:.2} mm ({shape}, Fläche #{})",
                                    f.radius_mm, f.face_id
                                );
                                if ui.selectable_label(false, txt).clicked() {
                                    action = DialogAction::HighlightFace(f.face_id);
                                }
                            }
                            for ch in &rep.chamfers {
                                let txt = format!(
                                    "[Fase] {:.2} mm x {:.0}° (Fläche #{})",
                                    ch.width_mm, ch.angle_deg, ch.face_id
                                );
                                if ui.selectable_label(false, txt).clicked() {
                                    action = DialogAction::HighlightFace(ch.face_id);
                                }
                            }
                            for pk in &rep.pockets {
                                let txt = format!(
                                    "[Tasche] {} - Tiefe {:.1} mm, Fläche {:.1} mm² (#{})",
                                    pk.label_de, pk.depth_mm, pk.area_mm2, pk.floor_face_id
                                );
                                if ui.selectable_label(false, txt).clicked() {
                                    action = DialogAction::HighlightFace(pk.floor_face_id);
                                }
                            }
                        });
                }
            });
        *show_featureworks_modal = open;
    }

    if *show_library_modal {
        let mut open = *show_library_modal;
        egui::Window::new("Design Library (DIN / ISO Norm-Bausteine)")
            .open(&mut open)
            .default_width(500.0)
            .resizable(true)
            .show(ctx, |ui| {
                ui.label(
                    RichText::new(
                        "Parametrische Norm-Features mit 1 Klick in das aktive Bauteil einfügen:",
                    )
                    .small()
                    .color(tk.text_muted),
                );
                ui.separator();
                egui::ScrollArea::vertical()
                    .max_height(340.0)
                    .show(ui, |ui| {
                        for item in builtin_library() {
                            egui::Frame::group(ui.style()).show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.vertical(|ui| {
                                        ui.horizontal(|ui| {
                                            ui.label(
                                                RichText::new(&item.name_de)
                                                    .strong()
                                                    .color(tk.text_primary),
                                            );
                                            ui.label(
                                                RichText::new(format!(
                                                    "[{} | {}]",
                                                    item.category, item.standard
                                                ))
                                                .small()
                                                .color(tk.accent_info),
                                            );
                                        });
                                        ui.label(
                                            RichText::new(&item.description_de)
                                                .small()
                                                .color(tk.text_muted),
                                        );
                                    });
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            if ui
                                                .button(
                                                    RichText::new("Einfügen")
                                                        .strong()
                                                        .color(tk.accent_success),
                                                )
                                                .clicked()
                                            {
                                                action = DialogAction::InsertLibraryItem(item.id);
                                            }
                                        },
                                    );
                                });
                            });
                            ui.add_space(3.0);
                        }
                    });
            });
        *show_library_modal = open;
    }

    if *show_view_popup {
        let mut open = *show_view_popup;
        egui::Window::new("Ausrichtung & Gespeicherte Ansichten (Leertaste)")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    for (lbl, v) in [
                        ("Vorne (1)", StandardView::Front),
                        ("Hinten (2)", StandardView::Back),
                        ("Oben (3)", StandardView::Top),
                        ("Unten (4)", StandardView::Bottom),
                        ("Rechts (5)", StandardView::Right),
                        ("Links (6)", StandardView::Left),
                        ("Isometrisch (7)", StandardView::Isometric),
                    ] {
                        if ui.button(lbl).clicked() {
                            camera.transition_to_standard_view(v);
                            *show_view_popup = false;
                        }
                    }
                });
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Projektion:");
                    if ui
                        .button(format!("{} (Taste O)", camera.projection.short_label()))
                        .clicked()
                    {
                        camera.projection = camera.projection.toggle();
                    }
                    if ui.button("Auf Modell einpassen (F)").clicked() {
                        camera.fit_bbox(ctrl.mass_props.bbox_min, ctrl.mass_props.bbox_max);
                        *show_view_popup = false;
                    }
                });
                ui.separator();
                ui.label(
                    RichText::new("Gespeicherte Ansichten (werden in .hcad/.hcproj gesichert):")
                        .strong()
                        .small(),
                );
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(new_view_name)
                            .desired_width(140.0)
                            .hint_text("Ansichtsname..."),
                    );
                    if ui.button("+ Speichern").clicked() {
                        let name = if new_view_name.trim().is_empty() {
                            format!("Ansicht {}", ctrl.doc.saved_views.len() + 1)
                        } else {
                            new_view_name.trim().to_string()
                        };
                        ctrl.push_undo_atomic();
                        ctrl.doc.saved_views.push(camera.save_view(name));
                        ctrl.refresh_provenance_hashes_after_visual_edit();
                        ctrl.dirty = true;
                        new_view_name.clear();
                    }
                });
                let mut remove_idx: Option<usize> = None;
                for (i, sv) in ctrl.doc.saved_views.iter().enumerate() {
                    let proj = if sv.orthographic { "Ortho" } else { "Persp" };
                    ui.horizontal(|ui| {
                        if ui.button(format!("{} [{proj}]", sv.name)).clicked() {
                            camera.transition_to_saved_view(sv);
                            *show_view_popup = false;
                        }
                        if ui.small_button("X").clicked() {
                            remove_idx = Some(i);
                        }
                    });
                }
                if let Some(ri) = remove_idx {
                    ctrl.push_undo_atomic();
                    ctrl.doc.saved_views.remove(ri);
                    ctrl.refresh_provenance_hashes_after_visual_edit();
                    ctrl.dirty = true;
                }
            });
        *show_view_popup &= open;
    }

    if *show_shortcuts_modal {
        let mut open = *show_shortcuts_modal;
        let mut close_clicked = false;
        egui::Window::new("Tastenkürzel & Maussteuerung")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.label(
                    RichText::new("Übersicht — 3D-Navigation (Hainbuch CAD Maus & Trackpad)")
                        .strong()
                        .color(tk.text_primary),
                );
                ui.label("- Mittlere Maustaste (oder Linksklick) ziehen: Drehen (Orbit)");
                ui.label("- Shift + Mittlere / Linke Maustaste ziehen: Verschieben (Pan)");
                ui.label("- Rechtsklick-Ziehen: Mausgesten-Rad (4-/8-Wege Schnellbefehle)");
                ui.label("- Mausrad / 2-Finger-Scrollen / Trackpad-Pinch: Zoomen");
                ui.label("- Alt + Linksklick ziehen: Fenster-/Kreuzungsauswahl");
                ui.label("- Direkt-Lineal & 3D-Triade: Standard 1 mm | Shift = 5 mm | Alt = 0.1 mm");
                ui.label("- Rechtsklick auf 3D-Fläche: Direktbearbeitung (Verschieben / Löschen / Teilen)");
                ui.separator();
                ui.label(RichText::new("Tastenkürzel").strong().color(tk.text_primary));
                ui.label("- 1 .. 6: Standardansichten (Vorne, Hinten, Oben, Unten, Rechts, Links)");
                ui.label("- 7: Isometrische Ansicht   |   Leertaste: Ausrichtungs-Dialog");
                ui.label("- F: Auf Modell einpassen   |   Alt+Links: Vorherige Ansicht");
                ui.label("- O: Perspektive / Ortho    |   X: Schnittansicht ein/aus");
                ui.label("- P: Drehpunkt auf Auswahl  |   E: Nur Ebenen auswählen");
                ui.label("- Ctrl+Z / Ctrl+Y: Rückgängig / Wiederholen");
                ui.label("- Ctrl+O: Datei öffnen      |   Ctrl+S: Speichern");
                ui.label("- Ctrl+B: Neu aufbauen      |   Ctrl+K: Befehlspalette");
                ui.label("- Esc: Befehl abbrechen / Auswahl aufheben");
                ui.add_space(6.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("Schließen").clicked() {
                        close_clicked = true;
                    }
                });
            });
        *show_shortcuts_modal = open && !close_clicked;
    }

    if *show_about_modal {
        let mut open = *show_about_modal;
        egui::Window::new(t("Über Hainbuch CAD", "About Hainbuch CAD"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    crate::ui::icons::draw_hainbuch_brand_icon(ui, 40.0);
                    ui.add_space(6.0);
                    ui.vertical(|ui| {
                        ui.label(
                            RichText::new(display_version_about_title())
                                .strong()
                                .size(15.5)
                                .color(tk.accent_primary),
                        );
                        ui.label(
                            RichText::new(display_version_about_subtitle())
                                .small()
                                .color(tk.text_primary),
                        );
                        ui.label(t(
                            "Parametrischer 3D-B-Rep CAD/FEM/CAM Desktop-Arbeitsplatz",
                            "Parametric 3D B-Rep CAD/FEM/CAM Desktop Workstation",
                        ));
                    });
                });
                ui.separator();
                ui.label(
                    RichText::new(format!(
                        "Kernel: OpenCASCADE Technology (OCCT {}) + wgpu 3D",
                        hainbuch_kernel::occt_version()
                    ))
                    .small()
                    .color(tk.text_muted),
                );
                ui.label(
                    RichText::new(format!(
                        "{}: {} (MMGS / IPS)",
                        t("Einheiten", "Units"),
                        unit.short_code()
                    ))
                    .small()
                    .color(tk.text_muted),
                );
                ui.label(RichText::new("Dateiformate: .hcad, .hcproj (SHA-256), STEP AP242, IGES, BREP, STL, OBJ, glTF 2.0, 3MF, URDF").small().color(tk.text_muted));
            });
        *show_about_modal = open;
    }

    if *show_recovery_prompt {
        egui::Window::new(t(
            "Crash-Recovery (Automatische Sicherung gefunden)",
            "Crash Recovery (Autosave Found)",
        ))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ctx, |ui| {
            ui.label(t(
                "Es wurde eine automatische Sicherungsdatei aus einer früheren Sitzung gefunden.",
                "An autosave recovery file from a previous session was found.",
            ));
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                if ui
                    .button(
                        RichText::new(t("Wiederherstellen", "Recover"))
                            .strong()
                            .color(tk.accent_success),
                    )
                    .clicked()
                {
                    *show_recovery_prompt = false;
                    action = DialogAction::RecoverAutosave;
                }
                if ui
                    .button(RichText::new(t("Verwerfen", "Discard")).color(tk.accent_primary))
                    .clicked()
                {
                    *show_recovery_prompt = false;
                    action = DialogAction::DiscardAutosave;
                }
            });
        });
    }

    if *show_unsaved_close_confirm {
        match draw_unsaved_changes_modal(ctx, &ctrl.doc.name, &UnsavedPromptReason::CloseWindow) {
            UnsavedPromptChoice::None => {}
            UnsavedPromptChoice::SaveAndContinue => {
                *show_unsaved_close_confirm = false;
                action = DialogAction::SaveAndClose;
            }
            UnsavedPromptChoice::DiscardAndContinue => {
                *show_unsaved_close_confirm = false;
                action = DialogAction::DiscardAndClose;
            }
            UnsavedPromptChoice::Cancel => {
                *show_unsaved_close_confirm = false;
            }
        }
    }

    action
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::PartDocument;

    #[test]
    fn mass_props_dialog_state_badges_and_headless_render() {
        let mut mass_st = MassPropsDialogState::default();
        assert_eq!(mass_st.balancing_axis, BalancingAxis::Y);
        assert!((mass_st.balancing_rpm - 6000.0).abs() < 1e-9);
        assert_eq!(mass_st.balancing_grade, Iso1940Grade::G2_5);

        for grade in [
            MeshQualityGrade::Excellent,
            MeshQualityGrade::Good,
            MeshQualityGrade::Warning,
            MeshQualityGrade::Defective,
        ] {
            let (lbl, _) = mesh_quality_grade_badge(grade);
            assert!(lbl.is_ascii());
        }

        let ctx = egui::Context::default();
        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let mut cam = OrbitCamera::default();
        let mut view_name = String::new();
        let mut picks = Vec::new();
        let mut show_mass = true;
        let mut show_prof = false;
        let mut show_fw = false;
        let fw_rep: Option<FeatureWorksReport> = None;
        let fw_status = FeatureWorksDialogStatus::default();
        let mut show_lib = false;
        let mut show_vp = false;
        let mut show_sc = false;
        let mut show_ab = false;
        let mut show_rec = false;
        let mut show_close = false;

        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            let _ = draw_dialogs(
                ctx,
                &mut ctrl,
                &mut cam,
                &mut view_name,
                ViewportTool::Select,
                &mut picks,
                &mut show_mass,
                &mut mass_st,
                &mut show_prof,
                &mut show_fw,
                fw_rep.as_ref(),
                fw_status,
                &mut show_lib,
                &mut show_vp,
                &mut show_sc,
                &mut show_ab,
                &mut show_rec,
                &mut show_close,
            );
        });
        assert!(show_mass);
    }

    #[test]
    fn featureworks_scan_identity_detects_stale_and_classification_labels() {
        let ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let id1 = FeatureWorksScanIdentity::capture(&ctrl).expect("live scan identity");
        let mut id2 = id1.clone();
        id2.canonical_brep_sha256.push_str("_mutated");

        let fresh = FeatureWorksDialogStatus {
            scan_identity: Some(&id1),
            live_identity: Some(&id1),
            scan_running: false,
            last_submit_ms: 0.2,
            last_compute_ms: 5.0,
            last_error: None,
        };
        assert!(fresh.is_report_current(true));
        assert!(!fresh.is_report_stale(true));

        let stale = FeatureWorksDialogStatus {
            scan_identity: Some(&id1),
            live_identity: Some(&id2),
            scan_running: false,
            last_submit_ms: 0.2,
            last_compute_ms: 5.0,
            last_error: None,
        };
        assert!(!stale.is_report_current(true));
        assert!(stale.is_report_stale(true));

        let running = FeatureWorksDialogStatus {
            scan_identity: Some(&id1),
            live_identity: Some(&id1),
            scan_running: true,
            last_submit_ms: 0.2,
            last_compute_ms: 5.0,
            last_error: None,
        };
        assert!(!running.is_report_current(true));

        assert_eq!(
            hole_classification_label_de(HoleClassification::Through),
            "Durchgang"
        );
        assert_eq!(
            hole_classification_label_de(HoleClassification::BlindFlat),
            "Sackloch (Flachboden)"
        );
        assert_eq!(
            hole_classification_label_de(HoleClassification::BlindRoundedSphere),
            "Sackloch (Rundboden)"
        );
        assert_eq!(
            hole_classification_label_de(HoleClassification::BlindFilletedFlat),
            "Sackloch (Verrundet)"
        );
        assert_eq!(
            hole_classification_label_de(HoleClassification::BlindConical),
            "Sackloch (Kegelboden)"
        );
    }

    fn collect_dialog_texts(out: &egui::FullOutput) -> Vec<(String, egui::Rect)> {
        fn walk(shape: &egui::Shape, acc: &mut Vec<(String, egui::Rect)>) {
            match shape {
                egui::Shape::Text(ts) => {
                    let rect = egui::Rect::from_min_size(ts.pos, ts.galley.size());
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

    fn dialog_screen() -> egui::RawInput {
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                Vec2::new(1280.0, 800.0),
            )),
            ..Default::default()
        }
    }

    fn dialog_click_at(pos: egui::Pos2) -> egui::RawInput {
        let mut raw = dialog_screen();
        raw.events.push(egui::Event::PointerMoved(pos));
        raw.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        raw.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        raw
    }

    #[test]
    fn about_and_shortcuts_dialogs_show_19c3_version_ctrl_o_and_german_umlauts() {
        let ctx = egui::Context::default();
        let mut ctrl = DocumentController::new(PartDocument::empty("Leer"));
        let mut cam = OrbitCamera::default();
        let mut view_name = String::new();
        let mut picks = Vec::new();
        let mut mass_st = MassPropsDialogState::default();
        let mut show_sc = true;
        let mut show_ab = true;

        let run_once = |ctx: &egui::Context,
                        ctrl: &mut DocumentController,
                        cam: &mut OrbitCamera,
                        view_name: &mut String,
                        picks: &mut Vec<MeasurePick>,
                        mass_st: &mut MassPropsDialogState,
                        show_sc: &mut bool,
                        show_ab: &mut bool| {
            ctx.run(dialog_screen(), |ctx| {
                let _ = draw_dialogs(
                    ctx,
                    ctrl,
                    cam,
                    view_name,
                    ViewportTool::Select,
                    picks,
                    &mut false,
                    mass_st,
                    &mut false,
                    &mut false,
                    None,
                    FeatureWorksDialogStatus::default(),
                    &mut false,
                    &mut false,
                    show_sc,
                    show_ab,
                    &mut false,
                    &mut false,
                );
            })
        };

        let _ = run_once(
            &ctx,
            &mut ctrl,
            &mut cam,
            &mut view_name,
            &mut picks,
            &mut mass_st,
            &mut show_sc,
            &mut show_ab,
        );
        let out = run_once(
            &ctx,
            &mut ctrl,
            &mut cam,
            &mut view_name,
            &mut picks,
            &mut mass_st,
            &mut show_sc,
            &mut show_ab,
        );
        let declared =
            crate::startup::version_ssot_test_support::load_live_declared_candidate_from_repo_docs(
            );
        let expected_about_title = declared.expected_about_title();
        let expected_about_subtitle = declared.expected_about_subtitle();
        let texts = collect_dialog_texts(&out);
        assert!(
            texts.iter().any(|(t, _)| t == &expected_about_title),
            "About dialog must show declared version title '{expected_about_title}': {texts:?}"
        );
        assert!(
            texts.iter().any(|(t, _)| t == &expected_about_subtitle),
            "About dialog must show honest Cargo-Basis subtitle '{expected_about_subtitle}': {texts:?}"
        );
        assert!(
            !texts
                .iter()
                .any(|(t, _)| t.contains("19C3") || t.contains("v19.25.7-Kandidat")),
            "About dialog must NOT render stale 19C3 / v19.25.7-Kandidat metadata: {texts:?}"
        );
        assert!(
            texts
                .iter()
                .any(|(t, _)| t.contains("Ctrl+O: Datei öffnen")),
            "Shortcuts dialog must document Ctrl+O: {texts:?}"
        );
        assert!(
            texts.iter().any(|(t, _)| t.contains("Rückgängig")),
            "Shortcuts dialog must use proper umlauts: {texts:?}"
        );
        assert!(
            texts.iter().any(|(t, _)| t == "Schließen"),
            "Shortcuts dialog must render Schließen button: {texts:?}"
        );
    }

    #[test]
    fn unsaved_changes_modal_emits_all_three_choices_for_close_and_open_paths() {
        for (reason, save_btn, discard_btn) in [
            (
                UnsavedPromptReason::CloseWindow,
                "Speichern & Beenden",
                "Ohne Speichern beenden",
            ),
            (
                UnsavedPromptReason::OpenPath("/tmp/spannflansch_dn110.hcad".to_string()),
                "Speichern & fortfahren",
                "Änderungen verwerfen",
            ),
        ] {
            let ctx = egui::Context::default();
            let _ = ctx.run(dialog_screen(), |ctx| {
                assert_eq!(
                    draw_unsaved_changes_modal(ctx, "TestTeil", &reason),
                    UnsavedPromptChoice::None
                );
            });
            let out = ctx.run(dialog_screen(), |ctx| {
                assert_eq!(
                    draw_unsaved_changes_modal(ctx, "TestTeil", &reason),
                    UnsavedPromptChoice::None
                );
            });
            let texts = collect_dialog_texts(&out);
            assert!(
                texts.iter().any(|(t, _)| t == "Ungespeicherte Änderungen"),
                "Modal title must use proper umlaut: {texts:?}"
            );

            for (btn_lbl, expected_choice) in [
                (save_btn, UnsavedPromptChoice::SaveAndContinue),
                (discard_btn, UnsavedPromptChoice::DiscardAndContinue),
                ("Abbrechen", UnsavedPromptChoice::Cancel),
            ] {
                let rect = texts
                    .iter()
                    .find(|(t, _)| t == btn_lbl)
                    .unwrap_or_else(|| panic!("Button '{btn_lbl}' not found in {texts:?}"))
                    .1;
                let mut got = UnsavedPromptChoice::None;
                let _ = ctx.run(dialog_click_at(rect.center()), |ctx| {
                    got = draw_unsaved_changes_modal(ctx, "TestTeil", &reason);
                });
                assert_eq!(got, expected_choice, "Clicking '{btn_lbl}'");
            }
        }
    }

    #[test]
    fn second_instance_warning_modal_displays_pid_and_handles_both_buttons() {
        let ctx = egui::Context::default();
        let _ = ctx.run(dialog_screen(), |ctx| {
            assert_eq!(
                draw_second_instance_warning_modal(ctx, Some(42190)),
                SecondInstanceChoice::None
            );
        });
        let out = ctx.run(dialog_screen(), |ctx| {
            assert_eq!(
                draw_second_instance_warning_modal(ctx, Some(42190)),
                SecondInstanceChoice::None
            );
        });
        let texts = collect_dialog_texts(&out);
        assert!(texts.iter().any(|(t, _)| t == "Zweite Instanz erkannt"));
        assert!(texts.iter().any(|(t, _)| t.contains("PID 42190")));
        assert!(texts.iter().any(|(t, _)| t.contains("isoliert verwaltet")));

        for (lbl, expected) in [
            ("Trotzdem fortfahren", SecondInstanceChoice::ContinueAnyway),
            (
                "Diese Instanz schließen",
                SecondInstanceChoice::CloseThisInstance,
            ),
        ] {
            let rect = texts
                .iter()
                .find(|(t, _)| t == lbl)
                .unwrap_or_else(|| panic!("Button '{lbl}' missing: {texts:?}"))
                .1;
            let mut got = SecondInstanceChoice::None;
            let _ = ctx.run(dialog_click_at(rect.center()), |ctx| {
                got = draw_second_instance_warning_modal(ctx, Some(42190));
            });
            assert_eq!(got, expected);
        }
    }

    #[test]
    fn async_file_load_overlay_renders_phase_elapsed_and_cancel_button() {
        let ctx = egui::Context::default();
        let _ = ctx.run(dialog_screen(), |ctx| {
            assert!(!draw_async_file_load_overlay(
                ctx,
                "spannflansch_dn110.step",
                "Lese STEP-Geometrie im Hintergrund...",
                Some(0.45),
                2.3,
            ));
        });
        let out = ctx.run(dialog_screen(), |ctx| {
            assert!(!draw_async_file_load_overlay(
                ctx,
                "spannflansch_dn110.step",
                "Lese STEP-Geometrie im Hintergrund...",
                Some(0.45),
                2.3,
            ));
        });
        let texts = collect_dialog_texts(&out);
        assert!(texts.iter().any(|(t, _)| t == "Lade Datei..."));
        assert!(texts
            .iter()
            .any(|(t, _)| t.contains("spannflansch_dn110.step")));
        assert!(texts
            .iter()
            .any(|(t, _)| t.contains("Lese STEP-Geometrie im Hintergrund")));
        assert!(texts.iter().any(|(t, _)| t.contains("2.3 s")));

        let cancel_rect = texts
            .iter()
            .find(|(t, _)| t == "Abbrechen")
            .expect("Abbrechen button")
            .1;
        let mut clicked = false;
        let _ = ctx.run(dialog_click_at(cancel_rect.center()), |ctx| {
            clicked = draw_async_file_load_overlay(
                ctx,
                "spannflansch_dn110.step",
                "Lese STEP-Geometrie im Hintergrund...",
                None,
                2.4,
            );
        });
        assert!(clicked, "Clicking Abbrechen must return true");
    }

    #[test]
    fn async_file_load_overlay_never_full_red_at_t0_and_shows_honest_percentage() {
        use crate::ui::theme::{apply_hainbuch_theme_mode, HAINBUCH_RED};

        fn collect_rect_fills(out: &egui::FullOutput) -> Vec<(egui::Rect, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(egui::Rect, Color32)>) {
                match shape {
                    egui::Shape::Rect(rs) => {
                        if rs.fill != Color32::TRANSPARENT {
                            acc.push((rs.rect, rs.fill));
                        }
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

        // Verify staged progress progression across all 4 phases (NEVER 1.0 at t=0!)
        let (p_check, _) = estimate_async_load_progress("Datei wird geprüft...", None, 0.0);
        assert!(
            p_check > 0.0 && p_check < 0.25,
            "Initial check phase at t=0 must be < 0.25, got {p_check}"
        );
        let (p_read, _) = estimate_async_load_progress("Datei wird gelesen...", None, 0.2);
        assert!(p_read > p_check && p_read < 0.35, "Read phase: {p_read}");
        let (p_occt_0, cap_occt) = estimate_async_load_progress(
            "Geometrie wird importiert / aufgebaut (OCCT)...",
            None,
            0.0,
        );
        let (p_occt_10, _) = estimate_async_load_progress(
            "Geometrie wird importiert / aufgebaut (OCCT)...",
            None,
            10.0,
        );
        let (p_occt_90, _) = estimate_async_load_progress(
            "Geometrie wird importiert / aufgebaut (OCCT)...",
            None,
            90.0,
        );
        assert!((0.35..=0.82).contains(&p_occt_0));
        assert!(p_occt_10 > p_occt_0 && p_occt_10 < 0.82);
        assert!(
            p_occt_90 <= 0.82,
            "OCCT ramp must never hit 100%: {p_occt_90}"
        );
        assert!(cap_occt
            .as_deref()
            .is_some_and(|s| s.contains("Schritt 3/4")));
        let (p_fin, _) = estimate_async_load_progress("Fertigstellung...", None, 5.0);
        assert!((0.90..=0.98).contains(&p_fin));

        // Render with real Hainbuch Light theme (where selection.bg_fill is HAINBUCH_RED!)
        // and verify progress bar fill is CAD_BLUE and NEVER HAINBUCH_RED, and "%" renders!
        let ctx = egui::Context::default();
        apply_hainbuch_theme_mode(&ctx, ThemeMode::Light);
        let mut out = Default::default();
        for frame in 0..3 {
            let mut raw = dialog_screen();
            raw.time = Some(frame as f64 * 0.25);
            out = ctx.run(raw, |ctx| {
                let _ = draw_async_file_load_overlay(
                    ctx,
                    "futterkoerper_gross.stl",
                    "Datei wird geprüft...",
                    None,
                    0.0,
                );
            });
        }

        let texts = collect_dialog_texts(&out);
        assert!(
            texts.iter().any(|(t, _)| t.contains('%')),
            "Progress bar must display explicit percentage text: {texts:?}"
        );
        assert!(
            texts.iter().any(|(t, _)| t == "8 %"),
            "At t=0 'Datei wird geprüft...' must show '8 %': {texts:?}"
        );
        assert!(
            !texts.iter().any(|(t, _)| t == "100 %"),
            "At t=0 progress must NEVER show 100 %: {texts:?}"
        );

        let fills = collect_rect_fills(&out);
        assert!(
            fills
                .iter()
                .any(|(_, c)| c.b() > 130 && c.b() > c.r().saturating_add(80)),
            "Progress bar must render calm CAD_BLUE fill (possibly pulse-modulated), got: {fills:?}"
        );
        assert!(
            !fills
                .iter()
                .any(|(_, c)| *c == HAINBUCH_RED || (c.r() > 140 && c.g() < 45 && c.b() < 45)),
            "Progress bar must NEVER render HAINBUCH_RED fill: {fills:?}"
        );
    }

    #[test]
    fn fallback_file_path_modal_lists_entries_validates_and_confirms_open_and_save() {
        let tmp =
            std::env::temp_dir().join(format!("hainbuch_fallback_dlg_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(tmp.join("unterordner")).expect("mkdir");
        let hcad_file = tmp.join("flansch_demo.hcad");
        std::fs::write(&hcad_file, "{}").expect("write hcad");
        std::fs::write(tmp.join("notiz.txt"), "ignore").expect("write txt");

        let ctx = egui::Context::default();
        let mut st = FallbackFileDialogState::default();
        st.open_for(FallbackFileDialogMode::OpenAny, Some(&tmp), None);

        // Frame 1 + 2: layout directory listing
        let _ = ctx.run(dialog_screen(), |ctx| {
            assert_eq!(
                draw_fallback_file_path_modal(ctx, &mut st),
                FallbackFileDialogChoice::None
            );
        });
        let out = ctx.run(dialog_screen(), |ctx| {
            assert_eq!(
                draw_fallback_file_path_modal(ctx, &mut st),
                FallbackFileDialogChoice::None
            );
        });
        let texts = collect_dialog_texts(&out);
        assert!(texts.iter().any(|(t, _)| t == "Datei öffnen (Direktpfad)"));
        assert!(texts.iter().any(|(t, _)| t == "[DIR] unterordner"));
        assert!(texts.iter().any(|(t, _)| t == "flansch_demo.hcad"));
        assert!(
            !texts.iter().any(|(t, _)| t == "notiz.txt"),
            "Non-CAD files should be filtered out"
        );

        // Single-click file populates path_input
        let file_rect = texts
            .iter()
            .find(|(t, _)| t == "flansch_demo.hcad")
            .expect("flansch_demo.hcad")
            .1;
        let _ = ctx.run(dialog_click_at(file_rect.center()), |ctx| {
            assert_eq!(
                draw_fallback_file_path_modal(ctx, &mut st),
                FallbackFileDialogChoice::None
            );
        });
        assert_eq!(PathBuf::from(&st.path_input), hcad_file);

        // Click "Öffnen" confirms exact path and closes modal
        let open_btn = texts
            .iter()
            .find(|(t, _)| t == "Öffnen")
            .expect("Öffnen button")
            .1;
        let mut got = FallbackFileDialogChoice::None;
        let _ = ctx.run(dialog_click_at(open_btn.center()), |ctx| {
            got = draw_fallback_file_path_modal(ctx, &mut st);
        });
        assert_eq!(got, FallbackFileDialogChoice::Confirmed(hcad_file.clone()));
        assert!(!st.open);

        // Non-existent path shows explicit German error and keeps dialog open
        st.open_for(FallbackFileDialogMode::OpenAny, Some(&tmp), None);
        st.path_input = tmp.join("nicht_vorhanden.hcad").display().to_string();
        let _ = ctx.run(dialog_screen(), |ctx| {
            let _ = draw_fallback_file_path_modal(ctx, &mut st);
        });
        let _ = ctx.run(dialog_click_at(open_btn.center()), |ctx| {
            got = draw_fallback_file_path_modal(ctx, &mut st);
        });
        assert_eq!(got, FallbackFileDialogChoice::None);
        assert!(st.open);
        assert!(st
            .error_de
            .as_deref()
            .is_some_and(|e| e.contains("nicht gefunden")));

        // SaveHcad mode appends default .hcad extension cleanly (2 frames for new window title)
        st.open_for(FallbackFileDialogMode::SaveHcad, Some(&tmp), None);
        st.path_input = "neu_teil".to_string();
        let _ = ctx.run(dialog_screen(), |ctx| {
            let _ = draw_fallback_file_path_modal(ctx, &mut st);
        });
        let out_save = ctx.run(dialog_screen(), |ctx| {
            let _ = draw_fallback_file_path_modal(ctx, &mut st);
        });
        let save_texts = collect_dialog_texts(&out_save);
        let save_btn = save_texts
            .iter()
            .find(|(t, _)| t == "Speichern")
            .expect("Speichern button")
            .1;
        let _ = ctx.run(dialog_click_at(save_btn.center()), |ctx| {
            got = draw_fallback_file_path_modal(ctx, &mut st);
        });
        assert_eq!(
            got,
            FallbackFileDialogChoice::Confirmed(tmp.join("neu_teil.hcad"))
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn c19c7_bug3_fallback_file_dialog_supports_export_modes_titles_and_extensions() {
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_bug3_export_dialog_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");

        crate::ui::i18n::set_active_language(crate::ui::UiLanguage::De);
        let ctx = egui::Context::default();
        let mut st = FallbackFileDialogState::default();

        // Verify ALL 12 export formats have German export titles, 'Exportieren' button,
        // proper extension filtering, and automatic default extension appending!
        for fmt in FallbackExportFormat::ALL {
            assert_eq!(fmt.confirm_label_de(), "Exportieren");
            assert!(
                fmt.window_title_de().contains("exportieren"),
                "Export title must be German export label: {}",
                fmt.window_title_de()
            );
            assert!(fmt.matches_extension(fmt.default_extension()));

            st.open_for_export(fmt, Some(&tmp), None);
            assert_eq!(st.active_export_format(), Some(fmt));
            st.path_input = "ausgabe_datei".to_string();
            let _ = ctx.run(dialog_screen(), |ctx| {
                let _ = draw_fallback_file_path_modal(ctx, &mut st);
            });
            let out = ctx.run(dialog_screen(), |ctx| {
                let _ = draw_fallback_file_path_modal(ctx, &mut st);
            });
            let texts = collect_dialog_texts(&out);
            assert!(
                texts.iter().any(|(t, _)| t == fmt.window_title_de()),
                "Missing export window title '{}' in {texts:?}",
                fmt.window_title_de()
            );
            let export_btn = texts
                .iter()
                .find(|(t, _)| t == "Exportieren")
                .unwrap_or_else(|| panic!("Missing 'Exportieren' button for {fmt:?}: {texts:?}"))
                .1;
            let mut got = FallbackFileDialogChoice::None;
            let _ = ctx.run(dialog_click_at(export_btn.center()), |ctx| {
                got = draw_fallback_file_path_modal(ctx, &mut st);
            });
            assert_eq!(
                got,
                FallbackFileDialogChoice::Confirmed(
                    tmp.join(format!("ausgabe_datei.{}", fmt.default_extension()))
                ),
                "Export format {fmt:?} must auto-append .{}",
                fmt.default_extension()
            );
        }

        // Also verify resolve_examples_dir_from works from /tmp with synthetic target/release exe path
        // (skipping Cargo's empty target/release/examples build dir!) AND macOS .app bundle layout!
        let fake_repo = tmp.join("repo_root");
        let fake_examples = fake_repo.join("examples");
        let fake_cargo_examples = fake_repo.join("target/release/examples");
        let fake_exe = fake_repo.join("target/release/hainbuch-cad");
        std::fs::create_dir_all(&fake_examples).expect("create fake examples");
        std::fs::create_dir_all(&fake_cargo_examples).expect("create decoy cargo examples dir");
        std::fs::write(fake_examples.join("demo.hcad"), "{}").expect("write demo.hcad");
        std::fs::create_dir_all(fake_exe.parent().unwrap()).expect("create fake target/release");
        let resolved = resolve_examples_dir_from(Some(&fake_exe), Some(Path::new("/tmp")))
            .expect("must resolve examples from exe path even when cwd is /tmp");
        assert_eq!(resolved, fake_examples);

        let fake_bundle = tmp.join("Hainbuch.app/Contents");
        let fake_bundle_examples = fake_bundle.join("Resources/examples");
        let fake_bundle_exe = fake_bundle.join("MacOS/hainbuch-cad");
        std::fs::create_dir_all(&fake_bundle_examples).expect("create bundle examples");
        std::fs::write(fake_bundle_examples.join("bundle.hcad"), "{}").expect("write bundle.hcad");
        std::fs::create_dir_all(fake_bundle_exe.parent().unwrap()).expect("create bundle MacOS");
        let resolved_bundle =
            resolve_examples_dir_from(Some(&fake_bundle_exe), Some(Path::new("/tmp")))
                .expect("must resolve macOS .app/Contents/Resources/examples");
        assert_eq!(resolved_bundle, fake_bundle_examples);

        let _ = std::fs::remove_dir_all(&tmp);
    }
}
