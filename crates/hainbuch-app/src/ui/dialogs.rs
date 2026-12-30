//! Floating CAD Dialogs: Measure Inspector, Mass Properties, View Orientation (Space),
//! and Crash-Recovery startup dialog.

use crate::document::DocumentController;
use crate::ui::i18n::{
    active_unit_system, display_version_about_subtitle, display_version_about_title,
    localize_error_message_de, t,
};
use crate::ui::theme::{CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED};
use crate::ui::ViewportTool;
use crate::viewport::{OrbitCamera, PickPrecision, StandardView};
use egui::{RichText, Vec2};
use hainbuch_core::featureworks::{
    FeatureWorksRecognitionStatus, FeatureWorksReport, RecognizedHole,
};
use hainbuch_core::library::builtin_library;
use hainbuch_core::metrology::{compute_balancing_report, BalancingAxis, Iso1940Grade};
use hainbuch_core::{GeometrySourceProvenance, HoleClassification, MeshQualityGrade};
use std::path::Path;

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
    match grade {
        MeshQualityGrade::Excellent => ("Excellent", CAD_GREEN),
        MeshQualityGrade::Good => ("Good", CAD_BLUE),
        MeshQualityGrade::Warning => ("Warning", CAD_AMBER),
        MeshQualityGrade::Defective => ("Defective", HAINBUCH_RED),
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
    let mut choice = UnsavedPromptChoice::None;
    let action_label = reason.action_label_de();
    let (save_lbl, discard_lbl) = if reason.is_close() {
        ("Speichern & Beenden", "Ohne Speichern beenden")
    } else {
        ("Speichern & fortfahren", "Änderungen verwerfen")
    };

    egui::Window::new("Ungespeicherte Änderungen")
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ctx, |ui| {
            ui.label(format!(
                "Das Bauteil '{doc_name}' enthält ungespeicherte Änderungen. Möchten Sie vor dem {action_label} speichern?"
            ));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if ui
                    .button(RichText::new(save_lbl).strong().color(CAD_GREEN))
                    .clicked()
                {
                    choice = UnsavedPromptChoice::SaveAndContinue;
                }
                if ui
                    .button(RichText::new(discard_lbl).color(HAINBUCH_RED))
                    .clicked()
                {
                    choice = UnsavedPromptChoice::DiscardAndContinue;
                }
                if ui.button("Abbrechen").clicked() {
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
                CAD_AMBER,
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
                .color(CAD_MUTED),
            );
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if ui
                    .button(
                        RichText::new("Trotzdem fortfahren")
                            .strong()
                            .color(CAD_AMBER),
                    )
                    .clicked()
                {
                    choice = SecondInstanceChoice::ContinueAnyway;
                }
                if ui
                    .button(
                        RichText::new("Diese Instanz schließen")
                            .strong()
                            .color(HAINBUCH_RED),
                    )
                    .clicked()
                {
                    choice = SecondInstanceChoice::CloseThisInstance;
                }
            });
        });

    choice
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
    let mut cancelled = false;
    let safe_elapsed = if elapsed_s.is_finite() && elapsed_s >= 0.0 {
        elapsed_s
    } else {
        0.0
    };

    egui::Window::new("Lade Datei...")
        .collapsible(false)
        .resizable(false)
        .default_width(380.0)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ctx, |ui| {
            ui.add(egui::Label::new(RichText::new(file_label).strong().color(CAD_NAVY)).truncate())
                .on_hover_text(file_label);
            ui.add_space(4.0);
            ui.label(RichText::new(phase_de).small().color(CAD_BLUE));
            ui.add_space(6.0);

            let bar = if let Some(frac) = progress_0_to_1 {
                let clamped = if frac.is_finite() {
                    frac.clamp(0.0, 1.0)
                } else {
                    0.0
                };
                egui::ProgressBar::new(clamped)
                    .animate(true)
                    .show_percentage()
            } else {
                let pulse = 0.25 + 0.55 * (safe_elapsed * 0.7).sin().abs();
                egui::ProgressBar::new(pulse.clamp(0.15, 0.90))
                    .animate(true)
                    .text(format!("{safe_elapsed:.1} s"))
            };
            ui.add(bar);
            ui.add_space(6.0);

            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("Verstrichene Zeit: {safe_elapsed:.1} s"))
                        .small()
                        .color(CAD_MUTED),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .button(RichText::new("Abbrechen").strong().color(HAINBUCH_RED))
                        .clicked()
                    {
                        cancelled = true;
                    }
                });
            });
        });

    cancelled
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
                        .color(CAD_BLUE),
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
                            .color(CAD_AMBER),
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
                                .color(CAD_NAVY),
                            );
                            if !prov.source_detail.is_empty() {
                                ui.label(
                                    RichText::new(&prov.source_detail)
                                        .small()
                                        .color(CAD_MUTED),
                                );
                            }
                        } else {
                            egui::Frame::NONE
                                .fill(egui::Color32::from_rgb(254, 240, 240))
                                .stroke(egui::Stroke::new(1.2_f32, HAINBUCH_RED))
                                .corner_radius(egui::CornerRadius::same(4))
                                .inner_margin(egui::Margin::symmetric(8, 5))
                                .show(ui, |ui| {
                                    if let Some(ref drift) = linked_drift {
                                        ui.colored_label(
                                            HAINBUCH_RED,
                                            RichText::new(
                                                "DRIFT: Verknuepfte CAD-Quelle geaendert (NOT_VERIFIED)",
                                            )
                                            .strong(),
                                        );
                                        ui.label(
                                            RichText::new(format!("Ursache: {}", drift.reason))
                                                .small()
                                                .color(CAD_NAVY),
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
                                                .color(CAD_MUTED),
                                            );
                                        }
                                        if let Some(live_mat) = drift.detected_live_material {
                                            ui.label(
                                                RichText::new(format!(
                                                    "Erkanntes Live-Material: {}",
                                                    live_mat.name()
                                                ))
                                                .small()
                                                .color(CAD_NAVY),
                                            );
                                        }
                                    }
                                    ui.colored_label(
                                        HAINBUCH_RED,
                                        RichText::new(
                                            "Material: UNBEKANNT / nicht zugeordnet — Masse nicht verifiziert",
                                        )
                                        .strong(),
                                    );
                                    if !prov.source_detail.is_empty() {
                                        ui.label(
                                            RichText::new(&prov.source_detail)
                                                .small()
                                                .color(CAD_NAVY),
                                        );
                                    }
                                    if let Some(ref rej) = prov.sidecar_rejection_reason {
                                        ui.colored_label(
                                            HAINBUCH_RED,
                                            RichText::new(format!("Sidecar abgelehnt: {rej}"))
                                                .small(),
                                        );
                                    }
                                });
                        }
                        if let Some(ref rej) = prov.sidecar_rejection_reason {
                            if mat_verified {
                                ui.colored_label(
                                    CAD_AMBER,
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
                                        HAINBUCH_RED,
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
                                .color(CAD_NAVY),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            if !mat_verified {
                                ui.colored_label(
                                    CAD_AMBER,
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
                                            .color(CAD_MUTED),
                                    );
                                }
                            } else {
                                ui.label(
                                    RichText::new("Kein 3D-Volumenkörper für Trägheits-Tensor vorhanden.")
                                        .small()
                                        .color(CAD_MUTED),
                                );
                            }
                        });

                        ui.add_space(6.0);
                        ui.separator();

                        // 2. Interactive ISO 1940-1 Dynamic Rotor Balancing Calculator
                        egui::CollapsingHeader::new(
                            RichText::new("ISO 1940-1 Wuchtgüte-Rechner (Dynamische Auswuchtung)")
                                .strong()
                                .color(CAD_NAVY),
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
                                    HAINBUCH_RED,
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
                                        ("OK", CAD_GREEN)
                                    } else {
                                        ("FAIL", HAINBUCH_RED)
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
                                        .color(CAD_NAVY),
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
                                        .color(CAD_MUTED),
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
                            .color(CAD_NAVY),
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
                                        ui.colored_label(CAD_GREEN, RichText::new("OK").strong());
                                    } else {
                                        ui.colored_label(
                                            HAINBUCH_RED,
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
                                            CAD_GREEN
                                        } else {
                                            HAINBUCH_RED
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
                                                CAD_GREEN
                                            } else if err_pct <= 2.0 {
                                                CAD_AMBER
                                            } else {
                                                HAINBUCH_RED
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
                                        CAD_AMBER,
                                        RichText::new(format!("- {issue}")).small(),
                                    );
                                }
                            } else {
                                ui.label(
                                    RichText::new("Kein Dreiecks-Netz für Audit vorhanden.")
                                        .small()
                                        .color(CAD_MUTED),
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
                            .color(CAD_NAVY),
                    );
                    ui.separator();
                    ui.label(
                        RichText::new(format!(
                            "{} Features ({live_cnt} neu, {cached_cnt} Cache)",
                            ctrl.feature_timings.len()
                        ))
                        .small()
                        .color(CAD_MUTED),
                    );
                });
                ui.separator();

                if ctrl.feature_timings.is_empty() {
                    ui.label(RichText::new("Keine Feature-Zeitdaten vorhanden.").color(CAD_MUTED));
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
                                                .desired_width(120.0)
                                                .desired_height(12.0),
                                        );
                                        ui.label(format!("{:.2} ms", ft.elapsed_ms));
                                        if ft.from_cache {
                                            ui.colored_label(CAD_GREEN, "[Cache]");
                                        } else {
                                            ui.colored_label(CAD_BLUE, "Live");
                                        }
                                        ui.label(
                                            RichText::new(format!(
                                                "{} Fl. / {} K.",
                                                ft.face_count, ft.edge_count
                                            ))
                                            .small()
                                            .color(CAD_MUTED),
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
                                    .color(if is_stale { HAINBUCH_RED } else { CAD_NAVY }),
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
                                    .color(CAD_GREEN),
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
                            CAD_BLUE,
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
                            HAINBUCH_RED,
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
                            .color(CAD_MUTED),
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
                            .color(CAD_GREEN),
                        );
                    }
                } else if ctrl.solid.is_some() && !ctrl.geometry_stale {
                    ui.label(
                        RichText::new(
                            "Noch keine FeatureWorks-Analyse vorhanden — bitte 'Neu analysieren' klicken.",
                        )
                        .small()
                        .color(CAD_MUTED),
                    );
                }

                if let Some(err) = featureworks_status.last_error {
                    let err_de = localize_error_message_de(err);
                    ui.colored_label(HAINBUCH_RED, RichText::new(format!("[!] {err_de}")).small());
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
                            .fill(egui::Color32::from_rgb(254, 240, 240))
                            .stroke(egui::Stroke::new(1.3_f32, HAINBUCH_RED))
                            .corner_radius(egui::CornerRadius::same(4))
                            .inner_margin(egui::Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    HAINBUCH_RED,
                                    RichText::new(format!(
                                        "FacetedMeshNotAnalyticBRep — {} ({triangle_face_count} Dreiecksflächen, KEIN analytischer B-Rep)",
                                        format.label()
                                    ))
                                    .small()
                                    .strong(),
                                );
                                for lim in format_limitations {
                                    ui.label(RichText::new(format!("- {lim}")).small().color(CAD_NAVY));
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
                            .fill(egui::Color32::from_rgb(255, 248, 232))
                            .stroke(egui::Stroke::new(1.1_f32, CAD_AMBER))
                            .corner_radius(egui::CornerRadius::same(4))
                            .inner_margin(egui::Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    CAD_AMBER,
                                    RichText::new(format!(
                                        "Neutral-B-Rep-Import: {} | Native Feature-Historie: {}",
                                        format.label(),
                                        if *has_native_feature_history { "Ja" } else { "Nein" }
                                    ))
                                    .small()
                                    .strong(),
                                );
                                for lim in format_limitations {
                                    ui.label(RichText::new(format!("- {lim}")).small().color(CAD_NAVY));
                                }
                            });
                    }
                }

                if let Some(rep) = featureworks_report {
                    if rep.recognition_status
                        == FeatureWorksRecognitionStatus::FacetedMeshNotAnalyticBRep
                    {
                        egui::Frame::NONE
                            .fill(egui::Color32::from_rgb(254, 240, 240))
                            .stroke(egui::Stroke::new(1.3_f32, HAINBUCH_RED))
                            .corner_radius(egui::CornerRadius::same(4))
                            .inner_margin(egui::Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    HAINBUCH_RED,
                                    RichText::new(
                                        "FeatureWorks-Status: FacetedMeshNotAnalyticBRep — Analytische Feature-Erkennung auf facettiertem STL-Netz blockiert (0 halluzinierte Fasen/Bohrungen)",
                                    )
                                    .small()
                                    .strong(),
                                );
                                if let Some(ref diag) = rep.recognition_diagnostic {
                                    ui.label(RichText::new(diag).small().color(CAD_NAVY));
                                }
                            });
                    } else if let Some(ref diag) = rep.recognition_diagnostic {
                        ui.colored_label(CAD_AMBER, RichText::new(diag).small());
                    }
                    ui.label(RichText::new(&rep.summary_de).small().color(CAD_MUTED));
                }
                if let Some(ref hr) = ctrl.last_heal_report {
                    let heal_col = if hr.is_valid_after {
                        CAD_GREEN
                    } else {
                        HAINBUCH_RED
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
                            .color(CAD_MUTED),
                        );
                        if !hr.error.is_empty() {
                            let err_de = localize_error_message_de(&hr.error);
                            ui.colored_label(HAINBUCH_RED, RichText::new(err_de).small());
                        }
                    });
                }
                ui.separator();

                let audit_opt = featureworks_report
                    .map(|r| &r.geometry_audit)
                    .or(ctrl.geometry_audit.as_ref());
                if let Some(audit) = audit_opt {
                    ui.strong(RichText::new("B-Rep Geometrieprüfung (OCCT BRepCheck)").color(CAD_NAVY));
                    egui::Grid::new("geom_audit_grid").striped(true).show(ui, |ui| {
                        ui.label("B-Rep Gültigkeit:");
                        if audit.is_valid && audit.open_shell_count == 0 {
                            ui.colored_label(CAD_GREEN, "OK - Wasserdicht & gültig");
                        } else {
                            ui.colored_label(HAINBUCH_RED, "Warnung - Geometriefehler erkannt");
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
                            CAD_GREEN
                        } else {
                            CAD_AMBER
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
                        ui.colored_label(HAINBUCH_RED, format!("- {issue}"));
                    }
                } else {
                    ui.label(RichText::new("Kein 3D-Körper für Geometrieprüfung vorhanden.").color(CAD_MUTED));
                }

                ui.separator();
                ui.strong(
                    RichText::new("Erkannte Features (Klick markiert vollständige Flächengruppe im 3D-Viewport)")
                        .color(CAD_NAVY),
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
                                            CAD_AMBER,
                                            RichText::new(format!("  Gesperrt: {reason}")).small(),
                                        );
                                    }
                                });
                            }

                            if !rep.uncertain_holes.is_empty() {
                                ui.add_space(6.0);
                                egui::Frame::group(ui.style()).show(ui, |ui| {
                                    ui.colored_label(
                                        HAINBUCH_RED,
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
                                                CAD_AMBER,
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
                    .color(CAD_MUTED),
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
                                                    .color(CAD_NAVY),
                                            );
                                            ui.label(
                                                RichText::new(format!(
                                                    "[{} | {}]",
                                                    item.category, item.standard
                                                ))
                                                .small()
                                                .color(CAD_BLUE),
                                            );
                                        });
                                        ui.label(
                                            RichText::new(&item.description_de)
                                                .small()
                                                .color(CAD_MUTED),
                                        );
                                    });
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            if ui
                                                .button(
                                                    RichText::new("Einfügen")
                                                        .strong()
                                                        .color(CAD_GREEN),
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
                        .color(CAD_NAVY),
                );
                ui.label("- Mittlere Maustaste (oder Linksklick) ziehen: Drehen (Orbit)");
                ui.label("- Shift + Mittlere / Linke Maustaste ziehen: Verschieben (Pan)");
                ui.label("- Rechtsklick-Ziehen: Mausgesten-Rad (4-/8-Wege Schnellbefehle)");
                ui.label("- Mausrad / 2-Finger-Scrollen / Trackpad-Pinch: Zoomen");
                ui.label("- Alt + Linksklick ziehen: Fenster-/Kreuzungsauswahl");
                ui.label("- Direkt-Lineal & 3D-Triade: Standard 1 mm | Shift = 5 mm | Alt = 0.1 mm");
                ui.label("- Rechtsklick auf 3D-Fläche: Direktbearbeitung (Verschieben / Löschen / Teilen)");
                ui.separator();
                ui.label(RichText::new("Tastenkürzel").strong().color(CAD_NAVY));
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
                                .color(HAINBUCH_RED),
                        );
                        ui.label(
                            RichText::new(display_version_about_subtitle())
                                .small()
                                .color(CAD_NAVY),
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
                    .color(CAD_MUTED),
                );
                ui.label(
                    RichText::new(format!(
                        "{}: {} (MMGS / IPS)",
                        t("Einheiten", "Units"),
                        unit.short_code()
                    ))
                    .small()
                    .color(CAD_MUTED),
                );
                ui.label(RichText::new("Dateiformate: .hcad, .hcproj (SHA-256), STEP AP242, IGES, BREP, STL, OBJ, glTF 2.0, 3MF, URDF").small().color(CAD_MUTED));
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
                            .color(CAD_GREEN),
                    )
                    .clicked()
                {
                    *show_recovery_prompt = false;
                    action = DialogAction::RecoverAutosave;
                }
                if ui
                    .button(RichText::new(t("Verwerfen", "Discard")).color(HAINBUCH_RED))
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
}
