//! Authentic Hainbuch CAD Bottom Status Bar displaying:
//! - Units (`MMGS (mm)`)
//! - Live 3D cursor world coordinates (`X: ... Y: ... Z: ... mm`)
//! - Selection summary (`Flaeche #4`, `Kante #2`, `Ebene: Vorne`)
//! - Status message / active mode & background job indicator
//! - Compact mass/volume/topology, BVH stats, GPU backend & MCP sync status.

use crate::commands::PendingFeatureCmd;
use crate::document::{AutosaveStatus, DocumentController};
use crate::ui::i18n::localize_error_message_de;
use crate::ui::theme::active_theme_tokens;
use crate::ui::{tr, CenterMode, PanelVisibility, UnitSystem, ViewportTool};
use crate::viewport::{MeshBvh, PlaneTarget, SelectionEngine};
use egui::{Frame, Margin, Pos2, Rect, RichText, Stroke};
use hainbuch_core::threads::{DetectedThread, ThreadDetectionSource};

/// Summary of the currently solved assembly displayed in the bottom status bar
/// whenever `CenterMode::Assembly` is active (replacing single-part mass).
#[derive(Debug, Clone)]
pub struct StatusBarAssemblySummary {
    pub component_count: usize,
    pub total_volume_mm3: f64,
    pub verified_total_mass_grams: Option<f64>,
    pub all_materials_verified: bool,
    pub any_material_drift: bool,
    pub build_ms: f64,
}

/// Semantic severity level for the bottom status bar toast message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StatusToastLevel {
    #[default]
    Info,
    Success,
    Warning,
    Error,
}

impl StatusToastLevel {
    /// Infers the semantic toast severity from a German/bilingual status message.
    ///
    /// Precedence: `Error` > `Warning` > `Success` > `Info` so messages like
    /// `"Öffnen fehlgeschlagen"` or `"Laden abgebrochen"` never misclassify as `Success`.
    pub fn infer_from_text(msg: &str) -> Self {
        let trimmed = msg.trim();
        if trimmed.is_empty() {
            return Self::Info;
        }
        let lower = trimmed.to_lowercase();
        if trimmed.contains("FEHLER")
            || trimmed.contains("Fehler:")
            || trimmed.starts_with("Fehler ")
            || lower.contains("fehlgeschlagen")
            || lower.contains("abgelehnt")
            || lower.contains("blockiert")
            || lower.contains("integritätsfehler")
            || lower.contains("integritaetsfehler")
            || lower.contains("lesefehler")
            || lower.contains("schreibfehler")
            || lower.contains("importfehler")
            || lower.contains("exportfehler")
        {
            return Self::Error;
        }
        if trimmed.contains("WARNUNG")
            || trimmed.contains("Warnung:")
            || trimmed.contains("DRIFT")
            || lower.contains("abgebrochen")
            || lower.contains("veraltet")
        {
            return Self::Warning;
        }
        if lower.contains("gespeichert")
            || lower.contains("geöffnet")
            || lower.contains("geoeffnet")
            || lower.contains("geladen")
            || lower.contains("importiert")
            || lower.contains("exportiert")
            || lower.contains("wiederhergestellt")
        {
            return Self::Success;
        }
        Self::Info
    }
}

/// Formats the concise Hainbuch CAD selection summary string in German (default).
#[cfg_attr(not(test), allow(dead_code))]
pub fn format_selection_summary(
    selection: &SelectionEngine,
    selected_plane: Option<PlaneTarget>,
    plane_label: Option<&str>,
) -> String {
    format_selection_summary_lang(
        crate::ui::UiLanguage::De,
        selection,
        selected_plane,
        plane_label,
    )
}

/// Formats the concise Hainbuch CAD selection summary string localized for `lang`.
pub fn format_selection_summary_lang(
    lang: crate::ui::UiLanguage,
    selection: &SelectionEngine,
    selected_plane: Option<PlaneTarget>,
    plane_label: Option<&str>,
) -> String {
    if let Some(pt) = selected_plane {
        return match pt {
            PlaneTarget::Standard(bp) => {
                format!("{}: {}", tr(lang, "Ebene", "Plane"), bp.short_label())
            }
            PlaneTarget::Feature(fid) => {
                if let Some(lbl) = plane_label {
                    format!("{}: {lbl}", tr(lang, "Ebene", "Plane"))
                } else {
                    format!("{} #{fid}", tr(lang, "Ref-Ebene", "Ref Plane"))
                }
            }
        };
    }
    if selection.body_selected {
        return tr(lang, "Volumenkörper (1)", "Solid Body (1)").to_string();
    }
    let nf = selection.selected_faces.len();
    let ne = selection.selected_edges.len();
    match (nf, ne) {
        (0, 0) => tr(lang, "Keine", "None").to_string(),
        (1, 0) => format!(
            "{} #{}",
            tr(lang, "Fläche", "Face"),
            selection.selected_faces[0]
        ),
        (0, 1) => format!(
            "{} #{}",
            tr(lang, "Kante", "Edge"),
            selection.selected_edges[0]
        ),
        (f, 0) => format!("{f} {}", tr(lang, "Flächen", "Faces")),
        (0, e) => format!("{e} {}", tr(lang, "Kanten", "Edges")),
        (f, e) => format!("{f}F / {e}E"),
    }
}

/// Formats matched thread info for the status bar when a recognized thread face is selected or hovered.
pub fn format_detected_thread_banner(
    threads: &[DetectedThread],
    selection: &SelectionEngine,
) -> Option<String> {
    let active_fid = if selection.primary_face() != 0 {
        selection.primary_face()
    } else if selection.hover_face != 0 {
        selection.hover_face
    } else {
        return None;
    };
    let t = threads.iter().find(|t| t.face_id == active_fid)?;
    let io_tag = if t.is_internal { "Innen" } else { "Außen" };
    let src_tag = match t.source {
        ThreadDetectionSource::ExplicitFeature => "Feature",
        ThreadDetectionSource::IsoCoreDrillMatch => "Kernloch",
        ThreadDetectionSource::IsoExternalNominalMatch => "Außen-ISO",
        ThreadDetectionSource::Modeled3DHelix => "3D-Helix",
    };
    let pitch_s = format!("{:.2}", t.pitch_mm)
        .trim_end_matches('0')
        .trim_end_matches('.')
        .replace('.', ",");
    if t.is_authoritative() {
        Some(format!(
            "Gewinde erkannt: {} x {} ({io_tag}, {src_tag})",
            t.designation, pitch_s
        ))
    } else {
        Some(format!(
            "Heuristischer Kernloch-Hinweis (kein verifiziertes Gewinde): ~{} x {} ({io_tag}, {src_tag})",
            t.designation, pitch_s
        ))
    }
}

/// Formats live 3D cursor world coordinates for the status bar in the active unit system.
pub fn format_cursor_coords_unit(cursor_world_pos: Option<[f64; 3]>, unit: UnitSystem) -> String {
    let suffix = unit.length_suffix();
    if let Some([x, y, z]) = cursor_world_pos {
        let f = unit.factor_from_mm();
        let (xv, yv, zv) = (x * f, y * f, z * f);
        match unit {
            UnitSystem::Mm => format!("X: {xv:>6.1}  Y: {yv:>6.1}  Z: {zv:>6.1} {suffix}"),
            UnitSystem::Inch => format!("X: {xv:>6.3}  Y: {yv:>6.3}  Z: {zv:>6.3} {suffix}"),
        }
    } else {
        format!("X:    --  Y:    --  Z:    -- {suffix}")
    }
}

/// Formats live 3D cursor world coordinates for the status bar in millimeters.
#[cfg(test)]
pub fn format_cursor_coords(cursor_world_pos: Option<[f64; 3]>) -> String {
    format_cursor_coords_unit(cursor_world_pos, UnitSystem::Mm)
}

#[cfg_attr(not(test), allow(dead_code))]
#[allow(clippy::too_many_arguments)]
pub fn draw_status_bar(
    ctx: &egui::Context,
    ctrl: &DocumentController,
    panels: &mut PanelVisibility,
    pending_cmd: Option<&PendingFeatureCmd>,
    awaiting_sketch_plane: bool,
    worker_busy_label: Option<&str>,
    tool: ViewportTool,
    selection: &SelectionEngine,
    selected_plane: Option<PlaneTarget>,
    selected_plane_label: Option<&str>,
    cursor_world_pos: Option<[f64; 3]>,
    bvh: &MeshBvh,
    status_toast: &str,
    gpu_backend_name: &str,
    mcp_sync_count: u64,
) {
    let inferred = StatusToastLevel::infer_from_text(status_toast);
    draw_status_bar_with_level(
        ctx,
        ctrl,
        panels,
        pending_cmd,
        awaiting_sketch_plane,
        worker_busy_label,
        tool,
        selection,
        selected_plane,
        selected_plane_label,
        cursor_world_pos,
        bvh,
        status_toast,
        gpu_backend_name,
        mcp_sync_count,
        inferred,
    );
}

#[cfg_attr(not(test), allow(dead_code))]
#[allow(clippy::too_many_arguments)]
pub fn draw_status_bar_with_level(
    ctx: &egui::Context,
    ctrl: &DocumentController,
    panels: &mut PanelVisibility,
    pending_cmd: Option<&PendingFeatureCmd>,
    awaiting_sketch_plane: bool,
    worker_busy_label: Option<&str>,
    tool: ViewportTool,
    selection: &SelectionEngine,
    selected_plane: Option<PlaneTarget>,
    selected_plane_label: Option<&str>,
    cursor_world_pos: Option<[f64; 3]>,
    bvh: &MeshBvh,
    status_toast: &str,
    gpu_backend_name: &str,
    mcp_sync_count: u64,
    status_level: StatusToastLevel,
) {
    draw_status_bar_with_assembly(
        ctx,
        ctrl,
        panels,
        pending_cmd,
        awaiting_sketch_plane,
        worker_busy_label,
        tool,
        selection,
        selected_plane,
        selected_plane_label,
        cursor_world_pos,
        bvh,
        status_toast,
        gpu_backend_name,
        mcp_sync_count,
        status_level,
        CenterMode::Viewport3D,
        None,
    );
}

#[allow(clippy::too_many_arguments)]
pub fn draw_status_bar_with_assembly(
    ctx: &egui::Context,
    ctrl: &DocumentController,
    panels: &mut PanelVisibility,
    pending_cmd: Option<&PendingFeatureCmd>,
    awaiting_sketch_plane: bool,
    worker_busy_label: Option<&str>,
    tool: ViewportTool,
    selection: &SelectionEngine,
    selected_plane: Option<PlaneTarget>,
    selected_plane_label: Option<&str>,
    cursor_world_pos: Option<[f64; 3]>,
    bvh: &MeshBvh,
    status_toast: &str,
    gpu_backend_name: &str,
    mcp_sync_count: u64,
    status_level: StatusToastLevel,
    center_mode: CenterMode,
    assembly_summary: Option<&StatusBarAssemblySummary>,
) {
    let tk = active_theme_tokens();
    let status_frame = Frame::NONE
        .fill(tk.status_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
        .inner_margin(Margin::symmetric(8, 3));

    egui::TopBottomPanel::bottom("status_bar_v4")
        .exact_height(28.0)
        .frame(status_frame)
        .show(ctx, |ui| {
            let full_rect = ui.max_rect();
            let total_w = ui.available_width().max(1.0);
            let compact_narrow = total_w < 1160.0;
            let compact_mid = (1160.0..1380.0).contains(&total_w);

            // Guarantee a generous dedicated strip on the left so right-to-left telemetry can NEVER
            // invade or overlap the mode, selection, and status_toast zone at 900/1024/1280/1480 px.
            let min_left_w = (total_w * 0.42)
                .clamp(280.0, 480.0)
                .min((total_w - 190.0).max(140.0));
            let right_bounds = Rect::from_min_max(
                Pos2::new(
                    (full_rect.left() + min_left_w + 8.0).min(full_rect.right()),
                    full_rect.top(),
                ),
                full_rect.right_bottom(),
            );

            // Telemetry details shared by full badges and compact "Info" hover pill
            let cstats = hainbuch_core::cache::cache_stats();
            let rss_mb = cstats
                .process_rss_bytes
                .map(|b| format!("{:.0} MB", b as f64 / (1024.0 * 1024.0)))
                .unwrap_or_else(|| "n/a".into());
            let occt_mb = cstats.native_occt_bytes as f64 / (1024.0 * 1024.0);
            let mem_col = if cstats.evicted_pinned_count > 8 {
                tk.accent_warning
            } else {
                tk.text_muted
            };
            let bvh_txt = format!("BVH: {}Tri/{}N", bvh.triangle_count, bvh.node_count());
            let bvh_col = if bvh.triangle_count > 0 {
                tk.accent_success
            } else {
                tk.text_muted
            };
            let coord_txt = format_cursor_coords_unit(cursor_world_pos, panels.unit_system);
            let ram_hover = format!(
                "Prozess-RSS: {rss_mb}\nKernel: OpenCASCADE Technology (OCCT {})\nCache-Einträge: {} ({:.1} MB / {:.0} MB Budget)\nOCCT Native B-Rep: {occt_mb:.2} MB\nPinned Evicted: {} ({:.1} MB)\nCache Hits/Misses: {}/{}",
                hainbuch_kernel::occt_version(),
                cstats.entries,
                cstats.memory_bytes as f64 / (1024.0 * 1024.0),
                cstats.memory_budget_bytes as f64 / (1024.0 * 1024.0),
                cstats.evicted_pinned_count,
                cstats.evicted_pinned_bytes as f64 / (1024.0 * 1024.0),
                cstats.hits,
                cstats.misses
            );
            let info_pill_hover = format!(
                "GPU: {gpu_backend_name}\nRAM: {rss_mb} (OCCT {occt_mb:.1} MB)\n{bvh_txt}\nKoordinaten: {coord_txt}\nMCP-Sync: {mcp_sync_count}\n\n{ram_hover}"
            );

            // 1. Render fixed-width right-aligned telemetry pills first inside `right_bounds`
            // (never putting `Label::truncate()` inside `right_to_left`, which overflows rightward
            // in egui). Measure exact leftmost x (`fixed_right_left_x`).
            let fixed_right_inner = ui.allocate_new_ui(
                egui::UiBuilder::new()
                    .max_rect(right_bounds)
                    .layout(egui::Layout::right_to_left(egui::Align::Center)),
                |ui| {
                    ui.set_clip_rect(right_bounds);
                    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                    ui.spacing_mut().item_spacing.x = if compact_narrow { 4.0 } else { 6.0 };

                    // Clickable DE / EN* Language Pill (honestly marks partial EN translation)
                    let lang_btn = egui::Button::new(
                        RichText::new(panels.ui_lang.pill_label())
                            .strong()
                            .small()
                            .color(tk.accent_info),
                    )
                    .corner_radius(egui::CornerRadius::same(3));
                    if ui
                        .add(lang_btn)
                        .on_hover_text(panels.ui_lang.pill_tooltip())
                        .clicked()
                    {
                        panels.ui_lang = panels.ui_lang.toggle();
                    }
                    ui.separator();

                    // Clickable Units Pill (MMGS (mm) <-> IPS (in))
                    let unit_lbl = if compact_narrow {
                        panels.unit_system.short_code().to_string()
                    } else {
                        format!(
                            "{} ({})",
                            panels.unit_system.short_code(),
                            panels.unit_system.length_suffix()
                        )
                    };
                    let unit_btn = egui::Button::new(
                        RichText::new(unit_lbl).strong().small().color(tk.text_primary),
                    )
                    .corner_radius(egui::CornerRadius::same(3));
                    if ui
                        .add(unit_btn)
                        .on_hover_text(tr(
                            panels.ui_lang,
                            "Einheitensystem umschalten: MMGS (mm) <-> IPS (in)",
                            "Toggle unit system: MMGS (mm) <-> IPS (in)",
                        ))
                        .clicked()
                    {
                        panels.unit_system = panels.unit_system.toggle();
                    }
                    ui.separator();

                    if compact_narrow {
                        // < 1160 px: collapse GPU, RAM, BVH (and idle MCP / XYZ) into one crisp "Info" pill
                        let info_col = if cstats.evicted_pinned_count > 8 {
                            tk.accent_warning
                        } else {
                            tk.text_muted
                        };
                        let info_pill = egui::Button::new(
                            RichText::new("Info").small().strong().color(info_col),
                        )
                        .corner_radius(egui::CornerRadius::same(3));
                        let _ = ui.add(info_pill).on_hover_text(&info_pill_hover);
                        ui.separator();

                        if mcp_sync_count > 0 {
                            ui.label(
                                RichText::new(format!("MCP ({mcp_sync_count})"))
                                    .small()
                                    .strong()
                                    .color(tk.accent_success),
                            );
                            ui.separator();
                        }
                    } else {
                        // >= 1160 px: Live 3D Cursor World Coordinates
                        ui.label(RichText::new(&coord_txt).monospace().small().color(
                            if cursor_world_pos.is_some() {
                                tk.accent_info
                            } else {
                                tk.text_muted
                            },
                        ));
                        ui.separator();

                        // MCP badge: green ONLY when actively synced (`mcp_sync_count > 0`)
                        let (mcp_lbl, mcp_col) = if mcp_sync_count > 0 {
                            (format!("MCP ({mcp_sync_count})"), tk.accent_success)
                        } else {
                            ("MCP".to_string(), tk.text_muted)
                        };
                        let mcp_rt = if mcp_sync_count > 0 {
                            RichText::new(mcp_lbl).small().strong().color(mcp_col)
                        } else {
                            RichText::new(mcp_lbl).small().color(mcp_col)
                        };
                        ui.label(mcp_rt);
                        ui.separator();
                    }

                    // Observable Autosave status badge (never silently hides disk/permission errors)
                    match &ctrl.autosave_status {
                        AutosaveStatus::Idle => {}
                        AutosaveStatus::Pending => {
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new("Autosave...").small(),
                            );
                            ui.separator();
                        }
                        AutosaveStatus::Saved { saved_count } => {
                            ui.colored_label(
                                tk.accent_success,
                                RichText::new(format!("Autosave OK ({saved_count})")).small(),
                            );
                            ui.separator();
                        }
                        AutosaveStatus::Failed(err) => {
                            let err_de = localize_error_message_de(err);
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(tr(
                                    panels.ui_lang,
                                    "AUTOSAVE FEHLER",
                                    "AUTOSAVE ERROR",
                                ))
                                .strong()
                                .small(),
                            )
                            .on_hover_text(err_de);
                            ui.separator();
                        }
                    }

                    if compact_mid {
                        // 1160..1380 px: collapse GPU + RAM into compact hover pill, keep XYZ, BVH, Mass/Vol
                        let info_pill = egui::Button::new(
                            RichText::new("Info").small().strong().color(mem_col),
                        )
                        .corner_radius(egui::CornerRadius::same(3));
                        let _ = ui.add(info_pill).on_hover_text(&info_pill_hover);
                        ui.separator();

                        ui.label(RichText::new(&bvh_txt).small().color(bvh_col));
                        ui.separator();
                    } else if !compact_narrow {
                        // >= 1380 px: full telemetry (GPU, RAM, BVH)
                        ui.label(
                            RichText::new(format!("GPU: {gpu_backend_name}"))
                                .small()
                                .color(tk.text_muted),
                        );
                        ui.separator();

                        ui.label(
                            RichText::new(format!("RAM: {rss_mb} (OCCT {occt_mb:.1} MB)"))
                                .small()
                                .color(mem_col),
                        )
                        .on_hover_text(&ram_hover);
                        ui.separator();

                        ui.label(RichText::new(&bvh_txt).small().color(bvh_col));
                        ui.separator();
                    }

                    ui.min_rect().left().min(ui.cursor().right())
                },
            );

            // 2. Render Mass / Volume / Drift summary in its own Left-to-Right rect immediately
            // left of the fixed telemetry strip so `Label::truncate()` never overflows rightward.
            let fixed_right_left_x = fixed_right_inner.inner.max(right_bounds.left());
            let (mass_text, mass_hover, mass_color, mass_strong) =
                if center_mode == CenterMode::Assembly {
                    if let Some(asm) = assembly_summary {
                        let vol_str = panels
                            .unit_system
                            .format_volume_mm3(asm.total_volume_mm3);
                        if asm.any_material_drift {
                            let base = "Baugruppe DRIFT: Masse UNBEKANNT / N/A".to_string();
                            let txt = if compact_narrow {
                                base.clone()
                            } else {
                                format!("{base} | {vol_str} | {:.1} ms", asm.build_ms)
                            };
                            let tip = format!(
                                "Baugruppe ({} Komp.): Mindestens eine verknüpfte Quelle hat Material-/Datei-DRIFT (NOT_VERIFIED) — Gesamtmasse UNBEKANNT / N/A",
                                asm.component_count
                            );
                            (txt, tip, tk.accent_primary, true)
                        } else if !asm.all_materials_verified
                            || asm.verified_total_mass_grams.is_none()
                        {
                            let base = format!(
                                "Baugruppe ({} Komp.): Masse UNBEKANNT / N/A",
                                asm.component_count
                            );
                            let txt = if compact_narrow {
                                base.clone()
                            } else {
                                format!("{base} | {vol_str} | {:.1} ms", asm.build_ms)
                            };
                            let tip = format!(
                                "Baugruppe ({} Komp.): Nicht alle Komponenten besitzen ein verifiziertes Material — Gesamtmasse nicht verifiziert",
                                asm.component_count
                            );
                            (txt, tip, tk.accent_primary, true)
                        } else if let Some(mass_g) = asm.verified_total_mass_grams {
                            let mass_str = panels.unit_system.format_mass_grams(mass_g);
                            let full_txt = format!(
                                "Baugruppe ({} Komp.): {mass_str} | {vol_str} | {:.1} ms",
                                asm.component_count, asm.build_ms
                            );
                            let txt = if compact_narrow {
                                format!(
                                    "Baugruppe ({} Komp.): {mass_str} | {vol_str}",
                                    asm.component_count
                                )
                            } else {
                                full_txt.clone()
                            };
                            (txt, full_txt, tk.text_primary, false)
                        } else {
                            let msg = format!(
                                "Baugruppe ({} Komp.): Masse UNBEKANNT / N/A",
                                asm.component_count
                            );
                            (msg.clone(), msg, tk.accent_primary, true)
                        }
                    } else {
                        (
                            "Baugruppe: noch nicht geloest".to_string(),
                            "Baugruppe noch nicht gelöst — Gesamtmasse erst nach Baugruppen-Lösung verfügbar".to_string(),
                            tk.text_muted,
                            false,
                        )
                    }
                } else if let Some(drift) = ctrl.linked_source_drift_info() {
                    let old_sha = drift
                        .recorded_source_sha256
                        .as_deref()
                        .map(|s| &s[..s.len().min(12)])
                        .unwrap_or("ungebunden");
                    let live_sha = drift
                        .live_source_sha256
                        .as_deref()
                        .map(|s| &s[..s.len().min(12)])
                        .unwrap_or("nicht lesbar");
                    let live_mat = drift
                        .detected_live_material
                        .map(|m| m.name())
                        .unwrap_or("UNBEKANNT");
                    let txt = if compact_narrow {
                        "DRIFT: Verknuepfte Quelle geaendert | Material: UNBEKANNT / nicht zugeordnet — Masse nicht verifiziert".to_string()
                    } else {
                        format!(
                            "DRIFT: Verknuepfte Quelle geaendert | Material: UNBEKANNT / nicht zugeordnet — Masse nicht verifiziert | {} | {}F/{}E | {:.1} ms",
                            panels.unit_system.format_volume_mm3(ctrl.mass_props.volume_mm3),
                            ctrl.mass_props.num_faces,
                            ctrl.mass_props.num_edges,
                            ctrl.rebuild_ms,
                        )
                    };
                    let tip = format!(
                        "Verknüpfte CAD-Quelle abgewichen (NOT_VERIFIED):\n{}\nSHA-256: alt={old_sha} -> live={live_sha}\nErkanntes Live-Material: {live_mat}",
                        drift.reason
                    );
                    (txt, tip, tk.accent_primary, true)
                } else if ctrl.doc.has_verified_material() {
                    let full_txt = format!(
                        "{} | {} | {}F/{}E | {:.1} ms",
                        panels.unit_system.format_mass_grams(ctrl.mass_grams),
                        panels
                            .unit_system
                            .format_volume_mm3(ctrl.mass_props.volume_mm3),
                        ctrl.mass_props.num_faces,
                        ctrl.mass_props.num_edges,
                        ctrl.rebuild_ms,
                    );
                    let txt = if compact_narrow {
                        format!(
                            "{} | {}",
                            panels.unit_system.format_mass_grams(ctrl.mass_grams),
                            panels
                                .unit_system
                                .format_volume_mm3(ctrl.mass_props.volume_mm3),
                        )
                    } else {
                        full_txt.clone()
                    };
                    (txt, full_txt, tk.text_primary, false)
                } else {
                    let unverified_msg =
                        "Material: UNBEKANNT / nicht zugeordnet — Masse nicht verifiziert";
                    let txt = if compact_narrow {
                        unverified_msg.to_string()
                    } else {
                        format!(
                            "{unverified_msg} | {} | {}F/{}E | {:.1} ms",
                            panels
                                .unit_system
                                .format_volume_mm3(ctrl.mass_props.volume_mm3),
                            ctrl.mass_props.num_faces,
                            ctrl.mass_props.num_edges,
                            ctrl.rebuild_ms,
                        )
                    };
                    (txt, unverified_msg.to_string(), tk.accent_primary, true)
                };

            let small_font = egui::TextStyle::Small.resolve(ui.style());
            let desired_mass_w = ui
                .painter()
                .layout_no_wrap(mass_text.clone(), small_font, mass_color)
                .size()
                .x
                + 8.0;
            let mass_right_x = (fixed_right_left_x - 4.0).max(right_bounds.left());
            let max_mass_w = (mass_right_x - right_bounds.left()).max(0.0);
            let actual_mass_w = desired_mass_w.min(max_mass_w);
            let right_used_left_x = if actual_mass_w > 24.0 {
                let mass_rect = Rect::from_min_max(
                    Pos2::new(mass_right_x - actual_mass_w, full_rect.top()),
                    Pos2::new(mass_right_x, full_rect.bottom()),
                );
                ui.allocate_new_ui(
                    egui::UiBuilder::new()
                        .max_rect(mass_rect)
                        .layout(egui::Layout::left_to_right(egui::Align::Center)),
                    |ui| {
                        ui.set_clip_rect(mass_rect);
                        let mut rt = RichText::new(&mass_text).small().color(mass_color);
                        if mass_strong {
                            rt = rt.strong();
                        }
                        ui.add(egui::Label::new(rt).truncate())
                            .on_hover_text(&mass_hover);
                    },
                );
                mass_rect.left()
            } else {
                fixed_right_left_x
            };

            // 3. Render left-aligned mode, selection, thread banner, and strictly bounded
            // truncated `status_toast` strictly to the left of `right_used_left_x`.
            let left_max_x = (right_used_left_x - 8.0).max(full_rect.left());
            let left_bounds = Rect::from_min_max(
                full_rect.left_top(),
                Pos2::new(left_max_x, full_rect.bottom()),
            );

            ui.allocate_new_ui(
                egui::UiBuilder::new()
                    .max_rect(left_bounds)
                    .layout(egui::Layout::left_to_right(egui::Align::Center)),
                |ui| {
                    ui.set_clip_rect(left_bounds);
                    ui.spacing_mut().item_spacing.x = if compact_narrow { 4.0 } else { 6.0 };

                    // 1. Background job indicator OR active mode/command
                    let lang = panels.ui_lang;
                    if let Some(job_lbl) = worker_busy_label {
                        ui.colored_label(
                            tk.accent_info,
                            RichText::new(format!(
                                "{}: {job_lbl}...",
                                tr(lang, "RECHNET", "COMPUTING")
                            ))
                            .strong()
                            .small(),
                        );
                        ui.separator();
                    }
                    if awaiting_sketch_plane {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(tr(
                                lang,
                                "SKIZZE: Ebene oder Planfläche wählen (Esc)",
                                "SKETCH: Select plane or planar face (Esc)",
                            ))
                            .strong()
                            .small(),
                        );
                    } else if let Some(cmd) = pending_cmd {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(format!(
                                "{}: {}",
                                tr(lang, "BEFEHL", "COMMAND"),
                                cmd.cmd_type.title_de()
                            ))
                            .strong()
                            .small(),
                        );
                    } else {
                        let mode = match tool {
                            ViewportTool::Select if center_mode == CenterMode::Assembly => {
                                tr(lang, "Baugruppen-Modus", "Assembly Mode")
                            }
                            ViewportTool::Select => tr(lang, "Teile-Modus", "Part Mode"),
                            ViewportTool::Measure => tr(
                                lang,
                                "MESSMODUS (2 Elemente klicken)",
                                "MEASURE MODE (click 2 items)",
                            ),
                        };
                        ui.label(
                            RichText::new(mode)
                                .strong()
                                .small()
                                .color(tk.text_primary),
                        );
                    }
                    ui.separator();

                    // 2. Always-visible Selection Summary
                    let sel_txt = format_selection_summary_lang(
                        lang,
                        selection,
                        selected_plane,
                        selected_plane_label,
                    );
                    let has_sel = selection.total_count() > 0 || selected_plane.is_some();
                    ui.label(
                        RichText::new(format!("{}: {sel_txt}", tr(lang, "Auswahl", "Selection")))
                            .small()
                            .strong()
                            .color(if has_sel {
                                tk.accent_primary
                            } else {
                                tk.text_muted
                            }),
                    );
                    ui.separator();

                    if let Some(thread_banner) =
                        format_detected_thread_banner(&ctrl.detected_threads, selection)
                    {
                        if ui.available_width() > 140.0 {
                            ui.label(
                                RichText::new(thread_banner)
                                    .small()
                                    .strong()
                                    .color(tk.accent_info),
                            );
                            ui.separator();
                        }
                    }

                    // 3. Status message / toast: color-coded by `status_level` & strictly truncated
                    if !status_toast.trim().is_empty() && ui.available_width() > 16.0 {
                        let display_toast = match status_level {
                            StatusToastLevel::Error => {
                                let localized = localize_error_message_de(status_toast);
                                let lower = localized.to_lowercase();
                                if lower.starts_with("fehler") {
                                    localized
                                } else {
                                    format!("FEHLER: {localized}")
                                }
                            }
                            _ => status_toast.to_string(),
                        };
                        let toast_rt = match status_level {
                            StatusToastLevel::Error => RichText::new(&display_toast)
                                .small()
                                .strong()
                                .color(tk.accent_primary),
                            StatusToastLevel::Warning => RichText::new(&display_toast)
                                .small()
                                .strong()
                                .color(tk.accent_warning),
                            StatusToastLevel::Success => {
                                RichText::new(&display_toast)
                                    .small()
                                    .color(tk.accent_success)
                            }
                            StatusToastLevel::Info => {
                                RichText::new(&display_toast)
                                    .small()
                                    .color(tk.text_primary)
                            }
                        };
                        ui.add(egui::Label::new(toast_rt).truncate())
                            .on_hover_text(&display_toast);
                    }
                },
            );

            ui.advance_cursor_after_rect(full_rect);
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::BasePlane;

    #[test]
    fn selection_summary_formats_face_edge_plane_and_body_cleanly() {
        let mut sel = SelectionEngine::default();
        assert_eq!(format_selection_summary(&sel, None, None), "Keine");

        sel.selected_faces = vec![4];
        assert_eq!(format_selection_summary(&sel, None, None), "Fläche #4");

        sel.selected_faces.clear();
        sel.selected_edges = vec![2];
        assert_eq!(format_selection_summary(&sel, None, None), "Kante #2");

        assert_eq!(
            format_selection_summary(&sel, Some(PlaneTarget::Standard(BasePlane::Front)), None),
            "Ebene: Vorne"
        );

        sel.selected_edges.clear();
        sel.body_selected = true;
        assert_eq!(
            format_selection_summary(&sel, None, None),
            "Volumenkörper (1)"
        );
    }

    #[test]
    fn cursor_coords_formatter_handles_some_and_none() {
        let s = format_cursor_coords(Some([12.5, -3.2, 40.0]));
        assert!(
            s.contains("12.5") && s.contains("-3.2") && s.contains("40.0") && s.ends_with("mm")
        );
        let empty = format_cursor_coords(None);
        assert!(
            empty.contains("X:")
                && empty.contains("Y:")
                && empty.contains("Z:")
                && empty.ends_with("mm")
        );
        let inch = format_cursor_coords_unit(Some([25.4, -50.8, 0.0]), UnitSystem::Inch);
        assert!(
            inch.contains("1.000") && inch.contains("-2.000") && inch.ends_with("in"),
            "unexpected inch coords: {inch}"
        );
        let empty_in = format_cursor_coords_unit(None, UnitSystem::Inch);
        assert!(empty_in.ends_with("in"));
    }

    #[test]
    fn detected_thread_banner_formats_recognized_internal_m8() {
        let mut t = DetectedThread::explicit(
            9,
            "M8",
            8.0,
            1.25,
            6.8,
            15.0,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            true,
            false,
            false,
        );
        t.source = ThreadDetectionSource::IsoCoreDrillMatch;
        let mut sel = SelectionEngine::default();
        assert!(format_detected_thread_banner(&[t.clone()], &sel).is_none());

        sel.selected_faces = vec![9];
        assert_eq!(
            format_detected_thread_banner(&[t.clone()], &sel).as_deref(),
            Some("Heuristischer Kernloch-Hinweis (kein verifiziertes Gewinde): ~M8 x 1,25 (Innen, Kernloch)")
        );
        t.source = ThreadDetectionSource::ExplicitFeature;
        assert_eq!(
            format_detected_thread_banner(&[t], &sel).as_deref(),
            Some("Gewinde erkannt: M8 x 1,25 (Innen, Feature)")
        );
    }

    #[test]
    fn status_toast_level_infers_error_warning_success_and_info_accurately() {
        assert_eq!(
            StatusToastLevel::infer_from_text("FEHLER: Datei nicht gefunden"),
            StatusToastLevel::Error
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("Öffnen fehlgeschlagen: Zugriff verweigert"),
            StatusToastLevel::Error
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("Export blockiert: ungültiger Zustand"),
            StatusToastLevel::Error
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("Sidecar abgelehnt"),
            StatusToastLevel::Error
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("Fehler: STEP-Import"),
            StatusToastLevel::Error
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("WARNUNG: Modell veraltet"),
            StatusToastLevel::Warning
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("DRIFT erkannt"),
            StatusToastLevel::Warning
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("Laden abgebrochen"),
            StatusToastLevel::Warning
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("Gespeichert: /tmp/flansch.hcad"),
            StatusToastLevel::Success
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("Geöffnet: spannflansch.hcad"),
            StatusToastLevel::Success
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("STEP erfolgreich importiert"),
            StatusToastLevel::Success
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("Bereit"),
            StatusToastLevel::Info
        );
        assert_eq!(
            StatusToastLevel::infer_from_text("OK: Alle Features ohne Fehler aufgebaut"),
            StatusToastLevel::Info
        );
    }

    #[test]
    fn status_bar_headless_layout_has_zero_overlap_and_red_error_at_1024_1280_1480() {
        use crate::ui::theme::{
            apply_hainbuch_theme_mode, ThemeMode, CAD_GREEN, CAD_MUTED, HAINBUCH_RED,
        };
        use egui::{Color32, Vec2};
        use hainbuch_core::PartDocument;

        fn collect_colored_texts(out: &egui::FullOutput) -> Vec<(String, Rect, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect, Color32)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = ts.galley.rect.translate(ts.pos.to_vec2());
                        let col = ts
                            .galley
                            .job
                            .sections
                            .first()
                            .map(|s| s.format.color)
                            .filter(|c| *c != Color32::PLACEHOLDER)
                            .unwrap_or(ts.fallback_color);
                        acc.push((ts.galley.text().to_string(), rect, col));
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

        let ctrl = DocumentController::new(PartDocument::empty("Leer"));
        let sel = SelectionEngine::default();
        let empty_bvh = MeshBvh::default();
        let long_error = format!(
            "FEHLER: STEP-Import fehlgeschlagen für /Users/konstruktion/sehr_langer_projektpfad/spannmittel/baugruppe_2026_rev14/gehaeuse_dn110_defekt.step — Keine gültige 3D-Geometrie enthalten (Code 4042) [{}]",
            "x".repeat(40)
        );
        assert!(long_error.len() >= 180);

        for (w, h) in [(1024.0_f32, 640.0_f32), (1280.0, 720.0), (1480.0, 920.0)] {
            let ctx = egui::Context::default();
            apply_hainbuch_theme_mode(&ctx, ThemeMode::Light);
            let mut panels = PanelVisibility::default();
            let raw = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h))),
                ..Default::default()
            };
            let _ = ctx.run(raw.clone(), |ctx| {
                draw_status_bar_with_level(
                    ctx,
                    &ctrl,
                    &mut panels,
                    None,
                    false,
                    None,
                    ViewportTool::Select,
                    &sel,
                    None,
                    None,
                    Some([12.5, -3.2, 40.0]),
                    &empty_bvh,
                    &long_error,
                    "Metal",
                    0,
                    StatusToastLevel::Error,
                );
            });
            let out = ctx.run(raw, |ctx| {
                draw_status_bar_with_level(
                    ctx,
                    &ctrl,
                    &mut panels,
                    None,
                    false,
                    None,
                    ViewportTool::Select,
                    &sel,
                    None,
                    None,
                    Some([12.5, -3.2, 40.0]),
                    &empty_bvh,
                    &long_error,
                    "Metal",
                    0,
                    StatusToastLevel::Error,
                );
            });

            let texts = collect_colored_texts(&out);
            // 1. Error status toast must render in HAINBUCH_RED
            let err_item = texts
                .iter()
                .find(|(t, _, _)| t.contains("FEHLER"))
                .unwrap_or_else(|| panic!("Expected red FEHLER toast at {w}x{h}, got: {texts:?}"));
            assert_eq!(
                err_item.2, HAINBUCH_RED,
                "Error status toast must render in HAINBUCH_RED at {w}x{h}"
            );

            // 2. Responsive tier check: compact "Info" pill below 1380 px, full GPU/RAM at 1480 px
            if w < 1380.0 {
                assert!(
                    texts.iter().any(|(t, _, _)| t == "Info"),
                    "Expected compact Info hover pill at {w}x{h}, got: {texts:?}"
                );
            } else {
                assert!(
                    texts.iter().any(|(t, _, _)| t.starts_with("GPU:")),
                    "Expected full GPU telemetry at {w}x{h}, got: {texts:?}"
                );
                assert!(
                    texts.iter().any(|(t, _, _)| t.starts_with("RAM:")),
                    "Expected full RAM telemetry at {w}x{h}, got: {texts:?}"
                );
            }

            // 3. Neither BVH: 0Tri/0N nor MCP (when count == 0) may render in CAD_GREEN
            for (t, _, col) in &texts {
                if t.contains("BVH: 0Tri/0N") || t == "MCP" {
                    assert_ne!(
                        *col, CAD_GREEN,
                        "Idle/zero badge '{t}' must NEVER be green at {w}x{h}"
                    );
                    assert_eq!(*col, CAD_MUTED, "Idle/zero badge '{t}' must be CAD_MUTED");
                }
            }

            // 3. Pairwise non-overlap check across ALL rendered text labels in the status bar
            for i in 0..texts.len() {
                for j in (i + 1)..texts.len() {
                    let a = texts[i].1;
                    let b = texts[j].1;
                    let inter = a.intersect(b);
                    let overlap_w = (inter.max.x - inter.min.x).max(0.0);
                    let overlap_h = (inter.max.y - inter.min.y).max(0.0);
                    assert!(
                        overlap_w <= 0.5 || overlap_h <= 0.5,
                        "Status bar overlap detected at {w}x{h} between '{}' ({a:?}) and '{}' ({b:?})",
                        texts[i].0,
                        texts[j].0
                    );
                }
            }
        }
    }

    #[test]
    fn status_bar_narrow_resize_and_dark_theme_no_clip_no_overlap_wcag_contrast() {
        use crate::ui::theme::{
            apply_hainbuch_theme_mode, wcag_contrast_ratio, ThemeMode, ThemeTokens,
        };
        use egui::{Color32, Vec2};
        use hainbuch_core::PartDocument;

        fn collect_texts(out: &egui::FullOutput) -> Vec<(String, Rect, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect, Color32)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = ts.galley.rect.translate(ts.pos.to_vec2());
                        let col = ts
                            .galley
                            .job
                            .sections
                            .first()
                            .map(|s| s.format.color)
                            .filter(|c| *c != Color32::PLACEHOLDER)
                            .unwrap_or(ts.fallback_color);
                        acc.push((ts.galley.text().to_string(), rect, col));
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

        let ctrl = DocumentController::new(PartDocument::empty("Leer"));
        let sel = SelectionEngine::default();
        let empty_bvh = MeshBvh::default();
        let toast = "Geöffnet: spannflansch_dn110.hcad — Bereit für Konstruktion";

        for mode in [ThemeMode::Light, ThemeMode::Dark] {
            let tk = ThemeTokens::for_mode(mode);
            for (w, h) in [
                (900.0_f32, 600.0_f32),
                (1024.0, 640.0),
                (1280.0, 720.0),
                (1480.0, 920.0),
            ] {
                let ctx = egui::Context::default();
                apply_hainbuch_theme_mode(&ctx, mode);
                let mut panels = PanelVisibility::default();
                let raw = egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h))),
                    ..Default::default()
                };
                let mut out = Default::default();
                for _ in 0..2 {
                    out = ctx.run(raw.clone(), |ctx| {
                        draw_status_bar_with_level(
                            ctx,
                            &ctrl,
                            &mut panels,
                            None,
                            false,
                            None,
                            ViewportTool::Select,
                            &sel,
                            None,
                            None,
                            Some([10.0, 20.0, 30.0]),
                            &empty_bvh,
                            toast,
                            "Metal",
                            0,
                            StatusToastLevel::Success,
                        );
                    });
                }

                let texts = collect_texts(&out);
                assert!(
                    texts.iter().any(|(t, _, _)| t.contains("Geöffnet")),
                    "Status toast must remain visible at {w}x{h} ({mode:?}), got: {texts:?}"
                );
                assert!(
                    texts.iter().any(|(t, _, _)| t.contains("MMGS")),
                    "Units button must remain visible at {w}x{h} ({mode:?})"
                );

                // Every status bar text must stay inside the viewport horizontally and have >= 4.5 contrast
                for (t, r, col) in &texts {
                    assert!(
                        r.left() >= -1.0 && r.right() <= w + 1.0,
                        "Status bar text '{t}' clipped horizontally ({r:?}) at {w}x{h}"
                    );
                    let ratio = wcag_contrast_ratio(*col, tk.status_bg);
                    assert!(
                        ratio >= 4.5,
                        "Status bar text '{t}' contrast {ratio:.2}:1 < 4.5 in {mode:?} (fg={col:?}, bg={:?})",
                        tk.status_bg
                    );
                }

                // Zero pairwise text overlap
                for i in 0..texts.len() {
                    for j in (i + 1)..texts.len() {
                        let inter = texts[i].1.intersect(texts[j].1);
                        let ow = (inter.max.x - inter.min.x).max(0.0);
                        let oh = (inter.max.y - inter.min.y).max(0.0);
                        assert!(
                            ow <= 0.5 || oh <= 0.5,
                            "Status bar overlap at {w}x{h} ({mode:?}) between '{}' ({:?}) and '{}' ({:?})",
                            texts[i].0,
                            texts[i].1,
                            texts[j].0,
                            texts[j].1
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn c19c9_bug3_status_bar_shows_assembly_mass_in_assembly_mode_not_part_mass() {
        use crate::ui::theme::{
            apply_hainbuch_theme_mode, wcag_contrast_ratio, ThemeMode, ThemeTokens,
        };
        use egui::{Color32, Vec2};
        use hainbuch_core::PartDocument;

        fn collect_texts(out: &egui::FullOutput) -> Vec<(String, Rect, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect, Color32)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = ts.galley.rect.translate(ts.pos.to_vec2());
                        let col = ts
                            .galley
                            .job
                            .sections
                            .first()
                            .map(|s| s.format.color)
                            .filter(|c| *c != Color32::PLACEHOLDER)
                            .unwrap_or(ts.fallback_color);
                        acc.push((ts.galley.text().to_string(), rect, col));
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

        let ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        assert!(
            ctrl.doc.has_verified_material() && ctrl.mass_grams > 1000.0,
            "Sample flange should have verified single-part mass (~1.635 kg), got {}",
            ctrl.mass_grams
        );
        let part_mass_str = UnitSystem::Mm.format_mass_grams(ctrl.mass_grams);
        let sel = SelectionEngine::default();
        let empty_bvh = MeshBvh::default();

        let render_case = |mode: ThemeMode,
                           w: f32,
                           cm: CenterMode,
                           asm: Option<&StatusBarAssemblySummary>|
         -> Vec<(String, Rect, Color32)> {
            let ctx = egui::Context::default();
            apply_hainbuch_theme_mode(&ctx, mode);
            let mut panels = PanelVisibility::default();
            let raw = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(w, 720.0))),
                ..Default::default()
            };
            let mut out = Default::default();
            for _ in 0..2 {
                out = ctx.run(raw.clone(), |ctx| {
                    draw_status_bar_with_assembly(
                        ctx,
                        &ctrl,
                        &mut panels,
                        None,
                        false,
                        None,
                        ViewportTool::Select,
                        &sel,
                        None,
                        None,
                        None,
                        &empty_bvh,
                        "Baugruppe aktiv",
                        "Metal",
                        0,
                        StatusToastLevel::Info,
                        cm,
                        asm,
                    );
                });
            }
            collect_texts(&out)
        };

        let verified_asm = StatusBarAssemblySummary {
            component_count: 2,
            total_volume_mm3: 416_800.0,
            verified_total_mass_grams: Some(3270.0),
            all_materials_verified: true,
            any_material_drift: false,
            build_ms: 14.2,
        };
        let unverified_asm = StatusBarAssemblySummary {
            component_count: 2,
            total_volume_mm3: 416_800.0,
            verified_total_mass_grams: None,
            all_materials_verified: false,
            any_material_drift: false,
            build_ms: 14.2,
        };
        let drift_asm = StatusBarAssemblySummary {
            component_count: 2,
            total_volume_mm3: 416_800.0,
            verified_total_mass_grams: Some(3270.0),
            all_materials_verified: true,
            any_material_drift: true,
            build_ms: 14.2,
        };

        for mode in [ThemeMode::Light, ThemeMode::Dark] {
            let tk = ThemeTokens::for_mode(mode);

            // 1. Assembly mode with verified assembly mass -> shows 3.270 kg, NEVER single-part 1.635 kg
            for w in [1024.0_f32, 1280.0] {
                let texts = render_case(mode, w, CenterMode::Assembly, Some(&verified_asm));
                assert!(
                    texts.iter().any(
                        |(t, _, _)| t.contains("Baugruppe (2 Komp.)") && t.contains("3.270 kg")
                    ),
                    "Expected assembly mass '3.270 kg' at {w}px ({mode:?}), got: {texts:?}"
                );
                assert!(
                    !texts.iter().any(|(t, _, _)| t.contains(&part_mass_str)),
                    "Single-part mass '{part_mass_str}' leaked into Assembly status bar at {w}px ({mode:?}): {texts:?}"
                );
                for (t, _, col) in &texts {
                    let cr = wcag_contrast_ratio(*col, tk.status_bg);
                    assert!(
                        cr >= 4.5,
                        "Assembly status bar text '{t}' contrast {cr:.2} < 4.5 in {mode:?}"
                    );
                }
            }

            // 2. Assembly mode with unverified material -> red UNBEKANNT / N/A, never single-part mass
            let texts_unv = render_case(mode, 1280.0, CenterMode::Assembly, Some(&unverified_asm));
            let unv_item = texts_unv
                .iter()
                .find(|(t, _, _)| t.contains("Baugruppe (2 Komp.): Masse UNBEKANNT / N/A"))
                .unwrap_or_else(|| {
                    panic!(
                        "Expected unverified assembly mass warning in {mode:?}, got: {texts_unv:?}"
                    )
                });
            assert_eq!(unv_item.2, tk.accent_primary);
            assert!(
                !texts_unv.iter().any(|(t, _, _)| t.contains(&part_mass_str)),
                "Single-part mass leaked when assembly material is unverified"
            );

            // 3. Assembly mode with material drift -> red Baugruppe DRIFT, never single-part mass
            let texts_drift = render_case(mode, 1280.0, CenterMode::Assembly, Some(&drift_asm));
            let drift_item = texts_drift
                .iter()
                .find(|(t, _, _)| t.contains("Baugruppe DRIFT: Masse UNBEKANNT / N/A"))
                .unwrap_or_else(|| {
                    panic!("Expected assembly DRIFT warning in {mode:?}, got: {texts_drift:?}")
                });
            assert_eq!(drift_item.2, tk.accent_primary);
            assert!(
                !texts_drift
                    .iter()
                    .any(|(t, _, _)| t.contains(&part_mass_str)),
                "Single-part mass leaked when assembly has drift"
            );

            // 4. Assembly mode before first solve (None) -> "Baugruppe: noch nicht geloest", never single-part mass
            let texts_none = render_case(mode, 1280.0, CenterMode::Assembly, None);
            assert!(
                texts_none
                    .iter()
                    .any(|(t, _, _)| t.contains("Baugruppe: noch nicht geloest")),
                "Expected 'Baugruppe: noch nicht geloest' in {mode:?}, got: {texts_none:?}"
            );
            assert!(
                !texts_none
                    .iter()
                    .any(|(t, _, _)| t.contains(&part_mass_str)),
                "Single-part mass leaked when assembly is not yet solved"
            );

            // 5. Part mode (Viewport3D) still displays single-part mass normally
            let texts_part = render_case(mode, 1280.0, CenterMode::Viewport3D, Some(&verified_asm));
            assert!(
                texts_part
                    .iter()
                    .any(|(t, _, _)| t.contains(&part_mass_str)),
                "Part mode must still show single-part mass '{part_mass_str}', got: {texts_part:?}"
            );
            assert!(
                !texts_part.iter().any(|(t, _, _)| t.contains("Baugruppe (")),
                "Assembly mass should not appear in Viewport3D part mode"
            );
        }
    }
}
