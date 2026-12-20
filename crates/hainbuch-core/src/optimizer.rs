//! Closed-loop parametric part optimizer operating directly on `PartDocument`.
//!
//! Every mutation executes first on a cloned document, verifies zero OpenCASCADE rebuild
//! diagnostics, evaluates exact B-Rep mass properties / ISO 1940-1 dynamic balance /
//! ISO 1101 metrology / KSS CFD scorecards, and commits back to `*doc` only when valid
//! and strictly verified.

use crate::drawing::{GdtCallout, GdtSymbol};
use crate::eval::{RebuildCache, RebuildOutput, Severity};
use crate::metrology::{
    compute_balancing_report, inspect_brep_metrology, BalancingAxis, Iso1940Grade,
};
use crate::openfoam::{compute_kss_windage_analysis, infer_openfoam_config_from_part};
use crate::tolerance_scan::{ToleranceCategory, ToleranceScanReport, TrafficLight};
use crate::{BasePlane, CoreError, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

// ============================================================================
// 1. Engineering Snapshot & Configuration Types
// ============================================================================

/// Quantified multi-physics engineering scorecard for a rebuilt `PartDocument`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartEngineeringSnapshot {
    pub mass_kg: f64,
    pub volume_mm3: f64,
    pub face_count: usize,
    pub triangle_count: usize,
    pub mesh_watertight: bool,
    pub eccentricity_um: f64,
    pub balancing_g_mm_s: f64,
    #[serde(default)]
    pub dynamic_g_mm_s: f64,
    #[serde(default)]
    pub couple_unbalance_g_mm2: f64,
    pub balancing_grade: String,
    pub centrifugal_unbalance_force_n: f64,
    pub max_radial_runout_um: f64,
    pub pmi_gdt_count: usize,
    pub kss_flow_l_min: f64,
    pub windage_loss_w: f64,
}

/// Captures a complete Before/After engineering snapshot (mass, mesh watertightness,
/// ISO 1940-1 dynamic balance, ISO 1101 radial TIR, PMI GD&T count, and KSS/windage CFD).
pub fn capture_engineering_snapshot(
    doc: &PartDocument,
    rpm: f64,
    axis: BalancingAxis,
    target_grade: Iso1940Grade,
) -> Result<PartEngineeringSnapshot, CoreError> {
    let build = doc.rebuild(0.25);
    capture_engineering_snapshot_from_build(doc, &build, rpm, axis, target_grade)
}

fn capture_engineering_snapshot_from_build(
    doc: &PartDocument,
    build: &RebuildOutput,
    rpm: f64,
    axis: BalancingAxis,
    target_grade: Iso1940Grade,
) -> Result<PartEngineeringSnapshot, CoreError> {
    let solid = build.solid.as_ref().ok_or_else(|| {
        CoreError::InvalidDocument(
            "Bauteil-Snapshot fehlgeschlagen: Kein gültiger B-Rep-Festkörper vorhanden.".into(),
        )
    })?;

    let mp = &build.mass_props;
    let volume_mm3 = if mp.volume_mm3.is_finite() && mp.volume_mm3 > 0.0 {
        mp.volume_mm3
    } else {
        0.0
    };
    let density = doc.material.density_g_cm3();
    let mass_kg = volume_mm3 * density * 1.0e-6;
    let face_count = if mp.num_faces > 0 {
        mp.num_faces as usize
    } else {
        build.mesh.faces.len()
    };
    let triangle_count = build.mesh.indices.len() / 3;
    let mesh_quality = build.mesh.audit_mesh_quality(Some(volume_mm3));

    let inertia = solid.inertia_tensor();
    let bal = compute_balancing_report(
        mp,
        &inertia,
        density,
        axis,
        [0.0, 0.0, 0.0],
        rpm,
        target_grade,
        None,
    );

    let metro = inspect_brep_metrology(solid, &build.mesh, &doc.pmi_datums, &doc.pmi_gdt, None);

    let mut cfd_cfg = infer_openfoam_config_from_part(doc, Some(build));
    if rpm.is_finite() && rpm >= 0.0 {
        cfd_cfg.spindle_rpm = rpm;
    }
    let cfd = compute_kss_windage_analysis(&cfd_cfg);

    Ok(PartEngineeringSnapshot {
        mass_kg,
        volume_mm3,
        face_count,
        triangle_count,
        mesh_watertight: mesh_quality.watertight,
        eccentricity_um: bal.eccentricity_um,
        balancing_g_mm_s: bal.g_value_mm_s,
        dynamic_g_mm_s: bal.dynamic_g_value_mm_s,
        couple_unbalance_g_mm2: bal.couple_unbalance_g_mm2,
        balancing_grade: bal.achieved_grade,
        centrifugal_unbalance_force_n: bal.centrifugal_unbalance_force_n,
        max_radial_runout_um: metro.max_radial_runout_um,
        pmi_gdt_count: doc.pmi_gdt.len(),
        kss_flow_l_min: cfd.total_flow_l_min,
        windage_loss_w: cfd.windage_power_loss_w,
    })
}

/// Configuration for closed-loop ISO 1940-1 parametric balance-hole insertion.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AutoBalanceConfig {
    pub rpm: f64,
    pub axis: BalancingAxis,
    pub target_grade: Iso1940Grade,
    pub drill_from_top: bool,
    pub max_hole_dia_mm: f64,
    pub max_hole_depth_mm: f64,
    pub min_wall_margin_mm: f64,
}

impl Default for AutoBalanceConfig {
    fn default() -> Self {
        Self {
            rpm: 6000.0,
            axis: BalancingAxis::Y,
            target_grade: Iso1940Grade::G2_5,
            drill_from_top: false,
            max_hole_dia_mm: 16.0,
            max_hole_depth_mm: 30.0,
            min_wall_margin_mm: 6.0,
        }
    }
}

/// Quantified Before/After result returned by every parametric optimization action.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OptimizationActionResult {
    pub action_name: String,
    pub applied: bool,
    pub feature_id_added: Option<u32>,
    pub summary_de: String,
    pub details_de: Vec<String>,
    pub before: PartEngineeringSnapshot,
    pub after: PartEngineeringSnapshot,
}

// ============================================================================
// 2. Mutation 1: Closed-Loop ISO 1940-1 Auto-Balance Hole Insertion
// ============================================================================

#[derive(Debug, Clone)]
struct BalanceCandidate {
    plane: PlaneRef,
    x_mm: f64,
    y_mm: f64,
    r_drill_mm: f64,
    diameter_mm: f64,
    depth_mm: f64,
    g_value_mm_s: f64,
    volume_removed_mm3: f64,
    passes_used: u32,
}

/// Computes exact CoG unbalance and inserts a closed-loop empirically calibrated
/// `FeatureKind::HoleWizard` (`"Wuchtbohrung_ISO1940_Auto"`) on the heavy side of the rotor
/// to pull `G` down to or below `cfg.target_grade` with zero OCCT rebuild errors.
pub fn apply_auto_balance_hole(
    doc: &mut PartDocument,
    cfg: &AutoBalanceConfig,
) -> Result<OptimizationActionResult, CoreError> {
    if !cfg.rpm.is_finite() || cfg.rpm <= 0.0 {
        return Err(CoreError::InvalidDocument(
            "Ungültige Drehzahl für Auto-Auswuchten (rpm muss endlich und > 0 sein).".into(),
        ));
    }
    if !cfg.max_hole_dia_mm.is_finite() || cfg.max_hole_dia_mm < 2.0 {
        return Err(CoreError::InvalidDocument(
            "Ungültiger maximaler Bohrungsdurchmesser (muss endlich und >= 2,0 mm sein).".into(),
        ));
    }
    if !cfg.max_hole_depth_mm.is_finite() || cfg.max_hole_depth_mm < 1.0 {
        return Err(CoreError::InvalidDocument(
            "Ungültige maximale Bohrtiefe (muss endlich und >= 1,0 mm sein).".into(),
        ));
    }
    if !cfg.min_wall_margin_mm.is_finite() || cfg.min_wall_margin_mm < 0.5 {
        return Err(CoreError::InvalidDocument(
            "Ungültige Mindestwandstärke (muss endlich und >= 0,5 mm sein).".into(),
        ));
    }
    let rpm = cfg.rpm;
    let max_dia = cfg.max_hole_dia_mm;
    let max_depth = cfg.max_hole_depth_mm;
    let wall_margin = cfg.min_wall_margin_mm;

    let mut cache = RebuildCache::default();
    let build_before = doc.rebuild_incremental(&mut cache, 0.25);
    let before = capture_engineering_snapshot_from_build(
        doc,
        &build_before,
        rpm,
        cfg.axis,
        cfg.target_grade,
    )?;

    if before.balancing_g_mm_s <= cfg.target_grade.max_mm_s() + 1.0e-9 {
        return Ok(OptimizationActionResult {
            action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de: format!(
                "Bauteil erfüllt bereits {} (G = {:.3} mm/s <= {:.1} mm/s) - keine Wuchtbohrung erforderlich.",
                cfg.target_grade.label(),
                before.balancing_g_mm_s,
                cfg.target_grade.max_mm_s()
            ),
            details_de: vec![format!(
                "Restexzentrizität e = {:.2} µm bei {:.0} rpm ({}).",
                before.eccentricity_um, rpm, before.balancing_grade
            )],
            after: before.clone(),
            before,
        });
    }

    // If re-balancing a part that already has an auto-balance hole, calibrate against a clean base
    // with the prior auto-balance hole(s) removed so we replace it cleanly instead of drilling air.
    let had_prior_balance_hole = doc
        .features
        .iter()
        .any(|f| !f.suppressed && f.name == "Wuchtbohrung_ISO1940_Auto");
    let mut base_doc = doc.clone();
    if had_prior_balance_hole {
        base_doc
            .features
            .retain(|f| f.name != "Wuchtbohrung_ISO1940_Auto");
    }
    let build_base = if had_prior_balance_hole {
        base_doc.rebuild_incremental(&mut cache, 0.25)
    } else {
        build_before
    };
    let mp_before = &build_base.mass_props;
    let density = doc.material.density_g_cm3();
    let mass_g_before = mp_before.volume_mm3 * density * 1.0e-3;
    let omega = 2.0 * PI * rpm / 60.0;

    // Extract heavy-side transverse CoG components (e_a, e_b) and outer radius perpendicular to spin axis
    let (e_a, e_b, r_outer) = transverse_cog_and_outer_radius(mp_before, cfg.axis);
    let e_mm = e_a.hypot(e_b);
    let min_possible_dia = 2.0_f64.min(max_dia);
    if e_mm <= 1.0e-9 || r_outer <= 2.0 * wall_margin + min_possible_dia {
        return Ok(OptimizationActionResult {
            action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de:
                "Geometrie bietet keinen ausreichenden Bauraum für eine sichere Wuchtbohrung."
                    .to_string(),
            details_de: vec![format!(
                "Außenradius R = {:.1} mm, Mindestwandstärke = {:.1} mm.",
                r_outer, wall_margin
            )],
            after: before.clone(),
            before,
        });
    }

    // Unit vector pointing strictly toward the HEAVY side (+CoG):
    // removing mass via drilling MUST occur on the heavy side to pull CoG back toward (0, 0).
    let (u_a, u_b) = (e_a / e_mm, e_b / e_mm);
    let u_before_g_mm = mass_g_before * e_mm;

    let candidate_fracs: [f64; 5] = [0.78, 0.72, 0.68, 0.62, 0.56];
    let mut best: Option<(BalanceCandidate, RebuildOutput)> = None;
    let target_g = cfg.target_grade.max_mm_s();

    for &frac in &candidate_fracs {
        let r_min = (wall_margin + 0.5 * min_possible_dia).min(r_outer * 0.5);
        let r_max = r_outer - wall_margin - 0.5 * min_possible_dia;
        if r_max < r_min {
            continue;
        }
        let r_drill = (frac * r_outer).clamp(r_min, r_max);
        if r_drill <= 1.0 {
            continue;
        }
        // Strictly enforce outer wall margin and spin-axis clearance at this specific drill radius
        let dia_outer_limit = 2.0 * (r_outer - r_drill - wall_margin);
        let dia_inner_limit = 2.0 * (r_drill - 1.0);
        let dia_cap = max_dia.min(dia_outer_limit).min(dia_inner_limit);
        if !dia_cap.is_finite() || dia_cap < 2.0 {
            continue;
        }

        // Theoretical steel volume to remove at r_drill: dV = (m * e / r_drill) / (rho [g/mm³])
        let dv_req_mm3 = (u_before_g_mm / r_drill) / (density * 1.0e-3);
        let mut dia = choose_clean_drill_diameter(dv_req_mm3, dia_cap, max_depth);
        let area = 0.25 * PI * dia * dia;
        let depth_est = (dv_req_mm3 / area).clamp(3.0, max_depth);

        let (plane, x_mm, y_mm) =
            balance_hole_plane_and_xy(mp_before, cfg.axis, cfg.drill_from_top, r_drill, u_a, u_b);

        // Pass 1: initial analytical depth (ensure >= 8 mm probe if initial estimate is very shallow
        // so recessed faces like AP140 centering spigots still engage solid material).
        let depth_1 = depth_est.clamp(3.0, max_depth);
        let Some(eval_1) = evaluate_balance_hole_candidate(
            &base_doc, &mut cache, plane, x_mm, y_mm, dia, depth_1, density, omega, cfg.axis, u_a,
            u_b,
        ) else {
            continue;
        };

        let mut delta_u_1 = u_before_g_mm - eval_1.u_proj_g_mm;
        let mut d1_active = depth_1;
        let mut eval_1_active = eval_1;

        // If a recessed flange face prevented cutting solid steel at shallow depth_1, retry deeper probe
        if delta_u_1 <= 1.0e-3 * u_before_g_mm && depth_1 < max_depth * 0.65 {
            let probe_depth = (depth_1 + 8.0).min(max_depth);
            if let Some(eval_probe) = evaluate_balance_hole_candidate(
                &base_doc,
                &mut cache,
                plane,
                x_mm,
                y_mm,
                dia,
                probe_depth,
                density,
                omega,
                cfg.axis,
                u_a,
                u_b,
            ) {
                delta_u_1 = u_before_g_mm - eval_probe.u_proj_g_mm;
                d1_active = probe_depth;
                eval_1_active = eval_probe;
            }
        }

        if delta_u_1 <= 1.0e-3 * u_before_g_mm {
            // Hole did not remove effective heavy-side mass at this radius (air/pocket); try next radius
            continue;
        }

        let mut best_for_r = (
            BalanceCandidate {
                plane,
                x_mm,
                y_mm,
                r_drill_mm: r_drill,
                diameter_mm: dia,
                depth_mm: d1_active,
                g_value_mm_s: eval_1_active.g_value_mm_s,
                volume_removed_mm3: (mp_before.volume_mm3 - eval_1_active.volume_mm3).max(0.0),
                passes_used: 1,
            },
            eval_1_active.build,
        );

        // Pass 2: Closed-loop empirical sensitivity s = Δ(m·e) / depth_1 -> calibrated depth_2
        let sensitivity = delta_u_1 / d1_active;
        let raw_depth_2 = u_before_g_mm / sensitivity;
        let mut same_dia_for_secant = true;
        let depth_2 = if raw_depth_2 > max_depth && dia < dia_cap - 0.05 {
            let needed_scale = (raw_depth_2 / (0.85 * max_depth)).sqrt();
            let new_dia = (dia * needed_scale).min(dia_cap);
            let adjusted = raw_depth_2 * (dia / new_dia).powi(2);
            dia = round_tenth(new_dia).min(dia_cap);
            same_dia_for_secant = false;
            adjusted.clamp(2.0, max_depth)
        } else {
            raw_depth_2.clamp(2.0, max_depth)
        };

        if (depth_2 - d1_active).abs() > 0.02 || !same_dia_for_secant {
            if let Some(eval_2) = evaluate_balance_hole_candidate(
                &base_doc, &mut cache, plane, x_mm, y_mm, dia, depth_2, density, omega, cfg.axis,
                u_a, u_b,
            ) {
                let u2_proj = eval_2.u_proj_g_mm;
                let g2 = eval_2.g_value_mm_s;
                let vol2 = eval_2.volume_mm3;
                if g2 < best_for_r.0.g_value_mm_s {
                    best_for_r = (
                        BalanceCandidate {
                            plane,
                            x_mm,
                            y_mm,
                            r_drill_mm: r_drill,
                            diameter_mm: dia,
                            depth_mm: depth_2,
                            g_value_mm_s: g2,
                            volume_removed_mm3: (mp_before.volume_mm3 - vol2).max(0.0),
                            passes_used: 2,
                        },
                        eval_2.build,
                    );
                }

                // Pass 3 (Secant Refinement): eliminates any air-gap / stepped-flange offset exactly
                if g2 > target_g * 0.35 && same_dia_for_secant && (depth_2 - d1_active).abs() > 0.05
                {
                    let slope = (eval_1_active.u_proj_g_mm - u2_proj) / (depth_2 - d1_active);
                    if slope > 1.0e-5 {
                        let depth_3_raw = depth_2 + u2_proj / slope;
                        let depth_3 = depth_3_raw.clamp(2.0, max_depth);
                        if (depth_3 - depth_2).abs() > 0.02 {
                            if let Some(eval_3) = evaluate_balance_hole_candidate(
                                &base_doc, &mut cache, plane, x_mm, y_mm, dia, depth_3, density,
                                omega, cfg.axis, u_a, u_b,
                            ) {
                                if eval_3.g_value_mm_s < best_for_r.0.g_value_mm_s {
                                    best_for_r = (
                                        BalanceCandidate {
                                            plane,
                                            x_mm,
                                            y_mm,
                                            r_drill_mm: r_drill,
                                            diameter_mm: dia,
                                            depth_mm: depth_3,
                                            g_value_mm_s: eval_3.g_value_mm_s,
                                            volume_removed_mm3: (mp_before.volume_mm3
                                                - eval_3.volume_mm3)
                                                .max(0.0),
                                            passes_used: 3,
                                        },
                                        eval_3.build,
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }

        let is_better = match &best {
            None => true,
            Some((prev, _)) => best_for_r.0.g_value_mm_s < prev.g_value_mm_s,
        };
        if is_better {
            best = Some(best_for_r);
        }

        // Early stop once target balance grade is comfortably beaten with high safety margin
        if let Some((ref cand, _)) = best {
            if cand.g_value_mm_s <= target_g * 0.5 {
                break;
            }
        }
    }

    let Some((winner, winner_build)) = best else {
        return Ok(OptimizationActionResult {
            action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de: "Keine fehlerfreie Wuchtbohrung im zulässigen Bauraum gefunden — Dokument unverändert.".to_string(),
            details_de: vec![format!(
                "Alle geprüften Radien (max. Ø{max_dia:.1} mm × {max_depth:.1} mm) ergaben keinen gültigen Materialabtrag auf der schweren Seite."
            )],
            after: before.clone(),
            before,
        });
    };

    if winner.g_value_mm_s >= before.balancing_g_mm_s - 1.0e-6 {
        return Ok(OptimizationActionResult {
            action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de: format!(
                "Keine Verbesserung gegenüber G = {:.2} mm/s erreicht — Dokument unverändert.",
                before.balancing_g_mm_s
            ),
            details_de: Vec::new(),
            after: before.clone(),
            before,
        });
    }

    // Commit winning feature directly into *doc (replacing any prior auto-balance hole cleanly)
    if had_prior_balance_hole {
        doc.features
            .retain(|f| f.name != "Wuchtbohrung_ISO1940_Auto");
    }
    let fid = doc.push_feature(
        "Wuchtbohrung_ISO1940_Auto",
        make_balance_hole_feature(
            winner.plane,
            winner.x_mm,
            winner.y_mm,
            winner.diameter_mm,
            winner.depth_mm,
        ),
    );
    let after = capture_engineering_snapshot_from_build(
        doc,
        &winner_build,
        rpm,
        cfg.axis,
        cfg.target_grade,
    )?;

    let improvement_pct = if before.balancing_g_mm_s > 1.0e-9 {
        (1.0 - after.balancing_g_mm_s / before.balancing_g_mm_s) * 100.0
    } else {
        0.0
    };
    let achieved_static_target = after.balancing_g_mm_s <= target_g + 1.0e-9;
    let achieved_dynamic_target = after.dynamic_g_mm_s <= target_g + 1.0e-9;
    let status_tag = if achieved_static_target && achieved_dynamic_target {
        format!(
            "Zielgüte {} statisch & dynamisch erreicht",
            cfg.target_grade.label()
        )
    } else if achieved_static_target {
        format!(
            "Statisch {} erreicht, aber 2-Ebenen G_dyn = {:.2} mm/s (Rest-Momentenunwucht C = {:.1} g·mm² erfordert 2-Ebenen-Ausgleich)",
            cfg.target_grade.label(),
            after.dynamic_g_mm_s,
            after.couple_unbalance_g_mm2
        )
    } else {
        format!(
            "Unwucht deutlich reduziert ({}, Ziel {})",
            after.balancing_grade,
            cfg.target_grade.label()
        )
    };

    let summary_de = format!(
        "Wuchtbohrung Ø{:.1} mm × {:.2} mm bei r = {:.1} mm eingefügt: G_stat {:.2} → {:.2} mm/s (-{:.1} %, G_dyn {:.2} → {:.2} mm/s, {status_tag}).",
        winner.diameter_mm,
        winner.depth_mm,
        winner.r_drill_mm,
        before.balancing_g_mm_s,
        after.balancing_g_mm_s,
        improvement_pct,
        before.dynamic_g_mm_s,
        after.dynamic_g_mm_s,
    );
    let details_de = vec![
        format!(
            "Feature #{fid} 'Wuchtbohrung_ISO1940_Auto' auf Ebene {} (Offset {:.2} mm), Position ({:.2}, {:.2}) mm.",
            winner.plane.base.short_label(),
            winner.plane.offset_mm,
            winner.x_mm,
            winner.y_mm
        ),
        format!(
            "Exzentrizität: {:.2} µm → {:.2} µm | Fliehkraft bei {:.0} rpm: {:.1} N → {:.1} N | Momentenunwucht C: {:.1} → {:.1} g·mm².",
            before.eccentricity_um,
            after.eccentricity_um,
            rpm,
            before.centrifugal_unbalance_force_n,
            after.centrifugal_unbalance_force_n,
            before.couple_unbalance_g_mm2,
            after.couple_unbalance_g_mm2
        ),
        format!(
            "Abgetragenes Volumen: {:.1} mm³ ({:.2} g), kalibriert in {} Closed-Loop-Durchläufen (0 Rebuild-Fehler).",
            winner.volume_removed_mm3,
            winner.volume_removed_mm3 * density * 1.0e-3,
            winner.passes_used
        ),
    ];

    Ok(OptimizationActionResult {
        action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
        applied: true,
        feature_id_added: Some(fid),
        summary_de,
        details_de,
        before,
        after,
    })
}

struct BalanceEval {
    build: RebuildOutput,
    u_proj_g_mm: f64,
    g_value_mm_s: f64,
    volume_mm3: f64,
}

#[allow(clippy::too_many_arguments)]
fn evaluate_balance_hole_candidate(
    base_doc: &PartDocument,
    cache: &mut RebuildCache,
    plane: PlaneRef,
    x_mm: f64,
    y_mm: f64,
    diameter_mm: f64,
    depth_mm: f64,
    density_g_cm3: f64,
    omega_rad_s: f64,
    axis: BalancingAxis,
    u_a: f64,
    u_b: f64,
) -> Option<BalanceEval> {
    let mut clone = base_doc.clone();
    clone.push_feature(
        "Wuchtbohrung_ISO1940_Auto",
        make_balance_hole_feature(plane, x_mm, y_mm, diameter_mm, depth_mm),
    );
    let build = clone.rebuild_incremental(cache, 0.25);
    if build.solid.is_none() || has_rebuild_errors(&build) {
        return None;
    }
    let mp = &build.mass_props;
    if !mp.volume_mm3.is_finite() || mp.volume_mm3 <= 0.0 {
        return None;
    }
    let (ca, cb, _) = transverse_cog_and_outer_radius(mp, axis);
    let mass_g = mp.volume_mm3 * density_g_cm3 * 1.0e-3;
    let e_mm = ca.hypot(cb);
    let u_proj_g_mm = mass_g * (ca * u_a + cb * u_b);
    let g_value_mm_s = e_mm * omega_rad_s;
    let volume_mm3 = mp.volume_mm3;
    Some(BalanceEval {
        build,
        u_proj_g_mm,
        g_value_mm_s,
        volume_mm3,
    })
}

fn make_balance_hole_feature(
    plane: PlaneRef,
    x_mm: f64,
    y_mm: f64,
    diameter_mm: f64,
    depth_mm: f64,
) -> FeatureKind {
    FeatureKind::HoleWizard {
        plane,
        x_mm,
        y_mm,
        diameter_mm,
        depth_mm,
        through_all: false,
        counterbore_dia_mm: 0.0,
        counterbore_depth_mm: 0.0,
        thread_designation: None,
        countersink_dia_mm: 0.0,
        countersink_angle_deg: 90.0,
        modeled_thread_3d: false,
    }
}

fn transverse_cog_and_outer_radius(
    mp: &hainbuch_kernel::MassProperties,
    axis: BalancingAxis,
) -> (f64, f64, f64) {
    let (idx_a, idx_b) = match axis {
        BalancingAxis::Y => (0, 2),
        BalancingAxis::Z => (0, 1),
        BalancingAxis::X => (1, 2),
    };
    let ea = mp.center_of_mass[idx_a];
    let eb = mp.center_of_mass[idx_b];
    let ra = mp.bbox_min[idx_a].abs().max(mp.bbox_max[idx_a].abs());
    let rb = mp.bbox_min[idx_b].abs().max(mp.bbox_max[idx_b].abs());
    (ea, eb, ra.max(rb))
}

/// Maps heavy-side target `(r_drill * u_a, r_drill * u_b)` in the transverse plane to the exact
/// `PlaneRef` and local `(x_mm, y_mm)` coordinates for `HoleWizard` (remembering that
/// `BrepSolid::extrude_circle` extrudes strictly along `+plane.normal`!).
fn balance_hole_plane_and_xy(
    mp: &hainbuch_kernel::MassProperties,
    axis: BalancingAxis,
    drill_from_top: bool,
    r_drill: f64,
    u_a: f64,
    u_b: f64,
) -> (PlaneRef, f64, f64) {
    match axis {
        BalancingAxis::Y => {
            // Transverse coordinates: a = X, b = Z
            if !drill_from_top {
                // BasePlane::Top: u = +X, v = -Z, normal = +Y -> start at y = bbox_min[1], drill +Y
                (
                    PlaneRef::new(BasePlane::Top, mp.bbox_min[1]),
                    r_drill * u_a,
                    -r_drill * u_b,
                )
            } else {
                // BasePlane::Bottom: u = +X, v = +Z, normal = -Y -> origin = -offset * Y => offset = -bbox_max[1]
                (
                    PlaneRef::new(BasePlane::Bottom, -mp.bbox_max[1]),
                    r_drill * u_a,
                    r_drill * u_b,
                )
            }
        }
        BalancingAxis::Z => {
            // Transverse coordinates: a = X, b = Y
            if !drill_from_top {
                // BasePlane::Front: u = +X, v = +Y, normal = +Z -> start at z = bbox_min[2], drill +Z
                (
                    PlaneRef::new(BasePlane::Front, mp.bbox_min[2]),
                    r_drill * u_a,
                    r_drill * u_b,
                )
            } else {
                // BasePlane::Back: u = -X, v = +Y, normal = -Z -> offset = -bbox_max[2]
                (
                    PlaneRef::new(BasePlane::Back, -mp.bbox_max[2]),
                    -r_drill * u_a,
                    r_drill * u_b,
                )
            }
        }
        BalancingAxis::X => {
            // Transverse coordinates: a = Y, b = Z
            if !drill_from_top {
                // BasePlane::Right: u = -Z, v = +Y, normal = +X -> start at x = bbox_min[0], drill +X
                (
                    PlaneRef::new(BasePlane::Right, mp.bbox_min[0]),
                    -r_drill * u_b,
                    r_drill * u_a,
                )
            } else {
                // BasePlane::Left: u = +Z, v = +Y, normal = -X -> offset = -bbox_max[0]
                (
                    PlaneRef::new(BasePlane::Left, -mp.bbox_max[0]),
                    r_drill * u_b,
                    r_drill * u_a,
                )
            }
        }
    }
}

fn choose_clean_drill_diameter(dv_mm3: f64, max_dia: f64, max_depth: f64) -> f64 {
    const STANDARD_DRILLS: [f64; 12] = [
        2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0,
    ];
    let target_depth = (0.75 * max_depth).max(4.0);
    for &d in &STANDARD_DRILLS {
        if d > max_dia + 1.0e-6 {
            break;
        }
        let area = 0.25 * PI * d * d;
        let depth = dv_mm3 / area;
        if depth <= target_depth {
            return d;
        }
    }
    round_tenth(max_dia).max(2.0).min(max_dia)
}

fn round_tenth(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

// ============================================================================
// 3. Mutation 2: Apply "Angst-Toleranzen" & Overconstraint PMI GD&T Updates
// ============================================================================

/// Applies all `GreenLoosen` and `RedOverconstrained` findings from a `ToleranceScanReport`
/// directly into `doc.pmi_gdt` (updating matching entries or pushing new ISO 1101 `GdtCallout`
/// annotations with exact loosened tolerances and cost-saving justifications).
pub fn apply_tolerance_optimizations(
    doc: &mut PartDocument,
    scan: &ToleranceScanReport,
    rpm: f64,
    axis: BalancingAxis,
    target_grade: Iso1940Grade,
) -> Result<OptimizationActionResult, CoreError> {
    let build = doc.rebuild(0.25);
    let before = capture_engineering_snapshot_from_build(doc, &build, rpm, axis, target_grade)?;

    let actionable: Vec<_> = scan
        .items
        .iter()
        .filter(|it| {
            matches!(
                it.traffic_light,
                TrafficLight::GreenLoosen | TrafficLight::RedOverconstrained
            )
        })
        .collect();

    if actionable.is_empty() {
        return Ok(OptimizationActionResult {
            action_name: "Toleranz-Optimierung (PMI GD&T)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de:
                "Keine aufweitbaren Angst-Toleranzen oder Doppelpassungen im Scan-Bericht gefunden."
                    .to_string(),
            details_de: Vec::new(),
            after: before.clone(),
            before,
        });
    }

    let mut updated_count = 0usize;
    let mut added_count = 0usize;
    let mut dimensional_notes_count = 0usize;
    let mut total_saving_pct = 0.0_f64;
    let mut details_de: Vec<String> = Vec::new();

    for item in actionable {
        // Only genuinely geometric ISO 1101 categories map to PMI GD&T feature control frames.
        // Linear / ISO 286 dimensional categories (guide clearance, wall thickness, slot width)
        // must NOT be mislabeled as Concentricity/Runout/Position GD&T frames; report them as
        // dimensional / ISO 286 fit recommendations instead.
        let gdt_mapping = match item.category {
            ToleranceCategory::ConeAnglePairing => Some((GdtSymbol::Angularity, "A")),
            ToleranceCategory::EndstopFlatness => Some((GdtSymbol::Flatness, "")),
            ToleranceCategory::NonFunctionalPocket => Some((GdtSymbol::ProfileSurface, "A")),
            ToleranceCategory::PistonGuideClearance
            | ToleranceCategory::SegmentWallThickness
            | ToleranceCategory::ElastomerSlotWidth => None,
        };

        let tol_mm = tolerance_value_to_mm(item.candidate_wider_tol, &item.unit);
        let tag = match item.traffic_light {
            TrafficLight::RedOverconstrained => "Doppelpassung gelöst",
            _ => "Angst-Toleranz aufgeweitet",
        };
        total_saving_pct += item.estimated_cost_saving_pct.max(0.0);

        if let Some((symbol, datum)) = gdt_mapping {
            let note = format!(
                "{} [{tag}: {:.3} → {:.3} {}, Ersparnis ~{:.0} %]",
                item.name,
                item.current_tol,
                item.candidate_wider_tol,
                item.unit,
                item.estimated_cost_saving_pct
            );

            let name_lower = item.name.to_ascii_lowercase();
            if let Some(existing) = doc
                .pmi_gdt
                .iter_mut()
                .find(|g| g.note.to_ascii_lowercase().contains(&name_lower))
            {
                existing.symbol = symbol;
                existing.tolerance_mm = tol_mm;
                existing.datum = datum.to_string();
                existing.note = note.clone();
                updated_count += 1;
            } else {
                doc.pmi_gdt.push(GdtCallout {
                    symbol,
                    tolerance_mm: tol_mm,
                    datum: datum.to_string(),
                    note: note.clone(),
                });
                added_count += 1;
            }
            details_de.push(format!(
                "{} ({}): {:.3} → {:.3} {} ({:.4} mm) — Kostenvorteil ~{:.0} %.",
                item.name,
                symbol.label_de(),
                item.current_tol,
                item.candidate_wider_tol,
                item.unit,
                tol_mm,
                item.estimated_cost_saving_pct
            ));
        } else {
            dimensional_notes_count += 1;
            details_de.push(format!(
                "{} [ISO-286 / Maßtoleranz — kein GD&T-Formsymbol]: {:.3} → {:.3} {} ({:.4} mm) — Kostenvorteil ~{:.0} %.",
                item.name,
                item.current_tol,
                item.candidate_wider_tol,
                item.unit,
                tol_mm,
                item.estimated_cost_saving_pct
            ));
        }
    }

    let after = capture_engineering_snapshot_from_build(doc, &build, rpm, axis, target_grade)?;
    let summary_de = format!(
        "{} PMI-GD&T-Toleranzen optimiert ({added_count} neu, {updated_count} aktualisiert), {dimensional_notes_count} ISO-286/Maß-Empfehlungen dokumentiert, geschätztes Fertigungs-Einsparpotenzial ~{:.0} %.",
        added_count + updated_count,
        total_saving_pct.min(60.0)
    );

    Ok(OptimizationActionResult {
        action_name: "Toleranz-Optimierung (PMI GD&T)".to_string(),
        applied: true,
        feature_id_added: None,
        summary_de,
        details_de,
        before,
        after,
    })
}

fn tolerance_value_to_mm(val: f64, unit: &str) -> f64 {
    let v = if val.is_finite() && val > 0.0 {
        val
    } else {
        0.01
    };
    let u = unit.trim().to_ascii_lowercase();
    if u == "µm" || u == "um" {
        (v * 1.0e-3).max(0.0005)
    } else if u == "arcmin" {
        // Equivalent chord deviation across a 40 mm nominal clamping cone length
        ((v / 60.0).to_radians().tan() * 40.0).max(0.001)
    } else {
        v.max(0.001)
    }
}

// ============================================================================
// 4. Mutation 3: Symmetric KSS Coolant Flushing Channels
// ============================================================================

/// Inserts a symmetric `FeatureKind::CircularHolePattern` (`"KSS_Spuelkanaele_Auto"`) on
/// `BasePlane::Top` (drilling `+Y` from `bbox_min[1]`) or `BasePlane::Bottom` (drilling `-Y`
/// from `bbox_max[1]`), verifying zero rebuild errors on a clone before committing.
#[allow(clippy::too_many_arguments)]
pub fn apply_kss_flush_channels(
    doc: &mut PartDocument,
    count: u32,
    dia_mm: f64,
    bcd_mm: f64,
    depth_mm: f64,
    drill_from_top: bool,
    rpm: f64,
    axis: BalancingAxis,
    target_grade: Iso1940Grade,
) -> Result<OptimizationActionResult, CoreError> {
    if count == 0
        || count > 64
        || !dia_mm.is_finite()
        || dia_mm < 0.5
        || !bcd_mm.is_finite()
        || bcd_mm < 0.0
        || !depth_mm.is_finite()
        || depth_mm < 0.5
    {
        return Err(CoreError::InvalidDocument(
            "Ungültige KSS-Spülkanal-Parameter (Anzahl 1..64, Ø ≥ 0,5 mm, Tiefe ≥ 0,5 mm).".into(),
        ));
    }

    let mut cache = RebuildCache::default();
    let build_before = doc.rebuild_incremental(&mut cache, 0.25);
    let before =
        capture_engineering_snapshot_from_build(doc, &build_before, rpm, axis, target_grade)?;
    let mp = &build_before.mass_props;

    // Remember: extrude_circle extrudes strictly along +plane.normal!
    // Map (axis, drill_from_top) to the axial end face perpendicular to the spin axis.
    let (plane, end_label) = match (axis, drill_from_top) {
        (BalancingAxis::Y, true) => (
            PlaneRef::new(BasePlane::Bottom, -mp.bbox_max[1]),
            "Stirnseite oben (-Y)",
        ),
        (BalancingAxis::Y, false) => (
            PlaneRef::new(BasePlane::Top, mp.bbox_min[1]),
            "Spindelseite unten (+Y)",
        ),
        (BalancingAxis::Z, true) => (
            PlaneRef::new(BasePlane::Back, -mp.bbox_max[2]),
            "Stirnseite vorn (-Z)",
        ),
        (BalancingAxis::Z, false) => (
            PlaneRef::new(BasePlane::Front, mp.bbox_min[2]),
            "Spindelseite hinten (+Z)",
        ),
        (BalancingAxis::X, true) => (
            PlaneRef::new(BasePlane::Left, -mp.bbox_max[0]),
            "Stirnseite rechts (-X)",
        ),
        (BalancingAxis::X, false) => (
            PlaneRef::new(BasePlane::Right, mp.bbox_min[0]),
            "Spindelseite links (+X)",
        ),
    };

    let feat_kind = FeatureKind::CircularHolePattern {
        plane,
        bolt_circle_dia_mm: bcd_mm,
        hole_dia_mm: dia_mm,
        count,
        start_angle_deg: 0.0,
        depth_mm,
        through_all: false,
    };

    let mut clone = doc.clone();
    clone.push_feature("KSS_Spuelkanaele_Auto", feat_kind.clone());
    let build_after = clone.rebuild_incremental(&mut cache, 0.25);

    if build_after.solid.is_none() || has_rebuild_errors(&build_after) {
        let errs: Vec<String> = build_after
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .map(|d| d.message.clone())
            .collect();
        return Ok(OptimizationActionResult {
            action_name: "KSS-Spülkanäle einfügen".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de:
                "KSS-Spülkanäle verursachten Rebuild-Fehler auf dem Test-Klon - Bauteil unverändert."
                    .to_string(),
            details_de: errs,
            after: before.clone(),
            before,
        });
    }

    let removed_vol_mm3 = mp.volume_mm3 - build_after.mass_props.volume_mm3;
    if !removed_vol_mm3.is_finite() || removed_vol_mm3 <= 1.0e-3 {
        return Ok(OptimizationActionResult {
            action_name: "KSS-Spülkanäle einfügen".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de: format!(
                "KSS-Spülkanäle auf LK Ø{bcd_mm:.1} mm schneiden kein Material (Abtrag {removed_vol_mm3:.4} mm³) - Bauteil unverändert."
            ),
            details_de: vec![format!(
                "Bitte Lochkreis Ø{bcd_mm:.1} mm und Bohrtiefe {depth_mm:.1} mm auf der {}-Achse prüfen.",
                axis.label()
            )],
            after: before.clone(),
            before,
        });
    }

    let fid = doc.push_feature("KSS_Spuelkanaele_Auto", feat_kind);
    let after =
        capture_engineering_snapshot_from_build(doc, &build_after, rpm, axis, target_grade)?;

    let summary_de = format!(
        "{count}× Ø{dia_mm:.1} mm KSS-Spülkanäle auf LK Ø{bcd_mm:.1} mm (Tiefe {depth_mm:.1} mm) eingefügt: KSS-Strom {:.1} -> {:.1} l/min.",
        before.kss_flow_l_min, after.kss_flow_l_min
    );
    let details_de = vec![
        format!(
            "Feature #{fid} 'KSS_Spuelkanaele_Auto' von {end_label} (Ebene {}, Offset {:.2} mm, Abtrag {removed_vol_mm3:.1} mm³).",
            plane.base.short_label(),
            plane.offset_mm
        ),
        format!(
            "Masse: {:.3} kg → {:.3} kg | Unwucht G: {:.2} → {:.2} mm/s (symmetrisches Muster).",
            before.mass_kg, after.mass_kg, before.balancing_g_mm_s, after.balancing_g_mm_s
        ),
    ];

    Ok(OptimizationActionResult {
        action_name: "KSS-Spülkanäle einfügen".to_string(),
        applied: true,
        feature_id_added: Some(fid),
        summary_de,
        details_de,
        before,
        after,
    })
}

// ============================================================================
// 5. Mutation 4: Material & Global Parameter Optimization
// ============================================================================

/// Applies a material change and/or updates `GlobalParameter` expressions in `doc.parameters`
/// on a clone first, verifying zero rebuild errors before committing to `*doc`.
pub fn apply_material_and_parameters(
    doc: &mut PartDocument,
    material: Option<MaterialKind>,
    param_updates: &[(String, f64)],
    rpm: f64,
    axis: BalancingAxis,
    target_grade: Iso1940Grade,
) -> Result<OptimizationActionResult, CoreError> {
    for (name, val) in param_updates {
        if name.trim().is_empty() || !val.is_finite() {
            return Err(CoreError::InvalidDocument(format!(
                "Ungültiger Parameter-Update-Eintrag ('{name}' = {val})."
            )));
        }
    }

    let build_before = doc.rebuild(0.25);
    let before =
        capture_engineering_snapshot_from_build(doc, &build_before, rpm, axis, target_grade)?;

    if material.is_none() && param_updates.is_empty() {
        return Ok(OptimizationActionResult {
            action_name: "Werkstoff- & Parameter-Optimierung".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de: "Keine Werkstoff- oder Parameteränderungen angegeben.".to_string(),
            details_de: Vec::new(),
            after: before.clone(),
            before,
        });
    }

    let mut candidate = doc.clone();
    let mut details_de: Vec<String> = Vec::new();

    if let Some(new_mat) = material {
        let old_name = candidate.material.name();
        candidate.material = new_mat;
        details_de.push(format!("Werkstoff: {} → {}.", old_name, new_mat.name()));
    }

    for (name, val) in param_updates {
        let expr = format_clean_number(*val);
        let existing_meta = candidate
            .parameters
            .iter()
            .find(|p| p.name == *name)
            .map(|p| (p.expr.clone(), p.unit.clone(), p.comment.clone()));
        match existing_meta {
            Some((old_expr, unit, comment)) => {
                candidate.set_parameter(name.clone(), expr.clone(), unit, comment);
                details_de.push(format!("Parameter '{name}': {old_expr} → {expr}."));
            }
            None => {
                candidate.set_parameter(
                    name.clone(),
                    expr.clone(),
                    "mm",
                    "Parametrische Optimierung",
                );
                details_de.push(format!("Parameter '{name}' neu angelegt: {expr}."));
            }
        }
    }

    let build_after = candidate.rebuild(0.25);
    if build_after.solid.is_none() || has_rebuild_errors(&build_after) {
        let errs: Vec<String> = build_after
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .map(|d| d.message.clone())
            .collect();
        return Ok(OptimizationActionResult {
            action_name: "Werkstoff- & Parameter-Optimierung".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de:
                "Werkstoff-/Parameter-Änderung verursachte Rebuild-Fehler — Dokument unverändert."
                    .to_string(),
            details_de: errs,
            after: before.clone(),
            before,
        });
    }

    *doc = candidate;
    let after =
        capture_engineering_snapshot_from_build(doc, &build_after, rpm, axis, target_grade)?;

    let mass_delta_pct = if before.mass_kg > 1.0e-9 {
        ((after.mass_kg - before.mass_kg) / before.mass_kg) * 100.0
    } else {
        0.0
    };
    let summary_de = format!(
        "Optimierung übernommen: Masse {:.3} → {:.3} kg ({:+.1} %), Fliehkraft {:.1} → {:.1} N.",
        before.mass_kg,
        after.mass_kg,
        mass_delta_pct,
        before.centrifugal_unbalance_force_n,
        after.centrifugal_unbalance_force_n
    );

    Ok(OptimizationActionResult {
        action_name: "Werkstoff- & Parameter-Optimierung".to_string(),
        applied: true,
        feature_id_added: None,
        summary_de,
        details_de,
        before,
        after,
    })
}

// ============================================================================
// Internal Helpers
// ============================================================================

fn has_rebuild_errors(build: &RebuildOutput) -> bool {
    build
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error)
}

fn format_clean_number(v: f64) -> String {
    if (v - v.round()).abs() < 1.0e-9 {
        format!("{:.0}", v.round())
    } else {
        let s = format!("{v:.6}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::ParameterBinding;
    use crate::tolerance_scan::{
        default_chuck_tolerance_specs, run_assembly_tolerance_scan, ScanLoadCase,
    };
    use hainbuch_sketch::Sketch2D;
    use std::path::PathBuf;

    fn make_unbalanced_rotor_doc() -> PartDocument {
        let mut doc = PartDocument::empty("Unbalanced_Test_Rotor");
        doc.material = MaterialKind::AlloySteel42CrMo4;

        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 60.0, false);
        let sk_id = doc.push_feature(
            "Skizze_Rotor",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Rotor_Zylinder",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 80.0,
                symmetric: false,
                reverse: false,
            },
        );
        // Deliberate eccentric pocket/hole on +X side to create heavy side on -X
        doc.push_feature(
            "Asymmetrische_Bohrung",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 40.0,
                y_mm: 0.0,
                diameter_mm: 14.0,
                depth_mm: 35.0,
                through_all: false,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        doc
    }

    #[test]
    fn auto_balance_hole_balances_unbalanced_rotor_below_g2_5() {
        let mut doc = make_unbalanced_rotor_doc();
        let cfg = AutoBalanceConfig {
            rpm: 6000.0,
            axis: BalancingAxis::Y,
            target_grade: Iso1940Grade::G2_5,
            drill_from_top: false,
            max_hole_dia_mm: 16.0,
            max_hole_depth_mm: 45.0,
            min_wall_margin_mm: 6.0,
        };

        let res = apply_auto_balance_hole(&mut doc, &cfg).expect("apply_auto_balance_hole");
        assert!(res.applied, "Expected auto balance hole to be applied");
        assert!(res.feature_id_added.is_some());
        assert!(
            res.before.balancing_g_mm_s > 20.0,
            "Unbalanced test rotor should start well above G2.5, got {}",
            res.before.balancing_g_mm_s
        );
        assert!(
            res.after.balancing_g_mm_s <= 2.5,
            "After auto-balancing, G must be <= 2.5 mm/s, got {:.4} mm/s (before={:.2})",
            res.after.balancing_g_mm_s,
            res.before.balancing_g_mm_s
        );
        assert!(
            res.after.centrifugal_unbalance_force_n
                < res.before.centrifugal_unbalance_force_n * 0.05,
            "Unbalance force should drop by >95%: {:.1} -> {:.2} N",
            res.before.centrifugal_unbalance_force_n,
            res.after.centrifugal_unbalance_force_n
        );
        assert!(res.after.mesh_watertight);

        let verify_rebuild = doc.rebuild(0.25);
        assert!(verify_rebuild.solid.is_some());
        assert!(!has_rebuild_errors(&verify_rebuild));
    }

    #[test]
    fn auto_balance_hole_improves_real_toplus_futterkoerper_when_present() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/futterkoerper_toplus_mini_65_ap140_10000747.hcad");
        if !path.is_file() {
            return;
        }
        let mut doc = PartDocument::load_from_file(&path).expect("load TOPlus mini 65");
        // Strip any pre-shipped auto-balance hole so we test balancing from the raw unbalanced chuck body.
        doc.features
            .retain(|f| f.name != "Wuchtbohrung_ISO1940_Auto");
        let cfg = AutoBalanceConfig::default();

        let res = apply_auto_balance_hole(&mut doc, &cfg).expect("auto balance TOPlus mini 65");
        assert!(
            res.applied,
            "Auto-balancing must apply to real TOPlus mini 65 Futterkoerper: {}",
            res.summary_de
        );
        assert!(res.feature_id_added.is_some());
        assert!(
            res.after.balancing_g_mm_s < 2.5,
            "Real TOPlus mini 65 must drop below G 2.5 mm/s! Before: {:.3} mm/s ({}), After: {:.3} mm/s ({}) — {}",
            res.before.balancing_g_mm_s,
            res.before.balancing_grade,
            res.after.balancing_g_mm_s,
            res.after.balancing_grade,
            res.summary_de
        );

        let verify_rebuild = doc.rebuild(0.25);
        assert!(verify_rebuild.solid.is_some());
        assert!(
            !has_rebuild_errors(&verify_rebuild),
            "Balanced TOPlus mini 65 must rebuild with 0 errors: {:?}",
            verify_rebuild.diagnostics
        );
    }

    #[test]
    fn apply_kss_channels_tolerances_and_material_tuning_preserve_valid_solid() {
        let mut doc = PartDocument::empty("Parametric_Chuck_Test");
        doc.set_parameter("Hoehe", "90", "mm", "Koerperhoehe");

        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 75.0, false);
        let sk_id = doc.push_feature(
            "Skizze_Basis",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let boss_id = doc.push_feature(
            "Basis_Zylinder",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 90.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.parameter_bindings.push(ParameterBinding {
            feature_id: boss_id,
            field: "depth_mm".to_string(),
            expr: "Hoehe".to_string(),
        });

        // 1. Apply 6x Ø5 mm KSS flush channels from top
        let kss_res = apply_kss_flush_channels(
            &mut doc,
            6,
            5.0,
            110.0,
            65.0,
            true,
            6000.0,
            BalancingAxis::Y,
            Iso1940Grade::G2_5,
        )
        .expect("apply_kss_flush_channels");
        assert!(kss_res.applied, "KSS flush channels must apply cleanly");
        assert!(kss_res.feature_id_added.is_some());
        assert!(kss_res.after.volume_mm3 < kss_res.before.volume_mm3);
        assert!(kss_res.after.mesh_watertight);

        // 2. Apply tolerance scan optimizations into doc.pmi_gdt
        let scan = run_assembly_tolerance_scan(
            "TestChuck_Scan",
            &ScanLoadCase::default(),
            &default_chuck_tolerance_specs(),
            200,
        );
        let tol_res = apply_tolerance_optimizations(
            &mut doc,
            &scan,
            6000.0,
            BalancingAxis::Y,
            Iso1940Grade::G2_5,
        )
        .expect("apply_tolerance_optimizations");
        assert!(tol_res.applied);
        assert!(tol_res.after.pmi_gdt_count > tol_res.before.pmi_gdt_count);
        assert_eq!(doc.pmi_gdt.len(), tol_res.after.pmi_gdt_count);

        // 3. Apply lightweight Titanium material + height parameter tuning (90 -> 105 mm)
        let mat_res = apply_material_and_parameters(
            &mut doc,
            Some(MaterialKind::TitaniumTi6Al4V),
            &[("Hoehe".to_string(), 105.0)],
            6000.0,
            BalancingAxis::Y,
            Iso1940Grade::G2_5,
        )
        .expect("apply_material_and_parameters");
        assert!(mat_res.applied);
        assert_eq!(doc.material, MaterialKind::TitaniumTi6Al4V);
        assert!(
            mat_res.after.volume_mm3 > mat_res.before.volume_mm3,
            "Height 90 -> 105 mm must increase volume"
        );
        assert!(
            mat_res.after.mass_kg < mat_res.before.mass_kg,
            "Switching 42CrMo4 (7.85) -> Ti6Al4V (4.43) must reduce total mass despite +17% height"
        );
        assert!(mat_res.after.mesh_watertight);

        let final_build = doc.rebuild(0.25);
        assert!(final_build.solid.is_some());
        assert!(!has_rebuild_errors(&final_build));
    }
}
