//! Closed-loop parametric part optimizer operating directly on `PartDocument`.
//!
//! Every mutation executes first on a cloned document, verifies zero OpenCASCADE rebuild
//! diagnostics, evaluates exact B-Rep mass properties / ISO 1940-1 dynamic balance /
//! ISO 1101 metrology / KSS CFD scorecards, and commits back to `*doc` only when valid
//! and strictly verified.

use crate::drawing::{GdtCallout, GdtSymbol};
use crate::eval::{RebuildCache, RebuildOutput, Severity};
use crate::metrology::{
    compute_balancing_report, inspect_brep_metrology_adaptive, BalancingAxis, Iso1940Grade,
};
use crate::openfoam::{compute_kss_windage_analysis_strict, infer_openfoam_config_from_part};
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

    let metro =
        inspect_brep_metrology_adaptive(solid, &build.mesh, &doc.pmi_datums, &doc.pmi_gdt, None);

    let mut cfd_cfg = infer_openfoam_config_from_part(doc, Some(build));
    if rpm.is_finite() && rpm >= 0.0 {
        cfd_cfg.spindle_rpm = rpm;
    }
    let cfd = compute_kss_windage_analysis_strict(&cfd_cfg).map_err(CoreError::InvalidDocument)?;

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
struct BalanceHoleSpec {
    plane: PlaneRef,
    x_mm: f64,
    y_mm: f64,
    r_drill_mm: f64,
    diameter_mm: f64,
    depth_mm: f64,
}

#[derive(Debug, Clone)]
struct BalanceCandidate {
    holes: Vec<BalanceHoleSpec>,
    g_stat_mm_s: f64,
    g_dyn_mm_s: f64,
    effective_g_mm_s: f64,
    volume_removed_mm3: f64,
    passes_used: u32,
}

const AUTO_BALANCE_HOLE_P1: &str = "Wuchtbohrung_ISO1940_Auto";
const AUTO_BALANCE_HOLE_P2: &str = "Wuchtbohrung_ISO1940_Auto_P2";

fn is_auto_balance_feature_name(name: &str) -> bool {
    name == AUTO_BALANCE_HOLE_P1 || name == AUTO_BALANCE_HOLE_P2
}

/// Computes exact CoG & dynamic couple unbalance and inserts closed-loop empirically calibrated
/// `FeatureKind::HoleWizard` balance hole(s) (`"Wuchtbohrung_ISO1940_Auto"` and, when dynamic
/// couple unbalance requires two correction planes, `"Wuchtbohrung_ISO1940_Auto_P2"`), verifying
/// 3D B-Rep local wall/bore/cone ligament safety, watertight single-solid topology, and strict
/// improvement in `max(G_stat, G_dyn)` before committing.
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

    if !before.balancing_g_mm_s.is_finite() || !before.dynamic_g_mm_s.is_finite() {
        return Err(CoreError::InvalidDocument(
            "Unwucht-Ausgangszustand enthält nicht-endliche G-Werte — Auto-Auswuchten abgebrochen."
                .into(),
        ));
    }
    let before_eff_g = before.balancing_g_mm_s.max(before.dynamic_g_mm_s);
    let target_g = cfg.target_grade.max_mm_s();
    if before_eff_g <= target_g + 1.0e-9 {
        return Ok(OptimizationActionResult {
            action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de: format!(
                "Bauteil erfüllt bereits {} statisch & dynamisch (G_stat = {:.3}, G_dyn = {:.3} <= {:.1} mm/s) - keine Wuchtbohrung erforderlich.",
                cfg.target_grade.label(),
                before.balancing_g_mm_s,
                before.dynamic_g_mm_s,
                target_g
            ),
            details_de: vec![format!(
                "Restexzentrizität e = {:.2} µm, Momentenunwucht C = {:.1} g·mm² bei {:.0} rpm ({}).",
                before.eccentricity_um, before.couple_unbalance_g_mm2, rpm, before.balancing_grade
            )],
            after: before.clone(),
            before,
        });
    }

    // If re-balancing a part that already has auto-balance hole(s), calibrate against a clean base
    // with the prior auto-balance hole(s) removed so we replace them cleanly instead of drilling air.
    let had_prior_balance_hole = doc
        .features
        .iter()
        .any(|f| !f.suppressed && is_auto_balance_feature_name(&f.name));
    let mut base_doc = doc.clone();
    if had_prior_balance_hole {
        base_doc
            .features
            .retain(|f| !is_auto_balance_feature_name(&f.name));
    }
    let build_base = if had_prior_balance_hole {
        base_doc.rebuild_incremental(&mut cache, 0.25)
    } else {
        build_before
    };
    let Some(base_solid) = build_base.solid.as_ref() else {
        return Err(CoreError::InvalidDocument(
            "Auto-Auswuchten fehlgeschlagen: Basis-Bauteil besitzt keinen gültigen Festkörper."
                .into(),
        ));
    };
    let mp_before = &build_base.mass_props;
    let density = doc.material.density_g_cm3();
    let mass_g_before = mp_before.volume_mm3 * density * 1.0e-3;
    let ax_idx = match cfg.axis {
        BalancingAxis::X => 0,
        BalancingAxis::Y => 1,
        BalancingAxis::Z => 2,
    };
    let axial_span = (mp_before.bbox_max[ax_idx] - mp_before.bbox_min[ax_idx]).abs();
    let max_depth = cfg
        .max_hole_depth_mm
        .min((axial_span - wall_margin).max(0.0));
    let (e_a, e_b, r_outer) = transverse_cog_and_outer_radius(mp_before, cfg.axis);
    let e_mm = e_a.hypot(e_b);
    let min_possible_dia = 2.0_f64.min(max_dia);
    if max_depth < 1.0 || r_outer <= 2.0 * wall_margin + min_possible_dia {
        return Ok(OptimizationActionResult {
            action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de:
                "Geometrie bietet keinen ausreichenden Bauraum für eine sichere Wuchtbohrung."
                    .to_string(),
            details_de: vec![format!(
                "Außenradius R = {:.1} mm, axiale Länge L = {:.1} mm, Mindestwandstärke = {:.1} mm.",
                r_outer, axial_span, wall_margin
            )],
            after: before.clone(),
            before,
        });
    }

    let base_inertia = base_solid.inertia_tensor();
    let Some((u_stat_before, c_before)) =
        extract_unbalance_vectors(mp_before, &base_inertia, density, cfg.axis)
    else {
        return Err(CoreError::InvalidDocument(
            "Trägheitstensor des Ausgangskörpers ist ungültig — dynamisches Auswuchten nicht möglich."
                .into(),
        ));
    };
    let u_before_g_mm = mass_g_before * e_mm;

    let candidate_fracs: [f64; 11] = [
        0.88, 0.84, 0.81, 0.78, 0.72, 0.66, 0.60, 0.54, 0.48, 0.44, 0.38,
    ];
    let mut best: Option<BalanceCandidate> = None;

    // ------------------------------------------------------------------------
    // Stage 1: Single-plane closed-loop search (trying preferred end first,
    // then opposite end if needed so single-plane drilling cancels couple too)
    // ------------------------------------------------------------------------
    if e_mm > 1.0e-7 && u_before_g_mm > 1.0e-6 {
        let (u_a, u_b) = (e_a / e_mm, e_b / e_mm);
        let end_order = [cfg.drill_from_top, !cfg.drill_from_top];

        'single_end: for &drill_top in &end_order {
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
                let dia_outer_limit = 2.0 * (r_outer - r_drill - wall_margin);
                let dia_inner_limit = 2.0 * (r_drill - 1.0);
                let dia_cap = max_dia.min(dia_outer_limit).min(dia_inner_limit);
                if !dia_cap.is_finite() || dia_cap < 2.0 {
                    continue;
                }

                let (raw_plane, x_mm, y_mm) =
                    balance_hole_plane_and_xy(mp_before, cfg.axis, drill_top, r_drill, u_a, u_b);

                // Probe actual local axial solid span [d_enter, d_exit] along drill centerline so
                // stepped flanges / hubs never over-drill through a thin shoulder or miss a recessed face.
                let Some((d_enter, d_exit)) = probe_local_axial_solid_span(
                    &build_base.mesh,
                    raw_plane,
                    x_mm,
                    y_mm,
                    axial_span,
                ) else {
                    continue;
                };
                let plane_shift = if d_enter > 0.5 { d_enter - 0.25 } else { 0.0 };
                let plane = PlaneRef::new(raw_plane.base, raw_plane.offset_mm + plane_shift);
                let air_lead = (d_enter - plane_shift).max(0.0);
                let local_max_depth =
                    max_depth.min((d_exit - plane_shift - wall_margin - 0.25).max(0.0));
                if local_max_depth < 1.0 + air_lead {
                    continue;
                }

                let dv_req_mm3 = (u_before_g_mm / r_drill) / (density * 1.0e-3);
                let dia_init = choose_clean_drill_diameter(
                    dv_req_mm3,
                    dia_cap,
                    (local_max_depth - air_lead).max(1.0),
                );
                let dia_candidates = [
                    dia_init,
                    round_tenth((dia_init * 0.75).clamp(2.0, dia_cap)),
                    round_tenth((dia_init * 0.55).clamp(2.0, dia_cap)),
                    4.0_f64.min(dia_cap),
                    2.0_f64.min(dia_cap),
                ];
                let mut picked: Option<(f64, f64)> = None;
                for &d_try in &dia_candidates {
                    if d_try < 2.0 || d_try > dia_cap + 1.0e-6 {
                        continue;
                    }
                    let area_try = 0.25 * PI * d_try * d_try;
                    let depth_try = (air_lead + dv_req_mm3 / area_try)
                        .clamp((1.0 + air_lead).min(local_max_depth), local_max_depth);
                    if balance_hole_has_safe_wall_ligament_mesh(
                        &build_base.mesh,
                        plane,
                        x_mm,
                        y_mm,
                        d_try,
                        depth_try,
                        wall_margin,
                    ) {
                        picked = Some((d_try, depth_try));
                        break;
                    }
                }
                let Some((mut dia, depth_1)) = picked else {
                    continue;
                };

                // Verify local 3D wall/bore/cone ligament (fast mesh pre-check inside search;
                // exact OCCT B-Rep classify_points verification runs before committing winner).
                let eval_1 = evaluate_balance_hole_candidate(
                    base_solid,
                    plane,
                    x_mm,
                    y_mm,
                    dia,
                    depth_1,
                    density,
                    rpm,
                    cfg.axis,
                    cfg.target_grade,
                    u_a,
                    u_b,
                );

                let mut d1_active = depth_1;
                let mut eval_1_active = eval_1;
                let mut delta_u_1 = eval_1_active
                    .as_ref()
                    .map(|e| u_before_g_mm - e.u_proj_g_mm)
                    .unwrap_or(0.0);

                // If recessed flange face prevented cutting solid metal at shallow depth_1, retry deeper probe
                if delta_u_1 <= 1.0e-3 * u_before_g_mm && depth_1 < local_max_depth * 0.65 {
                    let probe_depth = (depth_1 + 8.0).min(local_max_depth);
                    if balance_hole_has_safe_wall_ligament_mesh(
                        &build_base.mesh,
                        plane,
                        x_mm,
                        y_mm,
                        dia,
                        probe_depth,
                        wall_margin,
                    ) {
                        if let Some(eval_probe) = evaluate_balance_hole_candidate(
                            base_solid,
                            plane,
                            x_mm,
                            y_mm,
                            dia,
                            probe_depth,
                            density,
                            rpm,
                            cfg.axis,
                            cfg.target_grade,
                            u_a,
                            u_b,
                        ) {
                            delta_u_1 = u_before_g_mm - eval_probe.u_proj_g_mm;
                            d1_active = probe_depth;
                            eval_1_active = Some(eval_probe);
                        }
                    }
                }

                let Some(eval_1_active) = eval_1_active else {
                    continue;
                };
                if delta_u_1 <= 1.0e-3 * u_before_g_mm {
                    continue;
                }

                let mut best_for_r = BalanceCandidate {
                    holes: vec![BalanceHoleSpec {
                        plane,
                        x_mm,
                        y_mm,
                        r_drill_mm: r_drill,
                        diameter_mm: dia,
                        depth_mm: d1_active,
                    }],
                    g_stat_mm_s: eval_1_active.g_stat_mm_s,
                    g_dyn_mm_s: eval_1_active.g_dyn_mm_s,
                    effective_g_mm_s: eval_1_active.effective_g_mm_s,
                    volume_removed_mm3: (mp_before.volume_mm3 - eval_1_active.volume_mm3).max(0.0),
                    passes_used: 1,
                };

                // Pass 2: Closed-loop empirical sensitivity s = Δ(m·e) / (d1 - air_lead) -> calibrated depth_2
                let metal_d1 = (d1_active - air_lead).max(0.25);
                let sensitivity = delta_u_1 / metal_d1;
                let raw_depth_2 = air_lead + u_before_g_mm / sensitivity;
                let mut same_dia_for_secant = true;
                let depth_2 = if raw_depth_2 > local_max_depth && dia < dia_cap - 0.05 {
                    let avail_metal = (local_max_depth - air_lead).max(0.5);
                    let req_metal = (raw_depth_2 - air_lead).max(0.5);
                    let needed_scale = (req_metal / (0.85 * avail_metal)).sqrt();
                    let new_dia = round_tenth((dia * needed_scale).min(dia_cap)).min(dia_cap);
                    let adjusted = air_lead + req_metal * (dia / new_dia).powi(2);
                    let adjusted_clamped = adjusted.clamp(1.0, local_max_depth);
                    if balance_hole_has_safe_wall_ligament_mesh(
                        &build_base.mesh,
                        plane,
                        x_mm,
                        y_mm,
                        new_dia,
                        adjusted_clamped,
                        wall_margin,
                    ) {
                        dia = new_dia;
                        same_dia_for_secant = false;
                        adjusted_clamped
                    } else {
                        raw_depth_2.clamp(1.0, local_max_depth)
                    }
                } else {
                    raw_depth_2.clamp(1.0, local_max_depth)
                };

                if ((depth_2 - d1_active).abs() > 0.02 || !same_dia_for_secant)
                    && balance_hole_has_safe_wall_ligament_mesh(
                        &build_base.mesh,
                        plane,
                        x_mm,
                        y_mm,
                        dia,
                        depth_2,
                        wall_margin,
                    )
                {
                    if let Some(eval_2) = evaluate_balance_hole_candidate(
                        base_solid,
                        plane,
                        x_mm,
                        y_mm,
                        dia,
                        depth_2,
                        density,
                        rpm,
                        cfg.axis,
                        cfg.target_grade,
                        u_a,
                        u_b,
                    ) {
                        let u2_proj = eval_2.u_proj_g_mm;
                        let g2_stat = eval_2.g_stat_mm_s;
                        let g2_dyn = eval_2.g_dyn_mm_s;
                        let g2_eff = eval_2.effective_g_mm_s;
                        let vol2 = eval_2.volume_mm3;
                        if g2_eff < best_for_r.effective_g_mm_s - 1.0e-6
                            || ((g2_eff - best_for_r.effective_g_mm_s).abs() <= 1.0e-6
                                && g2_stat < best_for_r.g_stat_mm_s)
                        {
                            best_for_r = BalanceCandidate {
                                holes: vec![BalanceHoleSpec {
                                    plane,
                                    x_mm,
                                    y_mm,
                                    r_drill_mm: r_drill,
                                    diameter_mm: dia,
                                    depth_mm: depth_2,
                                }],
                                g_stat_mm_s: g2_stat,
                                g_dyn_mm_s: g2_dyn,
                                effective_g_mm_s: g2_eff,
                                volume_removed_mm3: (mp_before.volume_mm3 - vol2).max(0.0),
                                passes_used: 2,
                            };
                        }

                        // Pass 3 (Secant Refinement): eliminates air-gap / stepped-flange offset
                        if g2_stat > target_g * 0.35
                            && same_dia_for_secant
                            && (depth_2 - d1_active).abs() > 0.05
                        {
                            let slope =
                                (eval_1_active.u_proj_g_mm - u2_proj) / (depth_2 - d1_active);
                            if slope > 1.0e-5 {
                                let depth_3_raw = depth_2 + u2_proj / slope;
                                let depth_3 = depth_3_raw.clamp(1.0, local_max_depth);
                                if (depth_3 - depth_2).abs() > 0.02
                                    && balance_hole_has_safe_wall_ligament_mesh(
                                        &build_base.mesh,
                                        plane,
                                        x_mm,
                                        y_mm,
                                        dia,
                                        depth_3,
                                        wall_margin,
                                    )
                                {
                                    if let Some(eval_3) = evaluate_balance_hole_candidate(
                                        base_solid,
                                        plane,
                                        x_mm,
                                        y_mm,
                                        dia,
                                        depth_3,
                                        density,
                                        rpm,
                                        cfg.axis,
                                        cfg.target_grade,
                                        u_a,
                                        u_b,
                                    ) {
                                        if eval_3.effective_g_mm_s
                                            < best_for_r.effective_g_mm_s - 1.0e-6
                                            || ((eval_3.effective_g_mm_s
                                                - best_for_r.effective_g_mm_s)
                                                .abs()
                                                <= 1.0e-6
                                                && eval_3.g_stat_mm_s < best_for_r.g_stat_mm_s)
                                        {
                                            best_for_r = BalanceCandidate {
                                                holes: vec![BalanceHoleSpec {
                                                    plane,
                                                    x_mm,
                                                    y_mm,
                                                    r_drill_mm: r_drill,
                                                    diameter_mm: dia,
                                                    depth_mm: depth_3,
                                                }],
                                                g_stat_mm_s: eval_3.g_stat_mm_s,
                                                g_dyn_mm_s: eval_3.g_dyn_mm_s,
                                                effective_g_mm_s: eval_3.effective_g_mm_s,
                                                volume_removed_mm3: (mp_before.volume_mm3
                                                    - eval_3.volume_mm3)
                                                    .max(0.0),
                                                passes_used: 3,
                                            };
                                        }
                                    }
                                }
                            }
                        }
                    }
                }

                let is_better = match &best {
                    None => true,
                    Some(prev) => {
                        best_for_r.effective_g_mm_s < prev.effective_g_mm_s - 1.0e-6
                            || ((best_for_r.effective_g_mm_s - prev.effective_g_mm_s).abs()
                                <= 1.0e-6
                                && best_for_r.g_stat_mm_s < prev.g_stat_mm_s)
                    }
                };
                if is_better {
                    best = Some(best_for_r);
                }

                // Early stop once target grade is reached (or static target reached with negligible couple)
                if let Some(ref cand) = best {
                    if cand.effective_g_mm_s <= target_g * 0.75 {
                        break 'single_end;
                    }
                }
            }
            // If preferred end already met BOTH static & dynamic target grade, no need to flip end.
            if let Some(ref cand) = best {
                if cand.effective_g_mm_s <= target_g {
                    break 'single_end;
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // Stage 2: ISO 21940-11 True 2-Plane Dynamic Couple Balancing
    // Activated whenever single-plane drilling cannot satisfy `max(G_stat, G_dyn) <= target_g`
    // (for example pure couple unbalance or opposite-end eccentricity).
    // ------------------------------------------------------------------------
    let need_two_plane = best
        .as_ref()
        .map(|c| c.effective_g_mm_s > target_g)
        .unwrap_or(true);
    if need_two_plane && axial_span >= 2.0 * wall_margin + 4.0 {
        let s_min = mp_before.bbox_min[ax_idx];
        let s_max = mp_before.bbox_max[ax_idx];
        let s_com = mp_before.center_of_mass[ax_idx];
        // Initial lever-arm estimate for Plane 1 (s_min side) and Plane 2 (s_max side)
        let d_nom = (0.15 * axial_span).clamp(2.0, max_depth * 0.5);
        let z1_est = (s_min + 0.5 * d_nom) - s_com;
        let z2_est = (s_max - 0.5 * d_nom) - s_com;
        let l_est = z2_est - z1_est;
        if l_est > 1.0 {
            let u1_init = [
                (z2_est * u_stat_before[0] - c_before[0]) / l_est,
                (z2_est * u_stat_before[1] - c_before[1]) / l_est,
            ];
            let u2_init = [
                (c_before[0] - z1_est * u_stat_before[0]) / l_est,
                (c_before[1] - z1_est * u_stat_before[1]) / l_est,
            ];
            let u1_mag = u1_init[0].hypot(u1_init[1]);
            let u2_mag = u2_init[0].hypot(u2_init[1]);

            if u1_mag > 1.0e-4 && u2_mag > 1.0e-4 {
                let dir1 = [u1_init[0] / u1_mag, u1_init[1] / u1_mag];
                let dir2 = [u2_init[0] / u2_mag, u2_init[1] / u2_mag];
                // Split max depth per end safely so opposing holes never meet in the middle
                let two_plane_max_depth =
                    max_depth.min(((axial_span - wall_margin) * 0.5).max(1.0));
                let two_plane_fracs: [f64; 8] = [0.86, 0.82, 0.78, 0.70, 0.62, 0.54, 0.46, 0.40];

                for &frac in &two_plane_fracs {
                    let r_min = (wall_margin + 0.5 * min_possible_dia).min(r_outer * 0.5);
                    let r_max = r_outer - wall_margin - 0.5 * min_possible_dia;
                    if r_max < r_min {
                        continue;
                    }
                    let r_drill = (frac * r_outer).clamp(r_min, r_max);
                    if r_drill <= 1.0 {
                        continue;
                    }
                    let dia_cap = max_dia
                        .min(2.0 * (r_outer - r_drill - wall_margin))
                        .min(2.0 * (r_drill - 1.0));
                    if !dia_cap.is_finite() || dia_cap < 2.0 {
                        continue;
                    }

                    let (raw_plane1, x1, y1) = balance_hole_plane_and_xy(
                        mp_before, cfg.axis, false, r_drill, dir1[0], dir1[1],
                    );
                    let (raw_plane2, x2, y2) = balance_hole_plane_and_xy(
                        mp_before, cfg.axis, true, r_drill, dir2[0], dir2[1],
                    );
                    let Some((e1, x1_end)) = probe_local_axial_solid_span(
                        &build_base.mesh,
                        raw_plane1,
                        x1,
                        y1,
                        axial_span,
                    ) else {
                        continue;
                    };
                    let Some((e2, x2_end)) = probe_local_axial_solid_span(
                        &build_base.mesh,
                        raw_plane2,
                        x2,
                        y2,
                        axial_span,
                    ) else {
                        continue;
                    };
                    let shift1 = if e1 > 0.5 { e1 - 0.25 } else { 0.0 };
                    let shift2 = if e2 > 0.5 { e2 - 0.25 } else { 0.0 };
                    let plane1 = PlaneRef::new(raw_plane1.base, raw_plane1.offset_mm + shift1);
                    let plane2 = PlaneRef::new(raw_plane2.base, raw_plane2.offset_mm + shift2);
                    let air1 = (e1 - shift1).max(0.0);
                    let air2 = (e2 - shift2).max(0.0);
                    // Subtract stepped-flange entry shifts `shift1 + shift2` from the shared axial budget
                    // so opposing 2-plane holes can NEVER collide or break through into each other!
                    let shared_axial_budget =
                        ((axial_span - shift1 - shift2 - wall_margin) * 0.5).max(0.0);
                    let max_d1 = two_plane_max_depth
                        .min(shared_axial_budget)
                        .min((x1_end - shift1 - wall_margin - 0.25).max(0.0));
                    let max_d2 = two_plane_max_depth
                        .min(shared_axial_budget)
                        .min((x2_end - shift2 - wall_margin - 0.25).max(0.0));
                    if max_d1 < 1.0 + air1 || max_d2 < 1.0 + air2 {
                        continue;
                    }

                    let dv1 = (u1_mag / r_drill) / (density * 1.0e-3);
                    let dv2 = (u2_mag / r_drill) / (density * 1.0e-3);
                    let pick_safe = |pl: PlaneRef,
                                     hx: f64,
                                     hy: f64,
                                     dv: f64,
                                     air: f64,
                                     md: f64|
                     -> Option<(f64, f64)> {
                        let d_init = choose_clean_drill_diameter(dv, dia_cap, (md - air).max(1.0));
                        for &dt in &[
                            d_init,
                            round_tenth((d_init * 0.75).clamp(2.0, dia_cap)),
                            round_tenth((d_init * 0.55).clamp(2.0, dia_cap)),
                            4.0_f64.min(dia_cap),
                            2.0_f64.min(dia_cap),
                        ] {
                            if dt < 2.0 || dt > dia_cap + 1.0e-6 {
                                continue;
                            }
                            let dep =
                                (air + dv / (0.25 * PI * dt * dt)).clamp((1.0 + air).min(md), md);
                            if balance_hole_has_safe_wall_ligament_mesh(
                                &build_base.mesh,
                                pl,
                                hx,
                                hy,
                                dt,
                                dep,
                                wall_margin,
                            ) {
                                return Some((dt, dep));
                            }
                        }
                        None
                    };
                    let (Some((dia1, mut d1)), Some((dia2, mut d2))) = (
                        pick_safe(plane1, x1, y1, dv1, air1, max_d1),
                        pick_safe(plane2, x2, y2, dv2, air2, max_d2),
                    ) else {
                        continue;
                    };

                    // Closed-loop 3-iteration 2-plane calibration
                    for pass in 1..=3_u32 {
                        if !balance_hole_has_safe_wall_ligament_mesh(
                            &build_base.mesh,
                            plane1,
                            x1,
                            y1,
                            dia1,
                            d1,
                            wall_margin,
                        ) || !balance_hole_has_safe_wall_ligament_mesh(
                            &build_base.mesh,
                            plane2,
                            x2,
                            y2,
                            dia2,
                            d2,
                            wall_margin,
                        ) {
                            break;
                        }
                        let hole1 = BalanceHoleSpec {
                            plane: plane1,
                            x_mm: x1,
                            y_mm: y1,
                            r_drill_mm: r_drill,
                            diameter_mm: dia1,
                            depth_mm: d1,
                        };
                        let hole2 = BalanceHoleSpec {
                            plane: plane2,
                            x_mm: x2,
                            y_mm: y2,
                            r_drill_mm: r_drill,
                            diameter_mm: dia2,
                            depth_mm: d2,
                        };
                        let Some(ev) = evaluate_two_plane_balance_candidate(
                            base_solid,
                            &hole1,
                            &hole2,
                            density,
                            rpm,
                            cfg.axis,
                            cfg.target_grade,
                        ) else {
                            break;
                        };

                        let cand = BalanceCandidate {
                            holes: vec![hole1, hole2],
                            g_stat_mm_s: ev.g_stat_mm_s,
                            g_dyn_mm_s: ev.g_dyn_mm_s,
                            effective_g_mm_s: ev.effective_g_mm_s,
                            volume_removed_mm3: (mp_before.volume_mm3 - ev.volume_mm3).max(0.0),
                            passes_used: pass,
                        };
                        let is_better = match &best {
                            None => true,
                            Some(prev) => cand.effective_g_mm_s < prev.effective_g_mm_s - 1.0e-6,
                        };
                        let reached_target = cand.effective_g_mm_s <= target_g;
                        let u_res = ev.u_stat_rem;
                        let c_res = ev.c_rem;
                        if is_better {
                            best = Some(cand);
                        }
                        if reached_target {
                            break;
                        }

                        // Project post-drill residual (U_stat_rem, C_rem) onto the two hole lever arms
                        let z1_cur = (s_min + shift1 + 0.5 * (air1 + d1)) - s_com;
                        let z2_cur = (s_max - shift2 - 0.5 * (air2 + d2)) - s_com;
                        let l_cur = z2_cur - z1_cur;
                        if l_cur <= 1.0 {
                            break;
                        }
                        let du1_vec = [
                            (z2_cur * u_res[0] - c_res[0]) / l_cur,
                            (z2_cur * u_res[1] - c_res[1]) / l_cur,
                        ];
                        let du2_vec = [
                            (c_res[0] - z1_cur * u_res[0]) / l_cur,
                            (c_res[1] - z1_cur * u_res[1]) / l_cur,
                        ];
                        let du1_proj = du1_vec[0] * dir1[0] + du1_vec[1] * dir1[1];
                        let du2_proj = du2_vec[0] * dir2[0] + du2_vec[1] * dir2[1];
                        let dd1 =
                            (du1_proj / r_drill) / (density * 1.0e-3 * 0.25 * PI * dia1 * dia1);
                        let dd2 =
                            (du2_proj / r_drill) / (density * 1.0e-3 * 0.25 * PI * dia2 * dia2);
                        let next_d1 = (d1 + dd1).clamp((1.0 + air1).min(max_d1), max_d1);
                        let next_d2 = (d2 + dd2).clamp((1.0 + air2).min(max_d2), max_d2);
                        if (next_d1 - d1).abs() < 0.02 && (next_d2 - d2).abs() < 0.02 {
                            break;
                        }
                        d1 = next_d1;
                        d2 = next_d2;
                    }

                    if let Some(ref cand) = best {
                        if cand.effective_g_mm_s <= target_g {
                            break;
                        }
                    }
                }
            }
        }
    }

    let Some(winner) = best else {
        return Ok(OptimizationActionResult {
            action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de: "Keine fehlerfreie Wuchtbohrung mit sicherer 3D-Wandstärke im zulässigen Bauraum gefunden — Dokument unverändert.".to_string(),
            details_de: vec![format!(
                "Alle geprüften Radien (max. Ø{max_dia:.1} mm × {max_depth:.1} mm, Mindestwandstärke {wall_margin:.1} mm) ergaben keinen kollisions- und durchbruchsfreien Materialabtrag."
            )],
            after: before.clone(),
            before,
        });
    };

    if winner.effective_g_mm_s >= before_eff_g - 1.0e-6 {
        return Ok(OptimizationActionResult {
            action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de: format!(
                "Keine Verbesserung gegenüber max(G_stat, G_dyn) = {:.2} mm/s erreicht — Dokument unverändert.",
                before_eff_g
            ),
            details_de: vec![format!(
                "Bester zulässiger Kandidat erreichte G_stat = {:.2} mm/s, G_dyn = {:.2} mm/s.",
                winner.g_stat_mm_s, winner.g_dyn_mm_s
            )],
            after: before.clone(),
            before,
        });
    }

    // Final exact OCCT B-Rep local wall ligament + full document rebuild + watertightness audit
    // runs ONCE on the winning candidate (checking hole 2 against `base_solid - hole 1` for
    // 2-plane balancing so opposing holes can NEVER violate inter-hole wall thickness).
    let mut progressive_solid: Option<hainbuch_kernel::BrepSolid> = None;
    for (idx, h) in winner.holes.iter().enumerate() {
        let check_solid = progressive_solid.as_ref().unwrap_or(base_solid);
        if !balance_hole_has_safe_wall_ligament(
            check_solid,
            h.plane,
            h.x_mm,
            h.y_mm,
            h.diameter_mm,
            h.depth_mm,
            wall_margin,
        ) {
            return Ok(OptimizationActionResult {
                action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
                applied: false,
                feature_id_added: None,
                summary_de:
                    "Wuchtbohrung unterschreitet die exakte 3D-B-Rep-Mindestwandstärke — Dokument unverändert."
                        .to_string(),
                details_de: Vec::new(),
                after: before.clone(),
                before,
            });
        }
        if idx + 1 < winner.holes.len() {
            let cut_cyl = hainbuch_kernel::BrepSolid::extrude_circle(
                h.plane.to_frame(),
                [h.x_mm, h.y_mm],
                (h.diameter_mm * 0.5).max(0.2),
                h.depth_mm,
                false,
            );
            if let Ok(cyl) = cut_cyl {
                if let Ok(cut_res) = check_solid.cut(&cyl) {
                    progressive_solid = Some(cut_res);
                }
            }
        }
    }
    let mut verify_doc = base_doc.clone();
    for (idx, h) in winner.holes.iter().enumerate() {
        let feat_name = if idx == 0 {
            AUTO_BALANCE_HOLE_P1
        } else {
            AUTO_BALANCE_HOLE_P2
        };
        verify_doc.push_feature(
            feat_name,
            make_balance_hole_feature(h.plane, h.x_mm, h.y_mm, h.diameter_mm, h.depth_mm),
        );
    }
    let winner_build = verify_doc.rebuild_incremental(&mut cache, 0.25);
    if has_rebuild_errors(&winner_build)
        || winner_build.solid.is_none()
        || winner_build.mass_props.num_solids != 1
    {
        return Ok(OptimizationActionResult {
            action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de:
                "Vollständiger OCCT-Rebuild der gewählten Wuchtbohrung schlug fehl — Dokument unverändert."
                    .to_string(),
            details_de: Vec::new(),
            after: before.clone(),
            before,
        });
    }
    if !winner_build
        .mesh
        .audit_mesh_quality(Some(winner_build.mass_props.volume_mm3))
        .watertight
    {
        return Ok(OptimizationActionResult {
            action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de:
                "Wuchtbohrung verletzt die Wasserdichtigkeit des B-Rep-Netzes — Dokument unverändert."
                    .to_string(),
            details_de: Vec::new(),
            after: before.clone(),
            before,
        });
    }

    // Capture post-optimization snapshot on `verify_doc` BEFORE mutating `*doc` so any fallible
    // snapshot error leaves `*doc` strictly untouched (transactional guarantee).
    let after = capture_engineering_snapshot_from_build(
        &verify_doc,
        &winner_build,
        rpm,
        cfg.axis,
        cfg.target_grade,
    )?;
    if !after.balancing_g_mm_s.is_finite() || !after.dynamic_g_mm_s.is_finite() {
        return Err(CoreError::InvalidDocument(
            "Nach-Wucht-Analyse lieferte nicht-endliche G-Werte — Dokument unverändert.".into(),
        ));
    }

    // Commit winning feature(s) directly into *doc (replacing any prior auto-balance holes cleanly)
    if had_prior_balance_hole {
        doc.features
            .retain(|f| !is_auto_balance_feature_name(&f.name));
    }
    let mut added_fids = Vec::with_capacity(winner.holes.len());
    for (idx, h) in winner.holes.iter().enumerate() {
        let feat_name = if idx == 0 {
            AUTO_BALANCE_HOLE_P1
        } else {
            AUTO_BALANCE_HOLE_P2
        };
        let fid = doc.push_feature(
            feat_name,
            make_balance_hole_feature(h.plane, h.x_mm, h.y_mm, h.diameter_mm, h.depth_mm),
        );
        added_fids.push(fid);
    }
    let primary_fid = added_fids[0];

    let after_eff_g = after.balancing_g_mm_s.max(after.dynamic_g_mm_s);
    let improvement_pct = if before_eff_g > 1.0e-9 {
        (1.0 - after_eff_g / before_eff_g) * 100.0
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
            "Statisch {} erreicht, aber 2-Ebenen G_dyn = {:.2} mm/s (Rest-Momentenunwucht C = {:.1} g·mm²)",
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

    let primary_hole = &winner.holes[0];
    let summary_de = if winner.holes.len() == 2 {
        let h2 = &winner.holes[1];
        format!(
            "2-Ebenen-Wuchtbohrungen Ø{:.1}×{:.2} mm & Ø{:.1}×{:.2} mm eingefügt: G_stat {:.2} → {:.2} mm/s, G_dyn {:.2} → {:.2} mm/s (-{:.1} %, {status_tag}).",
            primary_hole.diameter_mm,
            primary_hole.depth_mm,
            h2.diameter_mm,
            h2.depth_mm,
            before.balancing_g_mm_s,
            after.balancing_g_mm_s,
            before.dynamic_g_mm_s,
            after.dynamic_g_mm_s,
            improvement_pct,
        )
    } else {
        format!(
            "Wuchtbohrung Ø{:.1} mm × {:.2} mm bei r = {:.1} mm eingefügt: G_stat {:.2} → {:.2} mm/s, G_dyn {:.2} → {:.2} mm/s (-{:.1} %, {status_tag}).",
            primary_hole.diameter_mm,
            primary_hole.depth_mm,
            primary_hole.r_drill_mm,
            before.balancing_g_mm_s,
            after.balancing_g_mm_s,
            before.dynamic_g_mm_s,
            after.dynamic_g_mm_s,
            improvement_pct,
        )
    };
    let mut details_de = Vec::new();
    for (idx, (fid, h)) in added_fids.iter().zip(winner.holes.iter()).enumerate() {
        let fname = if idx == 0 {
            AUTO_BALANCE_HOLE_P1
        } else {
            AUTO_BALANCE_HOLE_P2
        };
        details_de.push(format!(
            "Feature #{fid} '{fname}' auf Ebene {} (Offset {:.2} mm), Position ({:.2}, {:.2}) mm, Ø{:.1} × {:.2} mm (3D-Wandstärke >= {wall_margin:.1} mm geprüft).",
            h.plane.base.short_label(),
            h.plane.offset_mm,
            h.x_mm,
            h.y_mm,
            h.diameter_mm,
            h.depth_mm
        ));
    }
    details_de.push(format!(
        "Exzentrizität: {:.2} µm → {:.2} µm | Fliehkraft bei {:.0} rpm: {:.1} N → {:.1} N | Momentenunwucht C: {:.1} → {:.1} g·mm².",
        before.eccentricity_um,
        after.eccentricity_um,
        rpm,
        before.centrifugal_unbalance_force_n,
        after.centrifugal_unbalance_force_n,
        before.couple_unbalance_g_mm2,
        after.couple_unbalance_g_mm2
    ));
    details_de.push(format!(
        "Abgetragenes Volumen: {:.1} mm³ ({:.2} g), kalibriert in {} Closed-Loop-Durchläufen (0 Rebuild-Fehler, wasserdichter Einzelkörper).",
        winner.volume_removed_mm3,
        winner.volume_removed_mm3 * density * 1.0e-3,
        winner.passes_used
    ));

    Ok(OptimizationActionResult {
        action_name: "Auto-Auswuchten (ISO 1940-1)".to_string(),
        applied: true,
        feature_id_added: Some(primary_fid),
        summary_de,
        details_de,
        before,
        after,
    })
}

fn extract_unbalance_vectors(
    mp: &hainbuch_kernel::MassProperties,
    inertia: &hainbuch_kernel::InertiaTensor,
    density_g_cm3: f64,
    axis: BalancingAxis,
) -> Option<([f64; 2], [f64; 2])> {
    let mass_g = mp.volume_mm3 * density_g_cm3 * 1.0e-3;
    let (ea, eb, _) = transverse_cog_and_outer_radius(mp, axis);
    let u_stat = [mass_g * ea, mass_g * eb];
    let mi = inertia.mass_inertia_kg_mm2(density_g_cm3);
    if !mi.valid {
        return None;
    }
    let couple = match axis {
        BalancingAxis::Y => [-mi.ixy * 1000.0, -mi.iyz * 1000.0],
        BalancingAxis::Z => [-mi.ixz * 1000.0, -mi.iyz * 1000.0],
        BalancingAxis::X => [-mi.ixy * 1000.0, -mi.ixz * 1000.0],
    };
    if !u_stat.iter().all(|v| v.is_finite()) || !couple.iter().all(|v| v.is_finite()) {
        return None;
    }
    Some((u_stat, couple))
}

/// Builds the combined `(centerline[N_CL], radial_rings[N_CL * N_RINGS * N_AZ], bottom[N_BOTTOM])`
/// 3D wall-ligament guard probe points for a candidate balance hole, probing the bore wall itself
/// (`r_hole`), intermediate (`r_hole + 0.5*wall_margin`), and outer (`r_hole + wall_margin`) rings
/// across 12 azimuths so narrow internal KSS channels or bolt holes can NEVER slip between the
/// centerline and outer guard ring.
const LIGAMENT_N_CL: usize = 8;
const LIGAMENT_N_RINGS: usize = 3;
const LIGAMENT_N_AZ: usize = 12;
const LIGAMENT_N_BOTTOM: usize = 5;

fn build_balance_hole_ligament_probe_points(
    plane: PlaneRef,
    x_mm: f64,
    y_mm: f64,
    diameter_mm: f64,
    depth_mm: f64,
    wall_margin: f64,
) -> Option<Vec<[f64; 3]>> {
    if !diameter_mm.is_finite()
        || !depth_mm.is_finite()
        || !wall_margin.is_finite()
        || diameter_mm <= 0.0
        || depth_mm <= 0.0
        || wall_margin < 0.0
    {
        return None;
    }
    let frame = plane.to_frame();
    let norm3 = |a: [f64; 3]| -> Option<[f64; 3]> {
        let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        if l.is_finite() && l > 1.0e-9 {
            Some([a[0] / l, a[1] / l, a[2] / l])
        } else {
            None
        }
    };
    let (u, v, n) = (
        norm3(frame.u_axis)?,
        norm3(frame.v_axis)?,
        norm3(frame.normal)?,
    );
    let p0 = [
        frame.origin[0] + frame.u_axis[0] * x_mm + frame.v_axis[0] * y_mm,
        frame.origin[1] + frame.u_axis[1] * x_mm + frame.v_axis[1] * y_mm,
        frame.origin[2] + frame.u_axis[2] * x_mm + frame.v_axis[2] * y_mm,
    ];
    let add_scaled = |base: [f64; 3], dir: [f64; 3], s: f64| -> [f64; 3] {
        [
            base[0] + dir[0] * s,
            base[1] + dir[1] * s,
            base[2] + dir[2] * s,
        ]
    };

    let r_hole = 0.5 * diameter_mm;
    let ring_radii = [r_hole, r_hole + 0.5 * wall_margin, r_hole + wall_margin];
    let mut pts = Vec::with_capacity(
        LIGAMENT_N_CL + LIGAMENT_N_CL * LIGAMENT_N_RINGS * LIGAMENT_N_AZ + LIGAMENT_N_BOTTOM,
    );
    let mut cl_depths = Vec::with_capacity(LIGAMENT_N_CL);
    for i in 0..LIGAMENT_N_CL {
        let t = (i as f64 + 0.5) / (LIGAMENT_N_CL as f64);
        let d = (t * depth_mm).max(0.25_f64.min(depth_mm));
        cl_depths.push(d);
        pts.push(add_scaled(p0, n, d));
    }
    for &d in &cl_depths {
        let center = add_scaled(p0, n, d);
        for &r_ring in &ring_radii {
            for a in 0..LIGAMENT_N_AZ {
                let ang = (a as f64) * (2.0 * PI / (LIGAMENT_N_AZ as f64));
                let p_u = add_scaled(center, u, r_ring * ang.cos());
                pts.push(add_scaled(p_u, v, r_ring * ang.sin()));
            }
        }
    }
    let bottom_center = add_scaled(p0, n, depth_mm + wall_margin);
    pts.push(bottom_center);
    for a in 0..4 {
        let ang = (a as f64) * (0.5 * PI);
        let p_u = add_scaled(bottom_center, u, r_hole * ang.cos());
        pts.push(add_scaled(p_u, v, r_hole * ang.sin()));
    }
    Some(pts)
}

fn evaluate_ligament_classification(inside: &[bool], _depth_mm: f64) -> bool {
    let station_stride = LIGAMENT_N_RINGS * LIGAMENT_N_AZ;
    let expected = LIGAMENT_N_CL + LIGAMENT_N_CL * station_stride + LIGAMENT_N_BOTTOM;
    if inside.len() != expected {
        return false;
    }
    let cl_in = &inside[..LIGAMENT_N_CL];
    let Some(first_in_idx) = cl_in.iter().position(|&b| b) else {
        return false;
    };
    if cl_in[first_in_idx..].iter().any(|&b| !b) {
        return false;
    }
    for st in first_in_idx..LIGAMENT_N_CL {
        let ring_off = LIGAMENT_N_CL + st * station_stride;
        if inside[ring_off..ring_off + station_stride]
            .iter()
            .any(|&b| !b)
        {
            return false;
        }
    }
    let bot_off = LIGAMENT_N_CL + LIGAMENT_N_CL * station_stride;
    inside[bot_off..bot_off + LIGAMENT_N_BOTTOM]
        .iter()
        .all(|&b| b)
}

/// Fast sub-millisecond point-in-solid classification against a watertight `RenderMesh`
/// using an axis-aligned `+X` ray from a tiny irrational-jittered origin (avoids hitting
/// axis-aligned edges/vertices while rejecting >99% of triangles in 4 scalar bounds checks).
fn mesh_point_inside(mesh: &hainbuch_kernel::RenderMesh, pt: [f64; 3]) -> bool {
    if mesh.indices.len() < 12 || mesh.positions.is_empty() {
        return false;
    }
    let ox = pt[0];
    let oy = pt[1] + 1.371_9e-5;
    let oz = pt[2] + 2.193_7e-5;
    let mut hits = 0usize;
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= mesh.positions.len() || i1 >= mesh.positions.len() || i2 >= mesh.positions.len() {
            continue;
        }
        let p0 = mesh.positions[i0];
        let p1 = mesh.positions[i1];
        let p2 = mesh.positions[i2];
        let y0 = f64::from(p0[1]);
        let y1 = f64::from(p1[1]);
        let y2 = f64::from(p2[1]);
        if y0.max(y1).max(y2) < oy || y0.min(y1).min(y2) > oy {
            continue;
        }
        let z0 = f64::from(p0[2]);
        let z1 = f64::from(p1[2]);
        let z2 = f64::from(p2[2]);
        if z0.max(z1).max(z2) < oz || z0.min(z1).min(z2) > oz {
            continue;
        }
        let x0 = f64::from(p0[0]);
        let x1 = f64::from(p1[0]);
        let x2 = f64::from(p2[0]);
        if x0.max(x1).max(x2) < ox - 1.0e-6 {
            continue;
        }
        // Exact 2D barycentric intersection in the YZ plane for ray `(ox + t, oy, oz)`
        let e1y = y1 - y0;
        let e1z = z1 - z0;
        let e2y = y2 - y0;
        let e2z = z2 - z0;
        let det = e1y * e2z - e1z * e2y;
        if det.abs() < 1.0e-12 {
            continue;
        }
        let inv_det = 1.0 / det;
        let dy = oy - y0;
        let dz = oz - z0;
        let u = (dy * e2z - dz * e2y) * inv_det;
        if !(0.0..=1.0).contains(&u) {
            continue;
        }
        let v = (e1y * dz - e1z * dy) * inv_det;
        if v < 0.0 || u + v > 1.0 {
            continue;
        }
        let hit_x = x0 + u * (x1 - x0) + v * (x2 - x0);
        if hit_x > ox + 1.0e-6 {
            hits += 1;
        }
    }
    (hits % 2) == 1
}

/// Probes the first contiguous solid material interval `[d_enter, d_exit]` along the
/// drill centerline `p(d) = p0 + d * n` for `d in [0, axial_span]`.
fn probe_local_axial_solid_span(
    mesh: &hainbuch_kernel::RenderMesh,
    plane: PlaneRef,
    x_mm: f64,
    y_mm: f64,
    axial_span: f64,
) -> Option<(f64, f64)> {
    if !axial_span.is_finite() || axial_span <= 0.5 {
        return None;
    }
    let frame = plane.to_frame();
    let n_len =
        (frame.normal[0].powi(2) + frame.normal[1].powi(2) + frame.normal[2].powi(2)).sqrt();
    if !n_len.is_finite() || n_len <= 1.0e-9 {
        return None;
    }
    let n = [
        frame.normal[0] / n_len,
        frame.normal[1] / n_len,
        frame.normal[2] / n_len,
    ];
    let p0 = [
        frame.origin[0] + frame.u_axis[0] * x_mm + frame.v_axis[0] * y_mm,
        frame.origin[1] + frame.u_axis[1] * x_mm + frame.v_axis[1] * y_mm,
        frame.origin[2] + frame.u_axis[2] * x_mm + frame.v_axis[2] * y_mm,
    ];
    let is_in = |d: f64| -> bool {
        mesh_point_inside(mesh, [p0[0] + n[0] * d, p0[1] + n[1] * d, p0[2] + n[2] * d])
    };
    const SAMPLES: usize = 48;
    let step = axial_span / (SAMPLES as f64);
    let mut first_in: Option<usize> = None;
    let mut first_out_after_in: Option<usize> = None;
    for i in 0..SAMPLES {
        let d = (i as f64 + 0.5) * step;
        let inside = is_in(d);
        if first_in.is_none() {
            if inside {
                first_in = Some(i);
            }
        } else if !inside {
            first_out_after_in = Some(i);
            break;
        }
    }
    let i_in = first_in?;
    let mut d_enter = if i_in == 0 {
        0.0
    } else {
        let mut lo = (i_in as f64 - 0.5) * step;
        let mut hi = (i_in as f64 + 0.5) * step;
        for _ in 0..8 {
            let mid = 0.5 * (lo + hi);
            if is_in(mid) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        hi
    };
    if d_enter < 0.05 {
        d_enter = 0.0;
    }
    let d_exit = match first_out_after_in {
        None => axial_span,
        Some(i_out) => {
            let mut lo = (i_out as f64 - 0.5) * step;
            let mut hi = (i_out as f64 + 0.5) * step;
            for _ in 0..8 {
                let mid = 0.5 * (lo + hi);
                if is_in(mid) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lo
        }
    };
    if d_exit <= d_enter + 0.5 {
        None
    } else {
        Some((d_enter, d_exit))
    }
}

fn balance_hole_has_safe_wall_ligament_mesh(
    mesh: &hainbuch_kernel::RenderMesh,
    plane: PlaneRef,
    x_mm: f64,
    y_mm: f64,
    diameter_mm: f64,
    depth_mm: f64,
    wall_margin: f64,
) -> bool {
    let Some(pts) = build_balance_hole_ligament_probe_points(
        plane,
        x_mm,
        y_mm,
        diameter_mm,
        depth_mm,
        wall_margin,
    ) else {
        return false;
    };
    let inside: Vec<bool> = pts.iter().map(|&p| mesh_point_inside(mesh, p)).collect();
    evaluate_ligament_classification(&inside, depth_mm)
}

/// Verifies against the exact 3D B-Rep solid that drilling `(x_mm, y_mm, diameter_mm, depth_mm)`
/// on `plane` engages solid material and maintains at least `wall_margin` radial wall thickness
/// around the entire bore circumference (catching stepped outer walls, inner clamping cones/bores,
/// pockets, and KSS channels) as well as `wall_margin` axial bottom ligament (no breakthrough).
fn balance_hole_has_safe_wall_ligament(
    solid: &hainbuch_kernel::BrepSolid,
    plane: PlaneRef,
    x_mm: f64,
    y_mm: f64,
    diameter_mm: f64,
    depth_mm: f64,
    wall_margin: f64,
) -> bool {
    let Some(pts) = build_balance_hole_ligament_probe_points(
        plane,
        x_mm,
        y_mm,
        diameter_mm,
        depth_mm,
        wall_margin,
    ) else {
        return false;
    };
    let inside = solid.classify_points_in_solid(&pts);
    evaluate_ligament_classification(&inside, depth_mm)
}

struct BalanceEval {
    u_proj_g_mm: f64,
    g_stat_mm_s: f64,
    g_dyn_mm_s: f64,
    effective_g_mm_s: f64,
    volume_mm3: f64,
}

#[allow(clippy::too_many_arguments)]
fn evaluate_balance_hole_candidate(
    base_solid: &hainbuch_kernel::BrepSolid,
    plane: PlaneRef,
    x_mm: f64,
    y_mm: f64,
    diameter_mm: f64,
    depth_mm: f64,
    density_g_cm3: f64,
    rpm: f64,
    axis: BalancingAxis,
    target_grade: Iso1940Grade,
    u_a: f64,
    u_b: f64,
) -> Option<BalanceEval> {
    let hole = hainbuch_kernel::BrepSolid::extrude_circle(
        plane.to_frame(),
        [x_mm, y_mm],
        (diameter_mm * 0.5).max(0.2),
        depth_mm,
        false,
    )
    .ok()?;
    let solid = base_solid.cut(&hole).ok()?;
    let mp = solid.mass_properties();
    if !mp.volume_mm3.is_finite() || mp.volume_mm3 <= 0.0 || mp.num_solids != 1 {
        return None;
    }
    let inertia = solid.inertia_tensor();
    let bal = compute_balancing_report(
        &mp,
        &inertia,
        density_g_cm3,
        axis,
        [0.0, 0.0, 0.0],
        rpm,
        target_grade,
        None,
    );
    let (ca, cb, _) = transverse_cog_and_outer_radius(&mp, axis);
    let mass_g = mp.volume_mm3 * density_g_cm3 * 1.0e-3;
    let u_proj_g_mm = mass_g * (ca * u_a + cb * u_b);
    let g_stat_mm_s = bal.g_value_mm_s;
    let g_dyn_mm_s = bal.dynamic_g_value_mm_s;
    let effective_g_mm_s = g_stat_mm_s.max(g_dyn_mm_s);
    let volume_mm3 = mp.volume_mm3;
    Some(BalanceEval {
        u_proj_g_mm,
        g_stat_mm_s,
        g_dyn_mm_s,
        effective_g_mm_s,
        volume_mm3,
    })
}

struct TwoPlaneBalanceEval {
    g_stat_mm_s: f64,
    g_dyn_mm_s: f64,
    effective_g_mm_s: f64,
    volume_mm3: f64,
    u_stat_rem: [f64; 2],
    c_rem: [f64; 2],
}

#[allow(clippy::too_many_arguments)]
fn evaluate_two_plane_balance_candidate(
    base_solid: &hainbuch_kernel::BrepSolid,
    hole1: &BalanceHoleSpec,
    hole2: &BalanceHoleSpec,
    density_g_cm3: f64,
    rpm: f64,
    axis: BalancingAxis,
    target_grade: Iso1940Grade,
) -> Option<TwoPlaneBalanceEval> {
    let h1 = hainbuch_kernel::BrepSolid::extrude_circle(
        hole1.plane.to_frame(),
        [hole1.x_mm, hole1.y_mm],
        (hole1.diameter_mm * 0.5).max(0.2),
        hole1.depth_mm,
        false,
    )
    .ok()?;
    let h2 = hainbuch_kernel::BrepSolid::extrude_circle(
        hole2.plane.to_frame(),
        [hole2.x_mm, hole2.y_mm],
        (hole2.diameter_mm * 0.5).max(0.2),
        hole2.depth_mm,
        false,
    )
    .ok()?;
    let solid = base_solid.cut(&h1).ok()?.cut(&h2).ok()?;
    let mp = solid.mass_properties();
    if !mp.volume_mm3.is_finite() || mp.volume_mm3 <= 0.0 || mp.num_solids != 1 {
        return None;
    }
    let inertia = solid.inertia_tensor();
    let bal = compute_balancing_report(
        &mp,
        &inertia,
        density_g_cm3,
        axis,
        [0.0, 0.0, 0.0],
        rpm,
        target_grade,
        None,
    );
    let (u_stat_rem, c_rem) = extract_unbalance_vectors(&mp, &inertia, density_g_cm3, axis)?;
    let g_stat_mm_s = bal.g_value_mm_s;
    let g_dyn_mm_s = bal.dynamic_g_value_mm_s;
    if !g_stat_mm_s.is_finite() || !g_dyn_mm_s.is_finite() {
        return None;
    }
    let effective_g_mm_s = g_stat_mm_s.max(g_dyn_mm_s);
    let volume_mm3 = mp.volume_mm3;
    Some(TwoPlaneBalanceEval {
        g_stat_mm_s,
        g_dyn_mm_s,
        effective_g_mm_s,
        volume_mm3,
        u_stat_rem,
        c_rem,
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
    if !rpm.is_finite() || rpm <= 0.0 {
        return Err(CoreError::InvalidDocument(
            "Ungültige Drehzahl für Toleranz-Optimierung (rpm muss endlich und > 0 sein).".into(),
        ));
    }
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
                    ..Default::default()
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

    let applied = added_count > 0 || updated_count > 0;
    let after = capture_engineering_snapshot_from_build(doc, &build, rpm, axis, target_grade)?;
    let summary_de = if applied {
        format!(
            "{} PMI-GD&T-Toleranzen optimiert ({added_count} neu, {updated_count} aktualisiert), {dimensional_notes_count} ISO-286/Maß-Empfehlungen dokumentiert, geschätztes Fertigungs-Einsparpotenzial ~{:.0} %.",
            added_count + updated_count,
            total_saving_pct.min(60.0)
        )
    } else {
        format!(
            "Keine geometrischen PMI-GD&T-Symbole geändert ({dimensional_notes_count} reine ISO-286/Maß-Empfehlungen dokumentiert — Dokument unverändert)."
        )
    };

    Ok(OptimizationActionResult {
        action_name: "Toleranz-Optimierung (PMI GD&T)".to_string(),
        applied,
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
    if !rpm.is_finite() || rpm <= 0.0 {
        return Err(CoreError::InvalidDocument(
            "Ungültige Drehzahl für KSS-Spülkanäle (rpm muss endlich und > 0 sein).".into(),
        ));
    }
    if count == 0
        || count > 64
        || !dia_mm.is_finite()
        || dia_mm < 0.5
        || !bcd_mm.is_finite()
        || bcd_mm < 0.0
        || (count > 1 && bcd_mm <= 1.0e-6)
        || !depth_mm.is_finite()
        || depth_mm < 0.5
    {
        return Err(CoreError::InvalidDocument(
            "Ungültige KSS-Spülkanal-Parameter (Anzahl 1..64, Ø ≥ 0,5 mm, Tiefe ≥ 0,5 mm, LK > 0 bei Anzahl > 1).".into(),
        ));
    }
    if count > 1 {
        let min_web_mm = 1.0;
        let chord_mm = bcd_mm * (PI / (count as f64)).sin();
        if !chord_mm.is_finite() || chord_mm < dia_mm + min_web_mm {
            return Err(CoreError::InvalidDocument(format!(
                "KSS-Spülkanäle unterschreiten die Mindest-Stegbreite von {min_web_mm:.1} mm (Sehnenabstand {chord_mm:.2} mm < Ø{dia_mm:.2} + {min_web_mm:.1} mm)."
            )));
        }
    }

    let mut cache = RebuildCache::default();
    let build_before = doc.rebuild_incremental(&mut cache, 0.25);
    let before =
        capture_engineering_snapshot_from_build(doc, &build_before, rpm, axis, target_grade)?;
    let mp = &build_before.mass_props;
    let (_, _, r_outer) = transverse_cog_and_outer_radius(mp, axis);
    if 0.5 * bcd_mm + 0.5 * dia_mm > r_outer - 1.0 {
        return Ok(OptimizationActionResult {
            action_name: "KSS-Spülkanäle einfügen".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de: format!(
                "KSS-Spülkanäle auf LK Ø{bcd_mm:.1} mm (Bohrung Ø{dia_mm:.1} mm) unterschreiten die Außenwandstärke am Bauteilradius R = {r_outer:.1} mm - Bauteil unverändert."
            ),
            details_de: Vec::new(),
            after: before.clone(),
            before,
        });
    }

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
    let after_watertight = build_after
        .mesh
        .audit_mesh_quality(Some(build_after.mass_props.volume_mm3))
        .watertight;
    if !removed_vol_mm3.is_finite()
        || removed_vol_mm3 <= 1.0e-3
        || build_after.mass_props.num_solids != 1
        || !after_watertight
    {
        return Ok(OptimizationActionResult {
            action_name: "KSS-Spülkanäle einfügen".to_string(),
            applied: false,
            feature_id_added: None,
            summary_de: format!(
                "KSS-Spülkanäle auf LK Ø{bcd_mm:.1} mm erzeugen keinen intakten wasserdichten Einzelkörper (Abtrag {removed_vol_mm3:.4} mm³, Körper {}, wasserdicht: {after_watertight}) - Bauteil unverändert.",
                build_after.mass_props.num_solids
            ),
            details_de: vec![format!(
                "Bitte Lochkreis Ø{bcd_mm:.1} mm und Bohrtiefe {depth_mm:.1} mm auf der {}-Achse prüfen.",
                axis.label()
            )],
            after: before.clone(),
            before,
        });
    }

    let after =
        capture_engineering_snapshot_from_build(&clone, &build_after, rpm, axis, target_grade)?;
    let fid = doc.push_feature("KSS_Spuelkanaele_Auto", feat_kind);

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
    if !rpm.is_finite() || rpm <= 0.0 {
        return Err(CoreError::InvalidDocument(
            "Ungültige Drehzahl für Werkstoff-/Parameter-Optimierung (rpm muss endlich und > 0 sein)."
                .into(),
        ));
    }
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

    let after =
        capture_engineering_snapshot_from_build(&candidate, &build_after, rpm, axis, target_grade)?;
    *doc = candidate;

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
    if v == 0.0 {
        return "0".to_string();
    }
    if v.abs() >= 1.0e12 || v.abs() < 1.0e-6 {
        return format!("{v:.6e}");
    }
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
        assert!(
            path.is_file(),
            "Required example fixture missing at {} — missing fixtures must fail loudly",
            path.display()
        );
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

    #[test]
    fn auto_balance_two_plane_couple_unbalance_and_3d_wall_ligament_safety() {
        // 1. Pure dynamic couple unbalance: identical eccentric holes at opposite ends & opposite sides
        //    => static CoG eccentricity ~ 0, but G_dyn >> 2.5 mm/s!
        let mut couple_doc = PartDocument::empty("Pure_Couple_Rotor");
        couple_doc.material = MaterialKind::AlloySteel42CrMo4;
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 60.0, false);
        let sk_id = couple_doc.push_feature(
            "Skizze_Rotor",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        couple_doc.push_feature(
            "Rotor_Zylinder",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 90.0,
                symmetric: false,
                reverse: false,
            },
        );
        // Bottom hole at (+40, 0) from y = 0 (+Y)
        couple_doc.push_feature(
            "Couple_Hole_Bottom",
            make_balance_hole_feature(PlaneRef::new(BasePlane::Top, 0.0), 40.0, 0.0, 12.0, 22.0),
        );
        // Top hole at (-40, 0) from y = 90 (-Y)
        couple_doc.push_feature(
            "Couple_Hole_Top",
            make_balance_hole_feature(
                PlaneRef::new(BasePlane::Bottom, -90.0),
                -40.0,
                0.0,
                12.0,
                22.0,
            ),
        );

        let cfg = AutoBalanceConfig {
            rpm: 6000.0,
            axis: BalancingAxis::Y,
            target_grade: Iso1940Grade::G2_5,
            drill_from_top: false,
            max_hole_dia_mm: 16.0,
            max_hole_depth_mm: 35.0,
            min_wall_margin_mm: 6.0,
        };
        let res = apply_auto_balance_hole(&mut couple_doc, &cfg).expect("2-plane balance");
        assert!(
            res.applied,
            "Pure couple unbalance must trigger 2-plane balancing: {}",
            res.summary_de
        );
        assert!(
            res.before.balancing_g_mm_s < 1.0 && res.before.dynamic_g_mm_s > 15.0,
            "Expected pure couple before: G_stat={:.3}, G_dyn={:.3}",
            res.before.balancing_g_mm_s,
            res.before.dynamic_g_mm_s
        );
        assert!(
            res.after.balancing_g_mm_s <= 2.5 && res.after.dynamic_g_mm_s <= 2.5,
            "After 2-plane balancing BOTH G_stat ({:.3}) and G_dyn ({:.3}) must be <= 2.5 mm/s",
            res.after.balancing_g_mm_s,
            res.after.dynamic_g_mm_s
        );
        assert!(res.after.mesh_watertight);

        // 2. Thin-walled hollow sleeve (R_out=60, R_in=52 -> 8 mm wall):
        //    min_wall_margin_mm = 6.0 leaves zero legal radial space (2*6 + 2 = 14 > 8 mm).
        //    3D B-Rep ligament guard MUST reject drilling into the inner bore!
        let mut sleeve = PartDocument::empty("Thin_Wall_Sleeve");
        sleeve.material = MaterialKind::AlloySteel42CrMo4;
        let mut sk_o = Sketch2D::new();
        sk_o.add_circle(0.0, 0.0, 60.0, false);
        let sk_o_id = sleeve.push_feature(
            "Skizze_OD",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_o,
            },
        );
        sleeve.push_feature(
            "Outer_Cyl",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_o_id,
                depth_mm: 60.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut sk_i = Sketch2D::new();
        sk_i.add_circle(0.0, 0.0, 52.0, false);
        let sk_i_id = sleeve.push_feature(
            "Skizze_ID",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_i,
            },
        );
        sleeve.push_feature(
            "Inner_Bore",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_i_id,
                depth_mm: 60.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );
        // Add small asymmetric notch on outer rim to create unbalance
        sleeve.push_feature(
            "Rim_Notch",
            make_balance_hole_feature(PlaneRef::new(BasePlane::Top, 0.0), 56.0, 0.0, 5.0, 12.0),
        );
        let feat_count_before = sleeve.features.len();
        let sleeve_res = apply_auto_balance_hole(&mut sleeve, &cfg).expect("sleeve balance");
        assert!(
            !sleeve_res.applied,
            "3D B-Rep ligament guard must reject balance hole through an 8 mm thin wall when margin=6 mm"
        );
        assert_eq!(sleeve.features.len(), feat_count_before);

        // 3. KSS circumferential ligament & invalid RPM guards + format_clean_number tiny positive check
        assert!(apply_kss_flush_channels(
            &mut couple_doc,
            4,
            6.0,
            0.0,
            20.0,
            true,
            6000.0,
            BalancingAxis::Y,
            Iso1940Grade::G2_5
        )
        .is_err());
        assert!(apply_kss_flush_channels(
            &mut couple_doc,
            12,
            10.0,
            30.0,
            20.0,
            true,
            6000.0,
            BalancingAxis::Y,
            Iso1940Grade::G2_5
        )
        .is_err());
        assert!(format_clean_number(1.0e-10) != "0");

        // 4. apply_tolerance_optimizations must return applied=false when only ISO-286 dimensional items exist
        let mut dim_only_scan = run_assembly_tolerance_scan(
            "DimOnly",
            &ScanLoadCase::default(),
            &default_chuck_tolerance_specs(),
            100,
        );
        dim_only_scan.items.retain(|it| {
            matches!(
                it.category,
                ToleranceCategory::PistonGuideClearance
                    | ToleranceCategory::SegmentWallThickness
                    | ToleranceCategory::ElastomerSlotWidth
            )
        });
        let pmi_before = couple_doc.pmi_gdt.len();
        let dim_res = apply_tolerance_optimizations(
            &mut couple_doc,
            &dim_only_scan,
            6000.0,
            BalancingAxis::Y,
            Iso1940Grade::G2_5,
        )
        .expect("dim-only tol opt");
        assert!(
            !dim_res.applied,
            "Dimensional-only tolerance items must not report applied=true"
        );
        assert_eq!(couple_doc.pmi_gdt.len(), pmi_before);
    }
}
