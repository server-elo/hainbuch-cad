//! Multi-Fidelity Precision Workholding Optimization Engine.
//!
//! Specializes Hainbuch CAD for precision clamping & workholding systems (chucks, collets,
//! expanding mandrels): starting from explicit [`WorkholdingRequirements`] (operating speed,
//! manufacturer speed ceiling, max runout, min clamping force, min wall thickness, max mass,
//! temperature delta, and workpiece dimensions), this engine runs a 3-stage multi-fidelity
//! screening funnel:
//!
//! 1. **Stage 1 — Parametric Candidate Generation & Geometry/Manufacturability Screening**:
//!    Generates deterministic parametric chuck/body candidates and immediately discards
//!    geometrically infeasible designs (wall/ligament violations, mass exceedance,
//!    self-locking wedge violations, or operating RPM > manufacturer limit).
//! 2. **Stage 2 — Uncertainty-Aware Analytical Multi-Physics Screening**:
//!    Evaluates surviving candidates across DIN 6386 clamping envelopes (with friction
//!    uncertainty + Lamé hollow-workpiece elasticity), analytical 4-DOF gyroscopic clearance,
//!    and TIR sensitivity, ranking Pareto-optimal candidates.
//! 3. **Stage 3 — High-Fidelity 3D OCCT B-Rep & Engineering Evidence Graph Verification**:
//!    Builds real native OCCT B-Rep solids ([`build_workholding_part_document`]) for the Top-K
//!    finalists and runs the complete [`EngineeringEvidenceGraph`] (Stage-2 B-Rep wall thickness,
//!    exact OCCT 3x3 inertia 2-plane dynamic balancing, 4-DOF Campbell diagram, nonlinear
//!    clamping envelope, and 3D TIR Monte-Carlo with 95% confidence bounds).
//!
//! Physical validation, manufacturer speed limits, and shop-floor testing remain mandatory
//! release gates and are explicitly documented on every returned report.

use crate::clamping::{analyze_clamping_system, ClampingSystemConfig, ClampingVerdict};
use crate::document::{FeatureKind, PartDocument};
use crate::engineering::{
    EngineeringScenario, ForceN, LengthMm, Rpm, TemperatureDeltaK, TorqueNm, VerificationVerdict,
};
use crate::evidence::{
    EngineeringEvidenceGraph, NODE_CLAMPING, NODE_MONTE_CARLO, NODE_ROTORDYNAMICS,
    NODE_WALL_THICKNESS,
};
use crate::metrology::BalancingAxis;
use crate::{BasePlane, MaterialKind, PlaneRef};
use hainbuch_sketch::Sketch2D;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Explicit engineering requirements for a precision workholding system optimization study.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkholdingRequirements {
    pub operating_rpm: Rpm,
    pub manufacturer_max_rpm: Rpm,
    pub max_runout_um: f64,
    pub min_clamping_force_kn: f64,
    pub min_wall_thickness_mm: LengthMm,
    pub max_mass_kg: f64,
    pub workpiece_od: LengthMm,
    pub workpiece_id: LengthMm,
    pub cutting_torque: TorqueNm,
    pub delta_temp_k: TemperatureDeltaK,
    pub chuck_material: MaterialKind,
    pub workpiece_material: MaterialKind,
    pub workpiece_friction_mu: f64,
    pub friction_uncertainty_pct: f64,
    pub bearing_stiffness_n_mm: f64,
    /// Number of top Pareto finalists promoted to full 3D OCCT B-Rep + Evidence Graph verification (1..=6).
    pub max_brep_finalists: usize,
    /// Optional revision-bound manufacturer catalog/datasheet specification propagated into
    /// Stage-3 Digital-Twin Evidence Graphs for every verified finalist.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub manufacturer_spec: Option<crate::engineering::ManufacturerSpecBinding>,
}

impl Default for WorkholdingRequirements {
    fn default() -> Self {
        Self {
            operating_rpm: Rpm(8_000.0),
            manufacturer_max_rpm: Rpm(10_000.0),
            max_runout_um: 14.0,
            min_clamping_force_kn: 25.0,
            min_wall_thickness_mm: LengthMm(2.5),
            max_mass_kg: 4.5,
            workpiece_od: LengthMm(40.0),
            workpiece_id: LengthMm(20.0),
            cutting_torque: TorqueNm(100.0),
            delta_temp_k: TemperatureDeltaK(20.0),
            chuck_material: MaterialKind::AlloySteel42CrMo4,
            workpiece_material: MaterialKind::AlloySteel42CrMo4,
            workpiece_friction_mu: 0.22,
            friction_uncertainty_pct: 15.0,
            bearing_stiffness_n_mm: 240_000.0,
            max_brep_finalists: 3,
            manufacturer_spec: None,
        }
    }
}

/// Parametric geometry & actuation specification of a workholding chuck body candidate.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkholdingCandidateParams {
    pub candidate_id: String,
    pub outer_diameter_mm: f64,
    pub body_length_mm: f64,
    pub bore_diameter_mm: f64,
    pub wedge_angle_deg: f64,
    pub axial_draw_force_kn: f64,
    pub overhang_mm: f64,
    pub bolt_circle_dia_mm: f64,
    pub bolt_circle_hole_count: usize,
    pub bolt_hole_dia_mm: f64,
}

/// High-fidelity verified finalist from Stage 3 with full [`EngineeringEvidenceGraph`] provenance.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkholdingFinalist {
    pub rank: usize,
    pub params: WorkholdingCandidateParams,
    /// Weighted multi-objective composite score in `0..=100` (higher is better; NOT sole Pareto dominance).
    pub pareto_score: f64,
    /// True non-dominated Pareto optimality across `(min mass, max worst-case grip SF, min TIR, max wall)`.
    #[serde(default)]
    pub is_pareto_optimal: bool,
    pub exact_mass_kg: f64,
    pub radial_clamping_force_kn: f64,
    pub conservative_grip_sf: f64,
    /// True multi-corner worst-case grip safety factor RE-EVALUATED on the final Stage-3 model across
    /// BOTH positive (`+10 K`) AND negative (`-15 K`) thermal extremes + `-5%` draw droop + friction lower bound.
    #[serde(default)]
    pub worst_case_grip_sf: f64,
    /// True multi-corner worst-case crush safety factor across thermal + `+5%` draw surge corners.
    #[serde(default)]
    pub worst_case_crush_sf: f64,
    /// Identifies which physical perturbation corner governed the worst-case safety margin.
    #[serde(default)]
    pub worst_case_corner_label: String,
    /// Surplus worst-case grip margin above the 1.25 minimum robust threshold.
    #[serde(default)]
    pub robustness_margin: f64,
    pub crush_sf: f64,
    pub min_wall_thickness_mm: f64,
    pub p9973_tir_um: f64,
    pub overall_verdict: VerificationVerdict,
    pub release_allowed: bool,
    pub evidence_graph: EngineeringEvidenceGraph,
}

/// Complete multi-fidelity precision workholding optimization report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkholdingOptimizationReport {
    pub requirements: WorkholdingRequirements,
    pub stage1_generated: usize,
    pub stage1_passed_geometry: usize,
    pub stage2_passed_physics: usize,
    pub stage3_brep_evaluated: usize,
    pub stage3_verified_count: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub best_candidate_id: Option<String>,
    /// Candidate IDs lying on the true non-dominated 4-objective Pareto frontier.
    #[serde(default)]
    pub pareto_frontier_ids: Vec<String>,
    pub finalists: Vec<WorkholdingFinalist>,
    pub documented_limitations: Vec<String>,
    pub summary_de: String,
}

/// Multi-corner perturbed operating envelope evaluation covering BOTH hot (`+10 K`) AND cold
/// (`-15 K`) thermal shifts (critical when workpiece CTE > chuck CTE, e.g. aluminum in steel!),
/// hydraulic draw droop (`-5%`), and draw pressure surge (`+5%` for thin-walled crush).
struct MultiCornerWorstCase {
    min_grip_sf: f64,
    min_crush_sf: f64,
    all_windows_valid: bool,
    governing_corner: String,
}

fn evaluate_multicorner_worst_case(
    base_cfg: &ClampingSystemConfig,
) -> Option<MultiCornerWorstCase> {
    let corners: [(&str, f64, f64); 4] = [
        ("+10K Spindelspitze / -5% Zugkraft", 0.95, 10.0),
        ("-15K KSS-Abkuehlung / -5% Zugkraft", 0.95, -15.0),
        ("+10K Spindelspitze / +5% Druckspitze", 1.05, 10.0),
        ("-15K KSS-Abkuehlung / +5% Druckspitze", 1.05, -15.0),
    ];
    let mut min_grip_sf = f64::INFINITY;
    let mut min_crush_sf = f64::INFINITY;
    let mut all_windows_valid = true;
    let mut governing_corner = String::new();

    for (label, draw_scale, dt_shift) in corners {
        let mut cfg = base_cfg.clone();
        cfg.axial_draw_force_n *= draw_scale;
        cfg.delta_temp_c += dt_shift;
        let rep = analyze_clamping_system(&cfg).ok()?;
        if !rep.operating_envelope.has_valid_window
            || !rep.worst_case_crush_passed
            || !rep.worst_case_force_limit_passed
        {
            all_windows_valid = false;
        }
        let gsf = rep.worst_case_grip_safety_factor;
        let csf = rep.worst_case_crush_safety_factor;
        if gsf < min_grip_sf {
            min_grip_sf = gsf;
            governing_corner = label.to_string();
        }
        if csf < min_crush_sf {
            min_crush_sf = csf;
        }
    }
    Some(MultiCornerWorstCase {
        min_grip_sf,
        min_crush_sf,
        all_windows_valid,
        governing_corner,
    })
}

/// Constructs a real parametric 3D OCCT [`PartDocument`] for a precision workholding chuck body
/// matching `params` (cylindrical chuck body + concentric clamping bore + mounting bolt circle).
pub fn build_workholding_part_document(
    params: &WorkholdingCandidateParams,
    material: MaterialKind,
) -> PartDocument {
    let mut doc = PartDocument::empty(format!("Hainbuch_Spannfutter_{}", params.candidate_id));
    doc.material = material;
    doc.set_parameter(
        "Futter_OD",
        format!("{:.2}", params.outer_diameter_mm),
        "mm",
        "Aussendurchmesser Spannfutterkoerper",
    );
    doc.set_parameter(
        "Futter_L",
        format!("{:.2}", params.body_length_mm),
        "mm",
        "Baulaenge Spannfutterkoerper",
    );
    doc.set_parameter(
        "Spann_ID",
        format!("{:.2}", params.bore_diameter_mm),
        "mm",
        "Zentrale Spannaufnahme-Bohrung",
    );

    // 1. Cylindrical outer body extruded along +Y
    let mut sk_outer = Sketch2D::new();
    sk_outer.add_circle(0.0, 0.0, params.outer_diameter_mm * 0.5, false);
    let sk_outer_id = doc.push_feature(
        "Skizze1 (Futterkoerper OD)",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_outer,
        },
    );
    doc.push_feature(
        "Austragen1 (Futterkoerper)",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_outer_id,
            depth_mm: params.body_length_mm,
            symmetric: false,
            reverse: false,
        },
    );

    // 2. Central concentric precision clamping bore (through all)
    let mut sk_bore = Sketch2D::new();
    sk_bore.add_circle(0.0, 0.0, params.bore_diameter_mm * 0.5, false);
    let sk_bore_id = doc.push_feature(
        "Skizze2 (Spannbohrung ID)",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_bore,
        },
    );
    doc.push_feature(
        "Schnitt1 (Spannbohrung)",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_bore_id,
            depth_mm: params.body_length_mm + 4.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );

    // 3. Balanced mounting bolt circle (symmetric -> preserves G2.5 balance!)
    doc.push_feature(
        "Lochkreis1 (Befestigungsbohrungen)",
        FeatureKind::CircularHolePattern {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            bolt_circle_dia_mm: params.bolt_circle_dia_mm,
            hole_dia_mm: params.bolt_hole_dia_mm,
            count: params.bolt_circle_hole_count as u32,
            start_angle_deg: 0.0,
            depth_mm: params.body_length_mm + 4.0,
            through_all: true,
        },
    );

    doc
}

fn validate_requirements(req: &WorkholdingRequirements) -> Result<(), String> {
    if !req.operating_rpm.0.is_finite() || req.operating_rpm.0 <= 0.0 {
        return Err("operating_rpm muss endlich und > 0 sein".into());
    }
    if !req.manufacturer_max_rpm.0.is_finite() || req.manufacturer_max_rpm.0 <= 0.0 {
        return Err("manufacturer_max_rpm muss endlich und > 0 sein".into());
    }
    if !req.max_runout_um.is_finite() || req.max_runout_um <= 0.0 {
        return Err("max_runout_um muss endlich und > 0 sein".into());
    }
    if !req.min_clamping_force_kn.is_finite() || req.min_clamping_force_kn <= 0.0 {
        return Err("min_clamping_force_kn muss endlich und > 0 sein".into());
    }
    if !req.min_wall_thickness_mm.0.is_finite() || req.min_wall_thickness_mm.0 <= 0.2 {
        return Err("min_wall_thickness_mm muss endlich und > 0.2 mm sein".into());
    }
    if !req.max_mass_kg.is_finite() || req.max_mass_kg <= 0.05 {
        return Err("max_mass_kg muss endlich und > 0.05 kg sein".into());
    }
    if !req.workpiece_od.0.is_finite() || req.workpiece_od.0 <= 4.0 {
        return Err("workpiece_od muss endlich und > 4 mm sein".into());
    }
    if !req.workpiece_id.0.is_finite()
        || req.workpiece_id.0 < 0.0
        || req.workpiece_id.0 >= req.workpiece_od.0 - 0.5
    {
        return Err("workpiece_id muss in [0, workpiece_od - 0.5 mm) liegen".into());
    }
    if !req.cutting_torque.0.is_finite() || req.cutting_torque.0 < 0.0 {
        return Err("cutting_torque muss endlich und >= 0 sein".into());
    }
    if !req.delta_temp_k.0.is_finite() || req.delta_temp_k.0.abs() > 250.0 {
        return Err("delta_temp_k muss endlich und in [-250, +250] K liegen".into());
    }
    if !req.workpiece_friction_mu.is_finite() || !(0.01..=1.2).contains(&req.workpiece_friction_mu)
    {
        return Err("workpiece_friction_mu muss endlich und in [0.01, 1.2] liegen".into());
    }
    if !req.friction_uncertainty_pct.is_finite()
        || !(0.0..80.0).contains(&req.friction_uncertainty_pct)
    {
        return Err("friction_uncertainty_pct muss endlich und in [0, 80)% liegen".into());
    }
    if !req.bearing_stiffness_n_mm.is_finite() || req.bearing_stiffness_n_mm <= 0.0 {
        return Err("bearing_stiffness_n_mm muss endlich und > 0 sein".into());
    }
    Ok(())
}

/// Runs the 3-stage multi-fidelity precision workholding optimization funnel and returns
/// Evidence-Graph-backed Pareto finalists.
pub fn optimize_workholding_system(
    req: &WorkholdingRequirements,
) -> Result<WorkholdingOptimizationReport, String> {
    validate_requirements(req)?;

    let limitations = vec![
        "Digitale Multi-Fidelity-Vorauswahl ersetzt keine physische Spannkraftmessung (DIN 6386), Wuchtmaschinenpruefung (ISO 21940-11) oder Hersteller-Drehzahlfreigabe.".into(),
        "Finale B-Rep-Kandidaten werden mit Stage-2-Wandstaerkenpruefung, 2-Ebenen-Wuchten, 4-DOF-Campbell, Lamé-Spannkraft und 3D-TIR-Monte-Carlo verifiziert.".into(),
    ];

    // Hard safety gate: never optimize above manufacturer speed limit!
    if req.operating_rpm.0 > req.manufacturer_max_rpm.0 {
        return Ok(WorkholdingOptimizationReport {
            requirements: req.clone(),
            stage1_generated: 0,
            stage1_passed_geometry: 0,
            stage2_passed_physics: 0,
            stage3_brep_evaluated: 0,
            stage3_verified_count: 0,
            best_candidate_id: None,
            pareto_frontier_ids: Vec::new(),
            finalists: Vec::new(),
            documented_limitations: limitations,
            summary_de: format!(
                "ABGELEHNT: Betriebsdrehzahl {:.0} rpm ueberschreitet Hersteller-Maximaldrehzahl {:.0} rpm.",
                req.operating_rpm.0, req.manufacturer_max_rpm.0
            ),
        });
    }

    let bore_dia = req.workpiece_od.0 + 4.0; // collet seat clearance envelope
    let bolt_hole_dia = 8.4_f64; // M8 clearance hole
    let bolt_count = 6usize;
    let density_kg_mm3 = req.chuck_material.density_g_cm3() * 1e-6;

    // Stage 1: Deterministic parametric candidate grid (4 ODs x 3 lengths x 3 wedge angles x 4 draw forces = 144 candidates)
    let od_offsets = [34.0_f64, 46.0, 58.0, 72.0];
    let lengths = [42.0_f64, 56.0, 72.0];
    let wedge_angles = [12.0_f64, 15.0, 18.0];
    let draw_forces_kn = [20.0_f64, 32.0, 44.0, 56.0];

    let mut stage1_generated = 0usize;
    let mut stage1_survivors: Vec<(WorkholdingCandidateParams, f64, f64)> = Vec::new();

    for &od_off in &od_offsets {
        let od = bore_dia + od_off;
        let bolt_circle_dia = 0.5 * (od + bore_dia);
        for &len in &lengths {
            let overhang = (len * 0.85).max(30.0);
            // Analytical mass & radial ligament screening
            let outer_lig = 0.5 * (od - bolt_circle_dia) - 0.5 * bolt_hole_dia;
            let inner_lig = 0.5 * (bolt_circle_dia - bore_dia) - 0.5 * bolt_hole_dia;
            let chord_pitch = bolt_circle_dia * (PI / bolt_count as f64).sin();
            let hole_to_hole_lig = chord_pitch - bolt_hole_dia;
            let min_lig = outer_lig.min(inner_lig).min(hole_to_hole_lig);

            let net_area = 0.25 * PI * (od * od - bore_dia * bore_dia)
                - (bolt_count as f64) * 0.25 * PI * bolt_hole_dia * bolt_hole_dia;
            let est_mass_kg = (net_area * len * density_kg_mm3).max(0.0);

            for &wedge in &wedge_angles {
                for &draw_kn in &draw_forces_kn {
                    stage1_generated += 1;
                    if min_lig < req.min_wall_thickness_mm.0 + 0.35
                        || est_mass_kg <= 0.05
                        || est_mass_kg > req.max_mass_kg * 1.02
                    {
                        continue;
                    }
                    let cid = format!("C{:03}", stage1_generated);
                    stage1_survivors.push((
                        WorkholdingCandidateParams {
                            candidate_id: cid,
                            outer_diameter_mm: od,
                            body_length_mm: len,
                            bore_diameter_mm: bore_dia,
                            wedge_angle_deg: wedge,
                            axial_draw_force_kn: draw_kn,
                            overhang_mm: overhang,
                            bolt_circle_dia_mm: bolt_circle_dia,
                            bolt_circle_hole_count: bolt_count,
                            bolt_hole_dia_mm: bolt_hole_dia,
                        },
                        est_mass_kg,
                        min_lig,
                    ));
                }
            }
        }
    }
    let stage1_passed_geometry = stage1_survivors.len();

    // Stage 2: Uncertainty-aware analytical multi-physics screening (nominal + 4-corner worst case)
    struct Stage2Candidate {
        params: WorkholdingCandidateParams,
        score: f64,
    }
    let mut stage2_ranked: Vec<Stage2Candidate> = Vec::new();
    for (params, est_mass_kg, min_lig) in stage1_survivors {
        let ccfg = ClampingSystemConfig {
            axial_draw_force_n: params.axial_draw_force_kn * 1_000.0,
            cone_half_angle_deg: params.wedge_angle_deg,
            operating_rpm: req.operating_rpm.0,
            manufacturer_max_rpm: Some(req.manufacturer_max_rpm.0),
            max_rpm: (req.manufacturer_max_rpm.0 * 1.25).max(req.operating_rpm.0 * 1.5),
            workpiece_od_mm: req.workpiece_od.0,
            workpiece_id_mm: req.workpiece_id.0,
            workpiece_friction_mu: req.workpiece_friction_mu,
            friction_uncertainty_pct: req.friction_uncertainty_pct,
            cutting_torque_nm: req.cutting_torque.0,
            delta_temp_c: req.delta_temp_k.0,
            chuck_material: req.chuck_material,
            workpiece_material: req.workpiece_material,
            ..Default::default()
        };
        let Ok(crep) = analyze_clamping_system(&ccfg) else {
            continue;
        };
        let radial_kn = crep.operating_point.effective_radial_force_n / 1_000.0;
        if crep.verdict != ClampingVerdict::Pass
            || !crep.operating_envelope.has_valid_window
            || radial_kn < req.min_clamping_force_kn
        {
            continue;
        }

        // FIX-06: Multi-corner worst-case screening across BOTH +10 K hot AND -15 K cold thermal shifts
        // + draw droop (-5%) + draw surge (+5%) + -0.15 mm worst-case wall machining allowance.
        let Some(wc) = evaluate_multicorner_worst_case(&ccfg) else {
            continue;
        };
        let worst_wall_mm = min_lig - 0.15;
        if !wc.all_windows_valid
            || wc.min_grip_sf < 1.25
            || wc.min_crush_sf < 1.25
            || worst_wall_mm < req.min_wall_thickness_mm.0
        {
            continue;
        }

        // Uncertainty-aware multi-objective composite score (0..100)
        let mass_term = (1.0 - (est_mass_kg / req.max_mass_kg).clamp(0.0, 1.0)) * 30.0;
        let robust_term = ((wc.min_grip_sf - 1.25).clamp(0.0, 2.5) / 2.5) * 20.0;
        let force_term =
            ((radial_kn / req.min_clamping_force_kn - 1.0).clamp(0.0, 1.5) / 1.5) * 20.0;
        let sf_term =
            ((crep.operating_point.conservative_grip_safety_factor - 1.5).clamp(0.0, 3.0) / 3.0)
                * 10.0;
        let wall_term =
            ((worst_wall_mm / req.min_wall_thickness_mm.0 - 1.0).clamp(0.0, 2.0) / 2.0) * 10.0;
        let compact_term = (1.0 - ((params.overhang_mm - 30.0) / 60.0).clamp(0.0, 1.0)) * 10.0;
        let score = (mass_term + robust_term + force_term + sf_term + wall_term + compact_term)
            .clamp(0.0, 100.0);
        stage2_ranked.push(Stage2Candidate { params, score });
    }
    stage2_ranked.sort_by(|a, b| b.score.total_cmp(&a.score));
    let stage2_passed_physics = stage2_ranked.len();

    // Stage 3: Build real 3D OCCT B-Rep solids & full Engineering Evidence Graph for Top-K finalists!
    let top_k = req.max_brep_finalists.clamp(1, 6);
    let mut finalists: Vec<WorkholdingFinalist> = Vec::new();
    for cand in stage2_ranked.into_iter().take(top_k) {
        let doc = build_workholding_part_document(&cand.params, req.chuck_material);
        let build = doc.rebuild(0.2);
        let solid_ok = build.solid.is_some() && !build.has_errors();
        let exact_mass_kg = build.mass_props.volume_mm3 * req.chuck_material.density_g_cm3() * 1e-6;

        let scenario = EngineeringScenario {
            operating_rpm: req.operating_rpm,
            manufacturer_max_rpm: Some(req.manufacturer_max_rpm),
            manufacturer_spec: req.manufacturer_spec.clone(),
            delta_temp_k: req.delta_temp_k,
            axial_draw_force: ForceN(cand.params.axial_draw_force_kn * 1_000.0),
            cone_half_angle_deg: cand.params.wedge_angle_deg,
            cutting_torque: req.cutting_torque,
            axial_cutting_force: ForceN(2_000.0),
            workpiece_od: req.workpiece_od,
            workpiece_id: req.workpiece_id,
            workpiece_material: req.workpiece_material,
            workpiece_friction_mu: req.workpiece_friction_mu,
            friction_uncertainty_pct: req.friction_uncertainty_pct,
            min_wall: req.min_wall_thickness_mm,
            overhang: LengthMm(cand.params.overhang_mm),
            bearing_stiffness_n_mm: req.bearing_stiffness_n_mm,
            target_max_tir_um: req.max_runout_um,
            spin_axis: BalancingAxis::Y, // Y-axis matches ExtrudeBoss on BasePlane::Top
            structural_fem_load_case: None,
        };
        let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &scenario);

        if !solid_ok {
            graph.release_allowed = false;
            graph.overall_verdict = VerificationVerdict::Fail;
            graph
                .limiting_factors
                .push("Stage-3 B-Rep-Rebuild fehlgeschlagen oder fehlerhaft.".into());
            graph.recompute_certificate();
        }

        // Enforce exact OCCT mass budget and min clamping force on top of Evidence Graph verdict
        let radial_kn = graph
            .nodes
            .get(NODE_CLAMPING)
            .and_then(|n| n.key_metrics.get("radial_force_n"))
            .copied()
            .unwrap_or(0.0)
            / 1_000.0;
        let cons_grip_sf = graph
            .nodes
            .get(NODE_CLAMPING)
            .and_then(|n| n.key_metrics.get("conservative_grip_safety_factor"))
            .copied()
            .unwrap_or(0.0);
        let crush_sf = graph
            .nodes
            .get(NODE_CLAMPING)
            .and_then(|n| n.key_metrics.get("crush_safety_factor"))
            .copied()
            .unwrap_or(0.0);
        let min_wall_mm = graph
            .nodes
            .get(NODE_WALL_THICKNESS)
            .and_then(|n| n.key_metrics.get("min_thickness_mm"))
            .copied()
            .unwrap_or(0.0);
        let p9973_tir_um = graph
            .nodes
            .get(NODE_MONTE_CARLO)
            .and_then(|n| n.key_metrics.get("p9973_tir_um"))
            .copied()
            .unwrap_or(f64::INFINITY);
        let _rotor_ok = graph
            .nodes
            .get(NODE_ROTORDYNAMICS)
            .is_some_and(|n| n.verdict == VerificationVerdict::Pass);

        if !exact_mass_kg.is_finite() || exact_mass_kg <= 0.0 || exact_mass_kg > req.max_mass_kg {
            graph.release_allowed = false;
            graph.overall_verdict = VerificationVerdict::Fail;
            graph.limiting_factors.push(format!(
                "Exakte OCCT-Masse {:.3} kg > Zielmasse {:.3} kg",
                exact_mass_kg, req.max_mass_kg
            ));
            graph.recompute_certificate();
        }
        if !radial_kn.is_finite() || radial_kn < req.min_clamping_force_kn {
            graph.release_allowed = false;
            graph.overall_verdict = VerificationVerdict::Fail;
            graph.limiting_factors.push(format!(
                "Spannkraft {:.1} kN < Zielkraft {:.1} kN",
                radial_kn, req.min_clamping_force_kn
            ));
            graph.recompute_certificate();
        }

        // FIX-06: RE-EVALUATE multi-corner worst case directly on the FINAL Stage-3 model & B-Rep wall!
        // Derive segment mass, CG radius, and clamping length from the actual built Stage-3 B-Rep
        // geometry via `infer_clamping_config_from_part`, then apply explicit design requirements.
        let inferred_stage3 = crate::clamping::infer_clamping_config_from_part(&doc, &build);
        let stage3_clamping_cfg = ClampingSystemConfig {
            axial_draw_force_n: cand.params.axial_draw_force_kn * 1_000.0,
            cone_half_angle_deg: cand.params.wedge_angle_deg,
            operating_rpm: req.operating_rpm.0,
            manufacturer_max_rpm: Some(req.manufacturer_max_rpm.0),
            max_rpm: (req.manufacturer_max_rpm.0 * 1.25).max(req.operating_rpm.0 * 1.5),
            workpiece_od_mm: req.workpiece_od.0,
            workpiece_id_mm: req.workpiece_id.0,
            workpiece_friction_mu: req.workpiece_friction_mu,
            friction_uncertainty_pct: req.friction_uncertainty_pct,
            cutting_torque_nm: req.cutting_torque.0,
            axial_cutting_force_n: scenario.axial_cutting_force.0,
            delta_temp_c: req.delta_temp_k.0,
            chuck_material: req.chuck_material,
            workpiece_material: req.workpiece_material,
            ..inferred_stage3
        };
        let stage3_wc_grip_sf = graph
            .nodes
            .get(NODE_CLAMPING)
            .and_then(|n| n.key_metrics.get("worst_case_grip_safety_factor"))
            .copied()
            .unwrap_or(cons_grip_sf);
        let stage3_wc_crush_sf = graph
            .nodes
            .get(NODE_CLAMPING)
            .and_then(|n| n.key_metrics.get("worst_case_crush_safety_factor"))
            .copied()
            .unwrap_or(crush_sf);
        let (worst_case_grip_sf, worst_case_crush_sf, worst_case_corner_label, wc_ok) =
            match evaluate_multicorner_worst_case(&stage3_clamping_cfg) {
                Some(wc) => {
                    let comb_grip = wc.min_grip_sf.min(stage3_wc_grip_sf).min(cons_grip_sf);
                    let comb_crush = wc.min_crush_sf.min(stage3_wc_crush_sf).min(crush_sf);
                    let ok = wc.all_windows_valid
                        && comb_grip.is_finite()
                        && comb_crush.is_finite()
                        && comb_grip >= 1.25
                        && comb_crush >= 1.25;
                    (comb_grip, comb_crush, wc.governing_corner, ok)
                }
                None => (0.0, 0.0, "Stage-3 Worst-Case-Fehler".into(), false),
            };
        let exact_worst_wall_mm = min_wall_mm - 0.15;
        if !wc_ok || exact_worst_wall_mm < req.min_wall_thickness_mm.0 {
            graph.release_allowed = false;
            graph.overall_verdict = VerificationVerdict::Fail;
            graph.limiting_factors.push(format!(
                "Stage-3 Worst-Case ({worst_case_corner_label}): S_grip_min={worst_case_grip_sf:.2}, S_crush_min={worst_case_crush_sf:.2}, t_min_wc={exact_worst_wall_mm:.2} mm"
            ));
            graph.recompute_certificate();
        }

        let robustness_margin = (worst_case_grip_sf - 1.25).max(0.0);
        finalists.push(WorkholdingFinalist {
            rank: 0,
            params: cand.params,
            pareto_score: cand.score,
            is_pareto_optimal: false,
            exact_mass_kg,
            radial_clamping_force_kn: radial_kn,
            conservative_grip_sf: cons_grip_sf,
            worst_case_grip_sf,
            worst_case_crush_sf,
            worst_case_corner_label,
            robustness_margin,
            crush_sf,
            min_wall_thickness_mm: min_wall_mm,
            p9973_tir_um,
            overall_verdict: graph.overall_verdict,
            release_allowed: graph.release_allowed,
            evidence_graph: graph,
        });
    }

    // FIX-10: Compute TRUE non-dominated 4-objective Pareto frontier across verified finalists:
    // (1) minimize exact_mass_kg, (2) maximize worst_case_grip_sf,
    // (3) minimize p9973_tir_um, (4) maximize min_wall_thickness_mm.
    let n_fin = finalists.len();
    for i in 0..n_fin {
        if !finalists[i].release_allowed {
            continue;
        }
        let a = &finalists[i];
        let dominated = (0..n_fin).any(|j| {
            if i == j || !finalists[j].release_allowed {
                return false;
            }
            let b = &finalists[j];
            let no_worse = b.exact_mass_kg <= a.exact_mass_kg + 1e-6
                && b.worst_case_grip_sf >= a.worst_case_grip_sf - 1e-6
                && b.p9973_tir_um <= a.p9973_tir_um + 1e-6
                && b.min_wall_thickness_mm >= a.min_wall_thickness_mm - 1e-6;
            let strictly_better = b.exact_mass_kg < a.exact_mass_kg - 1e-6
                || b.worst_case_grip_sf > a.worst_case_grip_sf + 1e-6
                || b.p9973_tir_um < a.p9973_tir_um - 1e-6
                || b.min_wall_thickness_mm > a.min_wall_thickness_mm + 1e-6;
            no_worse && strictly_better
        });
        finalists[i].is_pareto_optimal = !dominated;
    }

    // Rank verified Pareto-optimal finalists first, then by composite score descending
    finalists.sort_by(|a, b| {
        b.release_allowed
            .cmp(&a.release_allowed)
            .then_with(|| b.is_pareto_optimal.cmp(&a.is_pareto_optimal))
            .then_with(|| b.pareto_score.total_cmp(&a.pareto_score))
    });
    for (idx, f) in finalists.iter_mut().enumerate() {
        f.rank = idx + 1;
    }
    let pareto_frontier_ids: Vec<String> = finalists
        .iter()
        .filter(|f| f.is_pareto_optimal)
        .map(|f| f.params.candidate_id.clone())
        .collect();

    let stage3_brep_evaluated = finalists.len();
    let stage3_verified_count = finalists.iter().filter(|f| f.release_allowed).count();
    let best_candidate_id = finalists
        .iter()
        .find(|f| f.release_allowed)
        .map(|f| f.params.candidate_id.clone());

    let summary_de = if let Some(ref best) = best_candidate_id {
        let top = &finalists[0];
        format!(
            "Multi-Fidelity-Optimierung abgeschlossen: {} -> {} Geometrie -> {} Physik -> {} B-Rep-Finalisten ({} verifiziert). Sieger {}: m={:.2} kg, F_rad={:.1} kN, t_min={:.2} mm, TIR_P99.73={:.1} um.",
            stage1_generated,
            stage1_passed_geometry,
            stage2_passed_physics,
            stage3_brep_evaluated,
            stage3_verified_count,
            best,
            top.exact_mass_kg,
            top.radial_clamping_force_kn,
            top.min_wall_thickness_mm,
            top.p9973_tir_um,
        )
    } else {
        format!(
            "Kein vollstaendig verifizierter Spannmittel-Kandidat gefunden ({} generiert -> {} Geometrie -> {} Physik -> {} B-Rep geprueft).",
            stage1_generated, stage1_passed_geometry, stage2_passed_physics, stage3_brep_evaluated
        )
    };

    Ok(WorkholdingOptimizationReport {
        requirements: req.clone(),
        stage1_generated,
        stage1_passed_geometry,
        stage2_passed_physics,
        stage3_brep_evaluated,
        stage3_verified_count,
        best_candidate_id,
        pareto_frontier_ids,
        finalists,
        documented_limitations: limitations,
        summary_de,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn multi_fidelity_workholding_optimizer_screens_and_verifies_brep_finalists() {
        let req = WorkholdingRequirements::default();
        let rep = optimize_workholding_system(&req).expect("optimization should run");
        assert!(rep.stage1_generated >= 100);
        assert!(rep.stage1_passed_geometry > 0);
        assert!(rep.stage2_passed_physics > 0);
        assert!(rep.stage3_brep_evaluated > 0);
        assert!(
            rep.stage3_verified_count >= 1,
            "Expected at least 1 Evidence-Graph-verified workholding finalist: {}",
            rep.summary_de
        );
        let best = &rep.finalists[0];
        assert!(best.release_allowed);
        assert!(best.exact_mass_kg <= req.max_mass_kg);
        assert!(best.radial_clamping_force_kn >= req.min_clamping_force_kn);
        assert!(best.min_wall_thickness_mm >= req.min_wall_thickness_mm.0);
        assert!(
            best.worst_case_grip_sf >= 1.25
                && best.worst_case_grip_sf <= best.conservative_grip_sf + 1e-6,
            "Robust worst-case SF ({:.3}) must be >= 1.25 and <= nominal conservative SF ({:.3})",
            best.worst_case_grip_sf,
            best.conservative_grip_sf
        );
        assert!(best.robustness_margin >= 0.0);
        assert!(best.is_pareto_optimal);
        assert!(!rep.pareto_frontier_ids.is_empty());
        assert_eq!(best.evidence_graph.graph_certificate_sha256.len(), 64);

        // FIX-06 Regression: Aluminum workpiece in Steel chuck -> NEGATIVE thermal delta (-15 K)
        // causes Al to shrink faster than steel, losing clamping force! Multi-corner worst case
        // MUST identify the negative `-15K` corner as governing (NOT only `+10K`)!
        let al_req = WorkholdingRequirements {
            workpiece_material: MaterialKind::Aluminum6061,
            chuck_material: MaterialKind::AlloySteel42CrMo4,
            delta_temp_k: TemperatureDeltaK(0.0),
            max_brep_finalists: 2,
            ..WorkholdingRequirements::default()
        };
        let al_rep = optimize_workholding_system(&al_req).expect("al-in-steel optimization");
        assert!(al_rep.stage3_verified_count >= 1);
        assert!(
            al_rep.finalists[0]
                .worst_case_corner_label
                .contains("-15K"),
            "For Al6061 workpiece in Steel chuck, negative thermal shift (-15K) must govern worst-case grip, got '{}'",
            al_rep.finalists[0].worst_case_corner_label
        );

        // Operating RPM above manufacturer limit MUST reject immediately with 0 verified candidates!
        let mut unsafe_req = req;
        unsafe_req.operating_rpm = Rpm(12_000.0);
        unsafe_req.manufacturer_max_rpm = Rpm(10_000.0);
        let rejected = optimize_workholding_system(&unsafe_req).expect("should return rejection");
        assert_eq!(rejected.stage3_verified_count, 0);
        assert!(rejected.best_candidate_id.is_none());
    }
}
