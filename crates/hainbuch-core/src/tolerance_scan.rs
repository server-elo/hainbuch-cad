//! Auto-defeaturing for simulation, 360° elastic vs. rigid assembly tolerance sensitivity
//! ("Angst-Toleranzen" scanner), and CalculiX (`.inp`) nonlinear contact/pretension exporter.
//!
//! Designed for precision rotating clamping systems (e.g. Hainbuch TOPlus / Spanntop chucks)
//! where 30–50 kN axial draw forces create substantial elastic averaging across 360° clamping
//! segments while static overconstraint ("Doppelpassung"), cone angle mismatch, and bolted-joint
//! lift-off ("Klaffen") govern real workpiece runout (`TIR`) and wear.

use crate::assembly::{AssemblyBuildOutput, AssemblyDocument, ComponentSource};
use crate::{CoreError, FeatureKind, PartDocument};
use hainbuch_kernel::{BrepSolid, MassProperties, SurfaceKind};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::fmt::Write as FmtWrite;
use std::path::Path;

// ============================================================================
// 1. Auto-Defeaturing for Simulation
// ============================================================================

/// Configuration controlling automatic non-functional feature suppression prior to FEM/CalculiX meshing.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DefeatureConfig {
    pub suppress_engravings: bool,
    pub suppress_threads: bool,
    pub suppress_knurls: bool,
    /// Suppress exterior cosmetic chamfers/fillets up to this size (mm) unless matched by
    /// `keep_functional_keywords`.
    pub max_chamfer_fillet_mm: f64,
    /// Case-insensitive feature-name substrings that protect functional geometry from defeaturing.
    pub keep_functional_keywords: Vec<String>,
}

impl Default for DefeatureConfig {
    fn default() -> Self {
        Self {
            suppress_engravings: true,
            suppress_threads: true,
            suppress_knurls: true,
            max_chamfer_fillet_mm: 1.5,
            keep_functional_keywords: vec![
                "kegel".into(),
                "cone".into(),
                "anschlag".into(),
                "stop".into(),
                "sitz".into(),
                "pass".into(),
                "fuehr".into(),
                "guide".into(),
                "spann".into(),
                "clamp".into(),
            ],
        }
    }
}

/// Summary report returned by [`defeature_for_simulation`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DefeatureReport {
    pub suppressed_feature_ids: Vec<u32>,
    pub suppressed_names: Vec<String>,
    pub original_feature_count: usize,
    pub active_feature_count: usize,
    pub preserved_functional_features: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub triangle_count_before: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub triangle_count_after: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub triangle_reduction_pct: Option<f64>,
}

/// Clones `doc` and suppresses cosmetic / high-triangle-cost non-functional features
/// (`TextEngrave`, `Thread`, 3D helical threads on `HoleWizard`, `Knurl`, and small chamfers/fillets
/// `<= cfg.max_chamfer_fillet_mm`) while preserving every feature matching `keep_functional_keywords`.
pub fn defeature_for_simulation(
    doc: &PartDocument,
    cfg: &DefeatureConfig,
    measure_mesh_reduction: bool,
) -> (PartDocument, DefeatureReport) {
    let triangle_count_before = if measure_mesh_reduction {
        let out = doc.rebuild(0.3);
        Some(out.mesh.indices.len() / 3)
    } else {
        None
    };

    let mut defeatured = doc.clone();
    let original_feature_count = defeatured.features.len();
    let mut suppressed_feature_ids: Vec<u32> = Vec::new();
    let mut suppressed_names: Vec<String> = Vec::new();
    let mut preserved_functional_features = 0usize;

    let max_cf = if cfg.max_chamfer_fillet_mm.is_finite() && cfg.max_chamfer_fillet_mm >= 0.0 {
        cfg.max_chamfer_fillet_mm
    } else {
        1.5
    };

    for feat in &mut defeatured.features {
        if feat.suppressed {
            continue;
        }
        let functional = is_functional_feature_name(&feat.name, &cfg.keep_functional_keywords);

        match &mut feat.kind {
            FeatureKind::TextEngrave { .. } if cfg.suppress_engravings => {
                if functional {
                    preserved_functional_features += 1;
                } else {
                    feat.suppressed = true;
                    suppressed_feature_ids.push(feat.id);
                    suppressed_names.push(feat.name.clone());
                }
            }
            FeatureKind::Thread { .. } if cfg.suppress_threads => {
                if functional {
                    preserved_functional_features += 1;
                } else {
                    feat.suppressed = true;
                    suppressed_feature_ids.push(feat.id);
                    suppressed_names.push(feat.name.clone());
                }
            }
            FeatureKind::HoleWizard {
                modeled_thread_3d, ..
            } if cfg.suppress_threads && *modeled_thread_3d => {
                // Keep core hole geometry intact for accurate stiffness; only strip 3D helical tooth cut.
                *modeled_thread_3d = false;
                suppressed_feature_ids.push(feat.id);
                suppressed_names.push(format!("{} (3D-Gewinde vereinfacht)", feat.name));
                if functional {
                    preserved_functional_features += 1;
                }
            }
            FeatureKind::Knurl { .. } if cfg.suppress_knurls => {
                if functional {
                    preserved_functional_features += 1;
                } else {
                    feat.suppressed = true;
                    suppressed_feature_ids.push(feat.id);
                    suppressed_names.push(feat.name.clone());
                }
            }
            FeatureKind::Fillet {
                radius_mm,
                radius_end_mm,
                ..
            } => {
                let eff_r = radius_end_mm
                    .map(|r2| radius_mm.max(r2))
                    .unwrap_or(*radius_mm);
                if eff_r <= max_cf + 1e-9 {
                    if functional {
                        preserved_functional_features += 1;
                    } else {
                        feat.suppressed = true;
                        suppressed_feature_ids.push(feat.id);
                        suppressed_names.push(feat.name.clone());
                    }
                } else if functional {
                    preserved_functional_features += 1;
                }
            }
            FeatureKind::Chamfer { distance_mm, .. } => {
                if *distance_mm <= max_cf + 1e-9 {
                    if functional {
                        preserved_functional_features += 1;
                    } else {
                        feat.suppressed = true;
                        suppressed_feature_ids.push(feat.id);
                        suppressed_names.push(feat.name.clone());
                    }
                } else if functional {
                    preserved_functional_features += 1;
                }
            }
            FeatureKind::AsymmetricChamfer {
                dist1_mm, dist2_mm, ..
            } => {
                if dist1_mm.max(*dist2_mm) <= max_cf + 1e-9 {
                    if functional {
                        preserved_functional_features += 1;
                    } else {
                        feat.suppressed = true;
                        suppressed_feature_ids.push(feat.id);
                        suppressed_names.push(feat.name.clone());
                    }
                } else if functional {
                    preserved_functional_features += 1;
                }
            }
            _ => {
                if functional {
                    preserved_functional_features += 1;
                }
            }
        }
    }

    let active_feature_count = defeatured.features.iter().filter(|f| !f.suppressed).count();

    let (triangle_count_after, triangle_reduction_pct) = if measure_mesh_reduction {
        let out_after = defeatured.rebuild(0.3);
        let after = out_after.mesh.indices.len() / 3;
        let pct = triangle_count_before.map(|before| {
            if before > 0 {
                ((before as f64 - after as f64) / (before as f64)) * 100.0
            } else {
                0.0
            }
        });
        (Some(after), pct)
    } else {
        (None, None)
    };

    let report = DefeatureReport {
        suppressed_feature_ids,
        suppressed_names,
        original_feature_count,
        active_feature_count,
        preserved_functional_features,
        triangle_count_before,
        triangle_count_after,
        triangle_reduction_pct,
    };
    (defeatured, report)
}

fn is_functional_feature_name(name: &str, keywords: &[String]) -> bool {
    let lower = name.to_ascii_lowercase();
    keywords.iter().any(|kw| {
        let k = kw.trim().to_ascii_lowercase();
        !k.is_empty() && lower.contains(&k)
    })
}

// ============================================================================
// 2. 360° Elastic vs. Rigid Assembly Tolerance Sensitivity & "Angst-Toleranzen"
// ============================================================================

/// Engineering functional category of a clamping-chuck manufacturing tolerance.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ToleranceCategory {
    /// Clamping cone taper angle pairing mismatch (`arcmin`).
    ConeAnglePairing,
    /// Axial endstop / spindle mounting face flatness (`µm`).
    EndstopFlatness,
    /// Rear draw-piston / draw-tube radial guide clearance (`µm`, diametral).
    PistonGuideClearance,
    /// Segment / jaw radial wall-thickness dispersion around 360° (`µm`).
    SegmentWallThickness,
    /// Vulcanized elastomer slot width variation between segments (`mm`).
    ElastomerSlotWidth,
    /// Non-functional relief pockets, undercuts, and rear lightening cutouts (`mm`).
    NonFunctionalPocket,
}

/// 1D bolted flange joint preload specification (VDI 2230).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoltPreloadSpec {
    pub name: String,
    pub bolt_count: usize,
    pub bolt_size_label: String,
    pub bolt_circle_dia_mm: f64,
    pub preload_per_bolt_n: f64,
    pub bolt_stiffness_n_per_mm: f64,
    pub flange_stiffness_n_per_mm: f64,
}

impl Default for BoltPreloadSpec {
    fn default() -> Self {
        Self {
            name: "Spindelflansch DIN 912 M10 12.9".into(),
            bolt_count: 6,
            bolt_size_label: "M10 12.9".into(),
            bolt_circle_dia_mm: 112.0,
            preload_per_bolt_n: 32_000.0,
            bolt_stiffness_n_per_mm: 450_000.0,
            flange_stiffness_n_per_mm: 1_800_000.0,
        }
    }
}

/// Operating load case and mechanical stiffness parameters for 360° assembly tolerance scanning.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScanLoadCase {
    pub axial_draw_force_n: f64,
    pub spindle_rpm: f64,
    pub cone_half_angle_deg: f64,
    pub cone_friction_mu: f64,
    pub segment_count: usize,
    pub segment_mass_kg: f64,
    pub segment_cg_radius_mm: f64,
    pub cone_contact_length_mm: f64,
    pub workpiece_dia_mm: f64,
    pub radial_cutting_force_n: f64,
    pub axial_cutting_force_n: f64,
    pub cutting_overhang_mm: f64,
    pub segment_radial_stiffness_n_per_mm: f64,
    pub elastomer_stiffness_n_per_mm: f64,
    pub target_max_runout_um: f64,
    pub max_allowed_gap_um: f64,
    pub bolts: Vec<BoltPreloadSpec>,
}

impl Default for ScanLoadCase {
    fn default() -> Self {
        Self {
            axial_draw_force_n: 40_000.0,
            spindle_rpm: 6_000.0,
            cone_half_angle_deg: 6.8428,
            cone_friction_mu: 0.12,
            segment_count: 3,
            segment_mass_kg: 0.22,
            segment_cg_radius_mm: 36.0,
            cone_contact_length_mm: 42.0,
            workpiece_dia_mm: 40.0,
            radial_cutting_force_n: 2_500.0,
            axial_cutting_force_n: 1_200.0,
            cutting_overhang_mm: 65.0,
            segment_radial_stiffness_n_per_mm: 240_000.0,
            elastomer_stiffness_n_per_mm: 1_200.0,
            target_max_runout_um: 10.0,
            max_allowed_gap_um: 5.0,
            bolts: vec![BoltPreloadSpec::default()],
        }
    }
}

/// Candidate manufacturing tolerance evaluated by the "Angst-Toleranzen" scanner.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToleranceParameterSpec {
    pub name: String,
    pub category: ToleranceCategory,
    pub unit: String,
    pub current_tol: f64,
    pub candidate_wider_tol: f64,
    pub current_machining_process: String,
    pub candidate_machining_process: String,
    pub estimated_cost_saving_pct: f64,
}

/// Actionable engineering traffic-light classification for a tolerance widening candidate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum TrafficLight {
    /// Safe "Angst-Toleranz": elastic averaging absorbs the wider band with negligible TIR impact.
    GreenLoosen,
    /// Directional tolerance control recommended (e.g. nose-heavy cone contact or concave endstop).
    YellowControlDirection,
    /// Critical functional tolerance: keep tight to preserve runout and cone bearing contact.
    RedKeepTight,
    /// Static overconstraint ("Doppelpassung"): widening actually IMPROVES workpiece runout!
    RedOverconstrained,
}

/// Sensitivity evaluation result for a single tolerance parameter.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToleranceSensitivityItem {
    pub name: String,
    pub category: ToleranceCategory,
    pub unit: String,
    pub current_tol: f64,
    pub candidate_wider_tol: f64,
    pub traffic_light: TrafficLight,
    pub baseline_elastic_p99_runout_um: f64,
    pub widened_elastic_p99_runout_um: f64,
    pub delta_runout_um: f64,
    pub widened_cone_bearing_pct: f64,
    pub widened_wear_work_mj: f64,
    pub overconstrained_relief_um: f64,
    pub estimated_cost_saving_pct: f64,
    pub recommendation_de: String,
    pub engineering_reason_de: String,
}

/// Complete 360° elastic vs. rigid assembly tolerance sensitivity report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToleranceScanReport {
    pub assembly_name: String,
    pub sample_count: usize,
    pub effective_radial_clamping_force_n: f64,
    pub centrifugal_loss_n: f64,
    pub rigid_worst_case_runout_um: f64,
    pub elastic_mean_runout_um: f64,
    pub elastic_p99_runout_um: f64,
    pub elastic_averaging_gain_pct: f64,
    pub cone_contact_bearing_pct: f64,
    pub cone_edge_loading_risk: bool,
    pub cone_wear_work_mj_per_cycle: f64,
    pub bolt_lift_off_safety_factor: f64,
    pub max_joint_gap_opening_um: f64,
    pub chip_coolant_ingress_risk: bool,
    pub overconstraint_detected: bool,
    pub overconstraint_relief_um: f64,
    pub total_safe_cost_saving_pct: f64,
    pub items: Vec<ToleranceSensitivityItem>,
}

/// Returns the 6 industrial clamping-chuck tolerance parameters audited by the Angst-Toleranzen scanner.
pub fn default_chuck_tolerance_specs() -> Vec<ToleranceParameterSpec> {
    vec![
        ToleranceParameterSpec {
            name: "Kegelwinkel-Paarung (Spannkegel)".into(),
            category: ToleranceCategory::ConeAnglePairing,
            unit: "arcmin".into(),
            current_tol: 1.0,
            candidate_wider_tol: 4.0,
            current_machining_process: "CNC-Kegelschleifen (±1')".into(),
            candidate_machining_process: "Hartdrehen (±4')".into(),
            estimated_cost_saving_pct: 14.0,
        },
        ToleranceParameterSpec {
            name: "Plananschlag / Spindel-Auflage".into(),
            category: ToleranceCategory::EndstopFlatness,
            unit: "µm".into(),
            current_tol: 5.0,
            candidate_wider_tol: 25.0,
            current_machining_process: "Feinschleifen / Läppen (5 µm)".into(),
            candidate_machining_process: "Schlichtdrehen (25 µm)".into(),
            estimated_cost_saving_pct: 9.0,
        },
        ToleranceParameterSpec {
            name: "Führungsspiel Zugkolben (Hinterführung)".into(),
            category: ToleranceCategory::PistonGuideClearance,
            unit: "µm".into(),
            current_tol: 8.0,
            candidate_wider_tol: 45.0,
            current_machining_process: "Koordinatenschleifen H6/g5 (8 µm)".into(),
            candidate_machining_process: "CNC-Drehen H8/f7 schwimmend (45 µm)".into(),
            estimated_cost_saving_pct: 16.0,
        },
        ToleranceParameterSpec {
            name: "360°-Segment-Wanddickenstreuung".into(),
            category: ToleranceCategory::SegmentWallThickness,
            unit: "µm".into(),
            current_tol: 5.0,
            candidate_wider_tol: 12.0,
            current_machining_process: "Paarungsschleifen (±5 µm)".into(),
            candidate_machining_process: "Einzel-CNC-Schleifen (±12 µm)".into(),
            estimated_cost_saving_pct: 11.0,
        },
        ToleranceParameterSpec {
            name: "Schlitzbreite / Elastomer-Steg".into(),
            category: ToleranceCategory::ElastomerSlotWidth,
            unit: "mm".into(),
            current_tol: 0.05,
            candidate_wider_tol: 0.30,
            current_machining_process: "Drahterodieren / Feinfräsen (±0,05 mm)".into(),
            candidate_machining_process: "Standard-Fräsen ISO 2768-m (±0,30 mm)".into(),
            estimated_cost_saving_pct: 12.0,
        },
        ToleranceParameterSpec {
            name: "Freistiche / Rückseiten-Taschen".into(),
            category: ToleranceCategory::NonFunctionalPocket,
            unit: "mm".into(),
            current_tol: 0.05,
            candidate_wider_tol: 0.50,
            current_machining_process: "Schlichtfräsen (±0,05 mm)".into(),
            candidate_machining_process: "Schruppen ISO 2768-c (±0,50 mm)".into(),
            estimated_cost_saving_pct: 15.0,
        },
    ]
}

/// Derives realistic `ScanLoadCase` geometry parameters (jaw/segment mass, CG radius, workpiece bore,
/// cone length, bolt ring diameter & count) from an `AssemblyDocument` and optional rebuilt output.
pub fn infer_scan_params_from_assembly(
    asm: &AssemblyDocument,
    build: Option<&AssemblyBuildOutput>,
) -> (ScanLoadCase, Vec<ToleranceParameterSpec>) {
    let mut lc = ScanLoadCase::default();
    let specs = default_chuck_tolerance_specs();

    // 1. Inspect parametric feature trees inside embedded components for bolt circles & bores
    let mut best_bolt_circle: Option<(usize, f64, f64)> = None;
    for comp in &asm.components {
        if comp.suppressed {
            continue;
        }
        if let ComponentSource::EmbeddedPart(part) = &comp.source {
            for feat in &part.features {
                if feat.suppressed {
                    continue;
                }
                if let FeatureKind::CircularHolePattern {
                    bolt_circle_dia_mm,
                    hole_dia_mm,
                    count,
                    ..
                } = &feat.kind
                {
                    if *count >= 3 && *bolt_circle_dia_mm > 20.0 {
                        let replace = best_bolt_circle
                            .is_none_or(|(_, prev_bcd, _)| *bolt_circle_dia_mm > prev_bcd);
                        if replace {
                            best_bolt_circle =
                                Some((*count as usize, *bolt_circle_dia_mm, *hole_dia_mm));
                        }
                    }
                }
            }
        }
    }

    if let Some((count, bcd, hole_d)) = best_bolt_circle {
        let bolt_label = if hole_d <= 7.0 {
            "M6 12.9"
        } else if hole_d <= 9.5 {
            "M8 12.9"
        } else if hole_d <= 11.5 {
            "M10 12.9"
        } else {
            "M12 12.9"
        };
        let preload_n = if hole_d <= 7.0 {
            11_000.0
        } else if hole_d <= 9.5 {
            21_000.0
        } else if hole_d <= 11.5 {
            32_000.0
        } else {
            47_000.0
        };
        if let Some(b0) = lc.bolts.first_mut() {
            b0.bolt_count = count;
            b0.bolt_circle_dia_mm = bcd;
            b0.bolt_size_label = bolt_label.into();
            b0.preload_per_bolt_n = preload_n;
        }
    }

    // 2. Refine from actual rebuilt 3D B-Rep geometry & mass properties when provided
    if let Some(out) = build {
        let mut max_outer_r = 0.0_f64;
        let mut inferred_bore_dia: Option<f64> = None;
        let mut inferred_cone_len: Option<f64> = None;
        let mut jaw_mass_grams: f64 = 0.0;
        let mut jaw_comp_count: usize = 0;

        for comp in &out.components {
            let name_l = comp.name.to_ascii_lowercase();
            let is_jaw = name_l.contains("spannkopf")
                || name_l.contains("backe")
                || name_l.contains("jaw")
                || name_l.contains("segment")
                || name_l.contains("collet")
                || name_l.contains("topg");

            if is_jaw && comp.mass_grams > 1.0 {
                jaw_mass_grams += comp.mass_grams;
                jaw_comp_count += 1;
            }

            for face in &comp.mesh.faces {
                if face.is_cylindrical || face.surface_type == SurfaceKind::Cylinder {
                    if !face.is_internal && face.radius_mm > max_outer_r {
                        max_outer_r = face.radius_mm;
                    }
                    if is_jaw
                        && face.is_internal
                        && face.radius_mm >= 3.0
                        && face.radius_mm <= 100.0
                    {
                        let d = 2.0 * face.radius_mm;
                        // Prefer central bore near axis (small axis_origin radial offset)
                        let r_off =
                            f64::from(face.axis_origin[0]).hypot(f64::from(face.axis_origin[2]));
                        if r_off < 2.0 {
                            inferred_bore_dia =
                                Some(inferred_bore_dia.map_or(d, |prev| prev.max(d)));
                        }
                    }
                } else if face.surface_type == SurfaceKind::Cone {
                    let h = f64::from((face.bbox_max[1] - face.bbox_min[1]).abs());
                    if h > 8.0 && h < 200.0 {
                        inferred_cone_len = Some(inferred_cone_len.map_or(h, |prev| prev.max(h)));
                    }
                }
            }
        }

        if jaw_mass_grams > 10.0 {
            if jaw_comp_count >= 3 {
                lc.segment_count = jaw_comp_count.min(6);
                lc.segment_mass_kg =
                    (jaw_mass_grams / (jaw_comp_count as f64) * 1e-3).clamp(0.05, 5.0);
            } else {
                // Single vulcanized clamping head (e.g. Hainbuch Spannkopf) split into segments
                lc.segment_mass_kg =
                    (jaw_mass_grams / (lc.segment_count.max(3) as f64) * 1e-3).clamp(0.05, 5.0);
            }
        } else if out.total_mass_grams > 100.0 {
            // Estimate movable segment mass as ~12% of total chuck assembly mass
            lc.segment_mass_kg = (out.total_mass_grams * 0.12 / (lc.segment_count.max(3) as f64)
                * 1e-3)
                .clamp(0.08, 3.0);
        }

        if let Some(bd) = inferred_bore_dia {
            lc.workpiece_dia_mm = bd.clamp(6.0, 200.0);
        }
        if max_outer_r > 15.0 {
            let r_wp = lc.workpiece_dia_mm * 0.5;
            lc.segment_cg_radius_mm = (0.5 * (r_wp + max_outer_r * 0.72)).clamp(12.0, 150.0);
            if best_bolt_circle.is_none() {
                if let Some(b0) = lc.bolts.first_mut() {
                    b0.bolt_circle_dia_mm = (max_outer_r * 1.45).clamp(40.0, 400.0);
                }
            }
        }
        if let Some(cl) = inferred_cone_len {
            lc.cone_contact_length_mm = cl.clamp(12.0, 120.0);
        }
    }

    (lc, specs)
}

/// Runs a deterministic Halton quasi-Monte-Carlo 360° elastic vs. rigid tolerance sensitivity scan,
/// evaluating elastic averaging under draw force, cone bearing & wear work, bolted-joint lift-off
/// (`Klaffen`), and static overconstraint ("Doppelpassung") relief for every tolerance parameter.
pub fn run_assembly_tolerance_scan(
    assembly_name: &str,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
) -> ToleranceScanReport {
    let n_samples = sample_count.clamp(32, 512);
    let active_specs: Vec<ToleranceParameterSpec> = if specs.is_empty() {
        default_chuck_tolerance_specs()
    } else {
        specs.to_vec()
    };

    // 1. Wedge clamping force & centrifugal loss
    let alpha_rad = load_case.cone_half_angle_deg.clamp(1.0, 45.0).to_radians();
    let rho_f_rad = load_case.cone_friction_mu.clamp(0.0, 0.6).atan();
    let f_rad_nom = load_case.axial_draw_force_n.max(0.0) / (alpha_rad + rho_f_rad).tan();
    let omega = 2.0 * PI * load_case.spindle_rpm.max(0.0) / 60.0;
    let n_seg = load_case.segment_count.max(3);
    let centrifugal_loss_n = (n_seg as f64)
        * load_case.segment_mass_kg.max(0.0)
        * (load_case.segment_cg_radius_mm.max(0.0) * 1e-3)
        * omega
        * omega;
    let effective_radial_clamping_force_n = (f_rad_nom - centrifugal_loss_n).max(0.0);

    // 2. Bolted joint 1D VDI 2230 pre-tension & gap opening ("Klaffen")
    let (bolt_lift_off_safety_factor, max_joint_gap_opening_um) =
        evaluate_bolted_joint_gap(load_case);
    let chip_coolant_ingress_risk =
        max_joint_gap_opening_um > load_case.max_allowed_gap_um.max(0.0);

    // 3. Baseline rigid worst-case & 360° elastic quasi-Monte-Carlo simulation
    let base_params = extract_tol_params(&active_specs);
    let rigid_worst_case_runout_um = compute_rigid_worst_case_runout_um(load_case, &base_params);
    let base_sim = simulate_360_elastic_ensemble(
        load_case,
        &base_params,
        effective_radial_clamping_force_n,
        n_samples,
    );

    let elastic_averaging_gain_pct = if rigid_worst_case_runout_um > 1e-6 {
        ((rigid_worst_case_runout_um - base_sim.p99_runout_um) / rigid_worst_case_runout_um * 100.0)
            .clamp(0.0, 99.9)
    } else {
        0.0
    };

    // 4. One-at-a-time tolerance widening sensitivity audit across all specs
    let mut items: Vec<ToleranceSensitivityItem> = Vec::with_capacity(active_specs.len());
    let mut overconstraint_detected = false;
    let mut max_overconstraint_relief_um = 0.0_f64;

    for (idx, spec) in active_specs.iter().enumerate() {
        let mut widened_specs = active_specs.clone();
        widened_specs[idx].current_tol = spec.candidate_wider_tol;
        let widened_params = extract_tol_params(&widened_specs);
        let wide_sim = simulate_360_elastic_ensemble(
            load_case,
            &widened_params,
            effective_radial_clamping_force_n,
            n_samples,
        );

        let delta_runout_um = wide_sim.p99_runout_um - base_sim.p99_runout_um;
        let overconstrained_relief_um = (base_sim.p99_runout_um - wide_sim.p99_runout_um).max(0.0);
        let delta_bearing_pct = wide_sim.mean_bearing_pct - base_sim.mean_bearing_pct;

        if overconstrained_relief_um > 0.5 {
            overconstraint_detected = true;
            if overconstrained_relief_um > max_overconstraint_relief_um {
                max_overconstraint_relief_um = overconstrained_relief_um;
            }
        }

        let traffic_light = classify_tolerance_item(
            spec.category,
            load_case.target_max_runout_um,
            wide_sim.p99_runout_um,
            delta_runout_um,
            overconstrained_relief_um,
            wide_sim.mean_bearing_pct,
            delta_bearing_pct,
        );

        let (recommendation_de, engineering_reason_de) = build_german_guidance(
            spec,
            traffic_light,
            base_sim.p99_runout_um,
            wide_sim.p99_runout_um,
            delta_runout_um,
            overconstrained_relief_um,
            wide_sim.mean_bearing_pct,
            wide_sim.mean_wear_work_mj,
            effective_radial_clamping_force_n,
        );

        items.push(ToleranceSensitivityItem {
            name: spec.name.clone(),
            category: spec.category,
            unit: spec.unit.clone(),
            current_tol: spec.current_tol,
            candidate_wider_tol: spec.candidate_wider_tol,
            traffic_light,
            baseline_elastic_p99_runout_um: base_sim.p99_runout_um,
            widened_elastic_p99_runout_um: wide_sim.p99_runout_um,
            delta_runout_um,
            widened_cone_bearing_pct: wide_sim.mean_bearing_pct,
            widened_wear_work_mj: wide_sim.mean_wear_work_mj,
            overconstrained_relief_um,
            estimated_cost_saving_pct: spec.estimated_cost_saving_pct,
            recommendation_de,
            engineering_reason_de,
        });
    }

    // Sort so highest-value safe savings (RedOverconstrained, GreenLoosen) appear first
    items.sort_by(|a, b| {
        let rank = |tl: TrafficLight| -> u8 {
            match tl {
                TrafficLight::RedOverconstrained => 0,
                TrafficLight::GreenLoosen => 1,
                TrafficLight::YellowControlDirection => 2,
                TrafficLight::RedKeepTight => 3,
            }
        };
        rank(a.traffic_light)
            .cmp(&rank(b.traffic_light))
            .then_with(|| {
                b.estimated_cost_saving_pct
                    .total_cmp(&a.estimated_cost_saving_pct)
            })
            .then_with(|| a.name.cmp(&b.name))
    });

    let total_safe_cost_saving_pct: f64 = items
        .iter()
        .filter(|it| {
            matches!(
                it.traffic_light,
                TrafficLight::GreenLoosen | TrafficLight::RedOverconstrained
            )
        })
        .map(|it| it.estimated_cost_saving_pct)
        .sum();

    ToleranceScanReport {
        assembly_name: assembly_name.to_string(),
        sample_count: n_samples,
        effective_radial_clamping_force_n,
        centrifugal_loss_n,
        rigid_worst_case_runout_um,
        elastic_mean_runout_um: base_sim.mean_runout_um,
        elastic_p99_runout_um: base_sim.p99_runout_um,
        elastic_averaging_gain_pct,
        cone_contact_bearing_pct: base_sim.mean_bearing_pct,
        cone_edge_loading_risk: base_sim.mean_bearing_pct < 65.0,
        cone_wear_work_mj_per_cycle: base_sim.mean_wear_work_mj,
        bolt_lift_off_safety_factor,
        max_joint_gap_opening_um,
        chip_coolant_ingress_risk,
        overconstraint_detected,
        overconstraint_relief_um: max_overconstraint_relief_um,
        total_safe_cost_saving_pct,
        items,
    }
}

#[derive(Debug, Clone, Copy)]
struct TolParamBundle {
    cone_angle_arcmin: f64,
    endstop_flatness_um: f64,
    piston_guide_clearance_um: f64,
    segment_wall_um: f64,
    elastomer_slot_mm: f64,
    non_func_pocket_mm: f64,
}

fn extract_tol_params(specs: &[ToleranceParameterSpec]) -> TolParamBundle {
    let mut b = TolParamBundle {
        cone_angle_arcmin: 1.0,
        endstop_flatness_um: 5.0,
        piston_guide_clearance_um: 30.0,
        segment_wall_um: 5.0,
        elastomer_slot_mm: 0.05,
        non_func_pocket_mm: 0.05,
    };
    for s in specs {
        let v = s.current_tol.abs();
        match s.category {
            ToleranceCategory::ConeAnglePairing => b.cone_angle_arcmin = v,
            ToleranceCategory::EndstopFlatness => b.endstop_flatness_um = v,
            ToleranceCategory::PistonGuideClearance => b.piston_guide_clearance_um = v,
            ToleranceCategory::SegmentWallThickness => b.segment_wall_um = v,
            ToleranceCategory::ElastomerSlotWidth => b.elastomer_slot_mm = v,
            ToleranceCategory::NonFunctionalPocket => b.non_func_pocket_mm = v,
        }
    }
    b
}

fn compute_rigid_worst_case_runout_um(lc: &ScanLoadCase, p: &TolParamBundle) -> f64 {
    let wp_dia = lc.workpiece_dia_mm.max(5.0);
    let overhang = lc.cutting_overhang_mm.max(5.0);
    let cone_len = lc.cone_contact_length_mm.max(5.0);

    // Classic rigid-body worst-case TIR stack-up (no 360° elastic averaging)
    let tir_wall = 2.0 * p.segment_wall_um;
    let tir_endstop = 2.0 * (p.endstop_flatness_um / wp_dia) * overhang * 0.55;
    let d_alpha_rad = (p.cone_angle_arcmin / 60.0).to_radians();
    let tir_cone = 2.0 * cone_len * d_alpha_rad.tan() * 1000.0 * 0.65;
    let tir_guide = 0.5 * p.piston_guide_clearance_um;
    let tir_slot = 6.0 * p.elastomer_slot_mm; // naive rigid assumption: 0.05 mm -> 0.3 µm
    let tir_pocket = 0.5 * p.non_func_pocket_mm;

    tir_wall + tir_endstop + tir_cone + tir_guide + tir_slot + tir_pocket
}

struct ElasticEnsembleResult {
    mean_runout_um: f64,
    p99_runout_um: f64,
    mean_bearing_pct: f64,
    mean_wear_work_mj: f64,
}

fn simulate_360_elastic_ensemble(
    lc: &ScanLoadCase,
    p: &TolParamBundle,
    f_eff_n: f64,
    n_samples: usize,
) -> ElasticEnsembleResult {
    const PRIMES: [u32; 18] = [
        2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61,
    ];

    let n_seg = lc.segment_count.clamp(3, 6);
    let k_seg = lc.segment_radial_stiffness_n_per_mm.max(1_000.0);
    let k_el_nom = lc.elastomer_stiffness_n_per_mm.max(10.0);
    let wp_dia = lc.workpiece_dia_mm.max(5.0);
    let overhang = lc.cutting_overhang_mm.max(5.0);
    let cone_len = lc.cone_contact_length_mm.max(5.0);
    let alpha_rad = lc.cone_half_angle_deg.clamp(1.0, 45.0).to_radians();
    let mu = lc.cone_friction_mu.clamp(0.01, 0.5);

    // Preload radial deflection per segment (mm -> µm) drives Hertzian elastic averaging
    let f_seg_nom = f_eff_n / (n_seg as f64);
    let delta0_um = (f_seg_nom / k_seg) * 1000.0;
    // Higher clamping preload seats local micro-errors into the cone & segments
    let hertz_homogenization = 1.0 / (1.0 + (delta0_um / 120.0).clamp(0.0, 2.5));

    // Elastic cone contact flattening under normal cone force F_n = F_eff / cos(alpha)
    let f_normal_n = f_eff_n / alpha_rad.cos().max(0.2);
    let delta_flat_um = (22.0 * (f_eff_n / 150_000.0).clamp(0.15, 2.2)).max(3.0);

    // Realistic front-cone to rear-piston-bore machining coaxiality dispersion (radial, µm):
    // Typical CNC chuck body second-setup concentricity is 8–12 µm radial (16–24 µm TIR).
    let body_rear_coax_mean_um = 10.5_f64;

    let mut runouts: Vec<f64> = Vec::with_capacity(n_samples);
    let mut bearing_sum = 0.0_f64;
    let mut wear_sum = 0.0_f64;

    for s_idx in 1..=n_samples {
        // Halton low-discrepancy standard-normal draws (clipped to [-3, 3], normalized by 3)
        let z = |dim: usize| -> f64 {
            let u = halton_value(s_idx as u32, PRIMES[dim]);
            (inv_norm_cdf(u) / 3.0).clamp(-1.0, 1.0)
        };
        let angle = |dim: usize| -> f64 { 2.0 * PI * halton_value(s_idx as u32, PRIMES[dim]) };

        // 1. 360° Segment Wall Thickness + Elastomer Slot Width elastic 2D equilibrium
        let mut k_xx = 0.0_f64;
        let mut k_xy = 0.0_f64;
        let mut k_yy = 0.0_f64;
        let mut rhs_x = 0.0_f64;
        let mut rhs_y = 0.0_f64;

        for seg in 0..n_seg {
            let theta = 2.0 * PI * (seg as f64) / (n_seg as f64);
            let (sin_t, cos_t) = theta.sin_cos();

            // Independent per-segment wall thickness deviation (±p.segment_wall_um)
            let dr_um = z(seg) * p.segment_wall_um * hertz_homogenization;
            // Independent per-segment elastomer slot variation (±p.elastomer_slot_mm on ~2.5 mm nominal slot)
            let slot_frac = (z(6 + seg) * p.elastomer_slot_mm / 2.5).clamp(-0.6, 0.6);
            let k_el_i = k_el_nom / (1.0 + slot_frac).max(0.35);
            let k_i = k_seg + k_el_i;

            // Asymmetric elastomer pre-compression induces tiny lateral bias proportional to k_el_i / k_i
            let elastomer_bias_um = (k_el_i - k_el_nom) / k_i * delta0_um * 0.12;
            let eff_dr_um = dr_um + elastomer_bias_um;

            k_xx += k_i * cos_t * cos_t;
            k_xy += k_i * cos_t * sin_t;
            k_yy += k_i * sin_t * sin_t;
            rhs_x += k_i * eff_dr_um * cos_t;
            rhs_y += k_i * eff_dr_um * sin_t;
        }

        let det_k = (k_xx * k_yy - k_xy * k_xy).max(1e-9);
        let mut ex_um = (k_yy * rhs_x - k_xy * rhs_y) / det_k;
        let mut ey_um = (-k_xy * rhs_x + k_xx * rhs_y) / det_k;

        // 2. Cone Angle Mismatch -> Bearing Contact % + Edge-Loading Tilt + Wear Friction Work
        let d_alpha_arcmin = z(12) * p.cone_angle_arcmin;
        let d_alpha_rad = (d_alpha_arcmin / 60.0).to_radians();
        let g_cone_um = cone_len * d_alpha_rad.abs().tan() * 1000.0;
        let bearing_frac = (delta_flat_um / (delta_flat_um + 0.45 * g_cone_um)).clamp(0.12, 1.0);
        let bearing_pct = bearing_frac * 100.0;
        bearing_sum += bearing_pct;

        // Edge-loading loss of bearing length amplifies workpiece tilt under cutting load & misalignment
        let edge_tilt_um = if bearing_frac < 0.999 {
            let loss = 1.0 - bearing_frac;
            let cone_dir = angle(13);
            let amp =
                loss * loss * g_cone_um * 0.35 + loss * (lc.radial_cutting_force_n / 2500.0) * 1.4;
            ex_um += amp * cone_dir.cos();
            ey_um += amp * cone_dir.sin();
            amp
        } else {
            0.0
        };
        let _ = edge_tilt_um;

        // Micro-slip wear work W = mu * F_n * s_slip * edge_concentration [mJ/cycle]
        // (1 N * 1 mm = 1 mJ; lock-phase micro-slip ~0.045 mm along cone under full draw load)
        let s_slip_mm = 0.045;
        let edge_conc = (1.0 / bearing_frac).powf(1.35);
        let wear_mj = mu * f_normal_n * s_slip_mm * edge_conc;
        wear_sum += wear_mj;

        // 3. Endstop Flatness -> Workpiece seating tilt projected to cutting overhang
        let endstop_err_um = z(14).abs() * p.endstop_flatness_um;
        let endstop_az = angle(15);
        // Elastic axial seating partially flattens high spots (~45% attenuation under draw pull-back)
        let endstop_radial_um = (endstop_err_um / wp_dia) * overhang * 0.24;
        ex_um += endstop_radial_um * endstop_az.cos();
        ey_um += endstop_radial_um * endstop_az.sin();

        // 4. Static Overconstraint ("Doppelpassung") at Rear Draw-Piston Guide
        // If rear guide radial clearance c_guide = diametral_tol / 2 is smaller than front-to-rear
        // body coaxiality error e_body, the rear guide binds and tilts the self-centering front cone!
        let c_guide_radial_um = 0.5 * p.piston_guide_clearance_um;
        let e_body_um = (body_rear_coax_mean_um * (0.75 + 0.5 * z(16).abs())).max(2.0);
        let guide_az = angle(17);
        let binding_um = (e_body_um - c_guide_radial_um).max(0.0);
        // Overconstraint binding transmits ~55% of interference directly into collet tilt;
        // once clearance exceeds e_body, only tiny floating drag (~1.5% of excess clearance) remains.
        let excess_float_um = (c_guide_radial_um - e_body_um).max(0.0);
        let guide_radial_um = 0.55 * binding_um + 0.012 * excess_float_um;
        ex_um += guide_radial_um * guide_az.cos();
        ey_um += guide_radial_um * guide_az.sin();

        // 5. Non-functional pockets: tiny centrifugal unbalance force / spindle stiffness (~500 kN/mm)
        let pocket_unbal_n = p.non_func_pocket_mm * 0.8 * (lc.spindle_rpm / 6_000.0).powi(2);
        let pocket_radial_um = (pocket_unbal_n / 500_000.0) * 1000.0;
        ex_um += pocket_radial_um * z(12);

        // Total Indicator Runout (TIR) = 2 * radial center eccentricity
        let tir_um = 2.0 * ex_um.hypot(ey_um);
        runouts.push(tir_um);
    }

    runouts.sort_by(|a, b| a.total_cmp(b));
    let mean_runout_um = runouts.iter().sum::<f64>() / (n_samples as f64);
    let p99_idx = ((n_samples as f64 * 0.99).ceil() as usize)
        .saturating_sub(1)
        .min(n_samples - 1);
    let p99_runout_um = runouts[p99_idx];

    ElasticEnsembleResult {
        mean_runout_um,
        p99_runout_um,
        mean_bearing_pct: bearing_sum / (n_samples as f64),
        mean_wear_work_mj: wear_sum / (n_samples as f64),
    }
}

fn evaluate_bolted_joint_gap(lc: &ScanLoadCase) -> (f64, f64) {
    if lc.bolts.is_empty() {
        return (10.0, 0.0);
    }
    let m_cut_n_mm = lc.radial_cutting_force_n.abs() * lc.cutting_overhang_mm.max(0.0);
    let f_ax_ext_n = lc.axial_cutting_force_n.max(0.0);

    let mut min_sf = f64::INFINITY;
    let mut max_gap_um = 0.0_f64;

    for bolt in &lc.bolts {
        let n_bolts = bolt.bolt_count.max(1) as f64;
        let r_b = (bolt.bolt_circle_dia_mm * 0.5).max(5.0);
        let k_s = bolt.bolt_stiffness_n_per_mm.max(1_000.0);
        let k_p = bolt.flange_stiffness_n_per_mm.max(1_000.0);
        let phi = k_s / (k_s + k_p);

        // Peak tension-side bolt force under tipping moment M + axial pull F_ax
        let f_moment_bolt = 2.0 * m_cut_n_mm / (n_bolts * r_b);
        let f_axial_bolt = f_ax_ext_n / n_bolts;
        let f_ext_bolt = f_moment_bolt + f_axial_bolt;

        let unload = (1.0 - phi) * f_ext_bolt;
        let f_preload = bolt.preload_per_bolt_n.max(1.0);
        let sf = if unload > 1e-6 {
            (f_preload / unload).min(999.0)
        } else {
            999.0
        };
        if sf < min_sf {
            min_sf = sf;
        }

        let f_res = f_preload - unload;
        let gap_um = if f_res < 0.0 {
            (-f_res / k_s) * 1000.0
        } else {
            0.0
        };
        if gap_um > max_gap_um {
            max_gap_um = gap_um;
        }
    }

    if !min_sf.is_finite() {
        min_sf = 10.0;
    }
    (min_sf, max_gap_um)
}

fn classify_tolerance_item(
    category: ToleranceCategory,
    target_max_runout_um: f64,
    widened_p99_um: f64,
    delta_runout_um: f64,
    overconstrained_relief_um: f64,
    widened_bearing_pct: f64,
    delta_bearing_pct: f64,
) -> TrafficLight {
    // 1. Static overconstraint: widening actively REDUCES runout!
    if overconstrained_relief_um > 0.5 {
        return TrafficLight::RedOverconstrained;
    }

    // 2. Severe functional degradation: bearing collapse or substantial TIR blow-up
    let bearing_collapsed = widened_bearing_pct < 65.0 && delta_bearing_pct < -2.0;
    let severe_tir_jump =
        delta_runout_um > 1.8 || (widened_p99_um > target_max_runout_um && delta_runout_um > 0.6);

    if bearing_collapsed || severe_tir_jump {
        if category == ToleranceCategory::ConeAnglePairing
            && widened_bearing_pct >= 58.0
            && widened_p99_um <= target_max_runout_um * 1.15
        {
            return TrafficLight::YellowControlDirection;
        }
        if category == ToleranceCategory::EndstopFlatness
            && widened_p99_um <= target_max_runout_um * 1.15
            && delta_runout_um <= 3.0
        {
            return TrafficLight::YellowControlDirection;
        }
        return TrafficLight::RedKeepTight;
    }

    // 3. Negligible impact under 360° elastic averaging -> Safe Angst-Toleranz!
    if delta_runout_um <= 0.6 && !bearing_collapsed {
        return TrafficLight::GreenLoosen;
    }

    TrafficLight::YellowControlDirection
}

#[allow(clippy::too_many_arguments)]
fn build_german_guidance(
    spec: &ToleranceParameterSpec,
    tl: TrafficLight,
    base_p99: f64,
    wide_p99: f64,
    delta_um: f64,
    relief_um: f64,
    wide_bearing: f64,
    wide_wear: f64,
    f_eff_n: f64,
) -> (String, String) {
    match tl {
        TrafficLight::RedOverconstrained => (
            format!(
                "DOPPELPASSUNG LÖSEN: {} auf {} {} aufweiten ({} -> {}, -{:.0}% Kosten)",
                spec.name,
                spec.candidate_wider_tol,
                spec.unit,
                spec.current_machining_process,
                spec.candidate_machining_process,
                spec.estimated_cost_saving_pct
            ),
            format!(
                "Statische Überbestimmung erkannt: Die enge Hinterführung ({} {}) kämpft gegen den selbstzentrierenden Frontkegel. Aufweiten auf {} {} verbessert den P99-Rundlauf um {:.2} µm ({:.2} -> {:.2} µm).",
                spec.current_tol,
                spec.unit,
                spec.candidate_wider_tol,
                spec.unit,
                relief_um,
                base_p99,
                wide_p99
            ),
        ),
        TrafficLight::GreenLoosen => (
            format!(
                "ANGST-TOLERANZ AUFWEITEN: {} -> {} {} ({} statt {}, -{:.0}% Kosten)",
                spec.current_tol,
                spec.candidate_wider_tol,
                spec.unit,
                spec.candidate_machining_process,
                spec.current_machining_process,
                spec.estimated_cost_saving_pct
            ),
            format!(
                "Unter {:.1} kN radialer Spannkraft kompensiert die 360°-elastische Mittelung diese Toleranz nahezu vollständig (ΔTIR = {:+.2} µm, P99 = {:.2} µm, Kegeltraganteil {:.1}%).",
                f_eff_n * 1e-3,
                delta_um,
                wide_p99,
                wide_bearing
            ),
        ),
        TrafficLight::YellowControlDirection => (
            format!(
                "RICHTUNGSTOLERANZ STEUERN: {} asymmetrisch einschränken (nicht symmetrisch auf {} {} öffnen)",
                spec.name, spec.candidate_wider_tol, spec.unit
            ),
            format!(
                "Moderate Rundlauf-Sensitivität (ΔTIR = {:+.2} µm, P99 = {:.2} µm, Traganteil {:.1}%, Reibarbeit {:.0} mJ/Zyklus). Vorzeichen/Richtung gezielt steuern (z. B. Kopfanlage am Kegel bzw. leicht konkaver Plananschlag).",
                delta_um, wide_p99, wide_bearing, wide_wear
            ),
        ),
        TrafficLight::RedKeepTight => (
            format!(
                "KRITISCH — ENG HALTEN: {} bei {} {} belassen ({})",
                spec.name, spec.current_tol, spec.unit, spec.current_machining_process
            ),
            format!(
                "Aufweiten auf {} {} führt zu unzulässigem Rundlaufanstieg (ΔTIR = {:+.2} µm, P99 = {:.2} µm) bzw. Kegel-Kantentragen (Traganteil {:.1}% < 65%, Verschleißarbeit {:.0} mJ/Zyklus).",
                spec.candidate_wider_tol, spec.unit, delta_um, wide_p99, wide_bearing, wide_wear
            ),
        ),
    }
}

/// Deterministic Halton quasi-random sequence in `(0, 1)`.
fn halton_value(mut index: u32, base: u32) -> f64 {
    let mut f = 1.0_f64;
    let mut r = 0.0_f64;
    let b = f64::from(base);
    while index > 0 {
        f /= b;
        r += f * f64::from(index % base);
        index /= base;
    }
    r.clamp(1e-6, 1.0 - 1e-6)
}

/// Peter John Acklam's rational approximation to the inverse standard normal CDF (`Φ⁻¹(p)`).
fn inv_norm_cdf(p: f64) -> f64 {
    let p = p.clamp(1e-9, 1.0 - 1e-9);
    const A: [f64; 6] = [
        -3.969683028665376e+01,
        2.209460984245205e+02,
        -2.759285104469687e+02,
        1.383_577_518_672_69e2,
        -3.066479806614716e+01,
        2.506628277459239e+00,
    ];
    const B: [f64; 5] = [
        -5.447609879822406e+01,
        1.615858368580409e+02,
        -1.556989798598866e+02,
        6.680131188771972e+01,
        -1.328068155288572e+01,
    ];
    const C: [f64; 6] = [
        -7.784894002430293e-03,
        -3.223964580411365e-01,
        -2.400758277161838e+00,
        -2.549732539343734e+00,
        4.374664141464968e+00,
        2.938163982698783e+00,
    ];
    const D: [f64; 4] = [
        7.784695709041462e-03,
        3.224671290700398e-01,
        2.445134137142996e+00,
        3.754408661907416e+00,
    ];
    const P_LOW: f64 = 0.02425;
    const P_HIGH: f64 = 1.0 - P_LOW;

    if p < P_LOW {
        let q = (-2.0 * p.ln()).sqrt();
        (((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5])
            / ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1.0)
    } else if p <= P_HIGH {
        let q = p - 0.5;
        let r = q * q;
        (((((A[0] * r + A[1]) * r + A[2]) * r + A[3]) * r + A[4]) * r + A[5]) * q
            / (((((B[0] * r + B[1]) * r + B[2]) * r + B[3]) * r + B[4]) * r + 1.0)
    } else {
        let q = (-2.0 * (1.0 - p).ln()).sqrt();
        -(((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5])
            / ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1.0)
    }
}

// ============================================================================
// 3. Real CalculiX (.inp) Nonlinear Contact + Bolt Pretension Exporter
// ============================================================================

/// Configuration for generating a ready-to-solve CalculiX (`ccx`) `.inp` input deck.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CalculixExportConfig {
    pub auto_defeature: bool,
    pub defeature_config: DefeatureConfig,
    pub grid_resolution: usize,
    pub include_bolt_pretension: bool,
    pub include_contact_pair: bool,
    pub include_centrifugal: bool,
}

impl Default for CalculixExportConfig {
    fn default() -> Self {
        Self {
            auto_defeature: true,
            defeature_config: DefeatureConfig::default(),
            grid_resolution: 8,
            include_bolt_pretension: true,
            include_contact_pair: true,
            include_centrifugal: true,
        }
    }
}

/// Summary report returned after exporting a CalculiX `.inp` finite-element input deck.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CalculixExportReport {
    pub output_path: String,
    pub node_count: usize,
    pub element_count: usize,
    pub bolt_pretension_sections: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub defeature_report: Option<DefeatureReport>,
    pub mesher_used: String,
    pub file_size_bytes: usize,
}

/// Exports a `PartDocument` and `ScanLoadCase` as a complete, nonlinear CalculiX `.inp` deck
/// containing `C3D4` tetrahedral elements, consistent `mm/N/MPa/tonne` material cards, boundary
/// node sets, optional `*CONTACT PAIR` with friction, `*PRE-TENSION SECTION` cards per bolt ring,
/// and 2 `*STEP, NLGEOM` load steps (Step 1: Bolt Pre-Tension + Axial Draw; Step 2: `CENTRIF` + Cutting).
pub fn export_calculix_inp(
    doc: &PartDocument,
    load_case: &ScanLoadCase,
    cfg: &CalculixExportConfig,
    out_path: &Path,
) -> Result<CalculixExportReport, CoreError> {
    let (work_doc, defeature_report) = if cfg.auto_defeature {
        let (d, rep) = defeature_for_simulation(doc, &cfg.defeature_config, false);
        (d, Some(rep))
    } else {
        (doc.clone(), None)
    };

    let rebuild = work_doc.rebuild(0.3);
    let solid = rebuild.solid.as_ref().ok_or_else(|| {
        CoreError::InvalidDocument(
            "PartDocument erzeugt keinen 3D-Volumenkoerper fuer CalculiX .inp Export".into(),
        )
    })?;
    let mp = rebuild.mass_props;
    let res = cfg.grid_resolution.clamp(4, 24);

    // 1. Conformal Gmsh Tet4 mesh with deterministic structured 5-tet fallback
    let (nodes, mut tets, mesher_used) =
        match crate::fem::build_conformal_tet4_for_multiphysics(solid, &mp, res) {
            Ok((n, t, _clmax)) if !t.is_empty() && n.len() >= 4 => {
                (n, t, "Gmsh-Conformal-Tet4".to_string())
            }
            _ => {
                let (n, t) = build_structured_5tet_fallback(solid, &mp, res)?;
                (n, t, "Structured-Voxel-5Tet".to_string())
            }
        };

    // Ensure every C3D4 tetrahedron has strictly positive Jacobian (signed volume > 0)
    for tet in &mut tets {
        let p0 = nodes[tet[0]];
        let p1 = nodes[tet[1]];
        let p2 = nodes[tet[2]];
        let p3 = nodes[tet[3]];
        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
        let e3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
        let det = e1[0] * (e2[1] * e3[2] - e2[2] * e3[1])
            + e1[1] * (e2[2] * e3[0] - e2[0] * e3[2])
            + e1[2] * (e2[0] * e3[1] - e2[1] * e3[0]);
        if det < 0.0 {
            tet.swap(1, 2);
        }
    }

    // 2. Classify boundary node sets from mesh geometry (spindle axis = Y)
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    for p in &nodes {
        for k in 0..3 {
            bmin[k] = bmin[k].min(p[k]);
            bmax[k] = bmax[k].max(p[k]);
        }
    }
    let cx = 0.5 * (bmin[0] + bmax[0]);
    let cz = 0.5 * (bmin[2] + bmax[2]);
    let dy = (bmax[1] - bmin[1]).max(1e-3);
    let r_max = nodes
        .iter()
        .map(|p| (p[0] - cx).hypot(p[2] - cz))
        .fold(0.0_f64, f64::max)
        .max(1.0);
    let tol_y = (dy * 0.06).max(0.5);

    let mut n_spindle_fix: Vec<usize> = Vec::new();
    let mut n_cone_contact: Vec<usize> = Vec::new();
    let mut n_draw_load: Vec<usize> = Vec::new();
    let mut n_bolt_ring: Vec<usize> = Vec::new();

    let bolt_r_nom = load_case
        .bolts
        .first()
        .map(|b| 0.5 * b.bolt_circle_dia_mm)
        .unwrap_or(0.68 * r_max);
    let bolt_r_tol = (r_max * 0.14).max(3.0);

    for (idx, p) in nodes.iter().enumerate() {
        let nid = idx + 1;
        let y_rel = (p[1] - bmin[1]) / dy;
        let r = (p[0] - cx).hypot(p[2] - cz);

        if p[1] <= bmin[1] + tol_y {
            n_spindle_fix.push(nid);
        }
        if y_rel >= 0.50 && r <= 0.72 * r_max {
            n_cone_contact.push(nid);
        }
        if (0.15..=0.48).contains(&y_rel) && r <= 0.62 * r_max {
            n_draw_load.push(nid);
        }
        if y_rel <= 0.25 && (r - bolt_r_nom).abs() <= bolt_r_tol {
            n_bolt_ring.push(nid);
        }
    }

    // Safe fallbacks so every CalculiX *NSET is guaranteed non-empty
    if n_spindle_fix.is_empty() {
        let min_node = nodes
            .iter()
            .enumerate()
            .min_by(|a, b| a.1[1].total_cmp(&b.1[1]))
            .map(|(i, _)| i + 1)
            .unwrap_or(1);
        n_spindle_fix.push(min_node);
    }
    if n_cone_contact.is_empty() {
        for (idx, p) in nodes.iter().enumerate() {
            if p[1] >= bmax[1] - tol_y * 2.0 {
                n_cone_contact.push(idx + 1);
            }
        }
        if n_cone_contact.is_empty() {
            n_cone_contact.push(nodes.len());
        }
    }
    if n_draw_load.is_empty() {
        for (idx, p) in nodes.iter().enumerate() {
            let y_rel = (p[1] - bmin[1]) / dy;
            if (0.20..=0.60).contains(&y_rel) {
                n_draw_load.push(idx + 1);
            }
        }
        if n_draw_load.is_empty() {
            n_draw_load.push((nodes.len() / 2).max(1));
        }
    }
    if n_bolt_ring.is_empty() {
        n_bolt_ring.extend(n_spindle_fix.iter().copied().take(12));
    }

    // 3. Assemble CalculiX .inp text
    let bolt_specs: Vec<BoltPreloadSpec> = if cfg.include_bolt_pretension {
        if load_case.bolts.is_empty() {
            vec![BoltPreloadSpec::default()]
        } else {
            load_case.bolts.clone()
        }
    } else {
        Vec::new()
    };

    let mut inp = String::with_capacity(nodes.len() * 48 + tets.len() * 36 + 4096);
    let mat_id = sanitize_ccx_ident(work_doc.material.name());
    let e_mpa = work_doc.material.youngs_modulus_mpa();
    let nu = work_doc.material.poissons_ratio();
    // Consistent mm / N / MPa / tonne units: 1 g/cm³ = 1e-9 tonne/mm³
    let rho_tonne_mm3 = work_doc.material.density_g_cm3() * 1e-9;

    let _ = writeln!(inp, "*HEADING");
    let _ = writeln!(
        inp,
        "Hainbuch CAD v12.0.0 CalculiX Deck - {} (Units: mm, N, MPa, tonne, s)",
        work_doc.name
    );
    let _ = writeln!(
        inp,
        "** Mesher: {} | Nodes: {} | C3D4 Elements: {} | RPM: {:.0} | F_ax: {:.0} N",
        mesher_used,
        nodes.len(),
        tets.len(),
        load_case.spindle_rpm,
        load_case.axial_draw_force_n
    );

    // *NODE
    let _ = writeln!(inp, "*NODE, NSET=NALL");
    for (idx, p) in nodes.iter().enumerate() {
        let _ = writeln!(inp, "{}, {:.6}, {:.6}, {:.6}", idx + 1, p[0], p[1], p[2]);
    }

    // 1D pretension control nodes (one per BoltPreloadSpec)
    let mut bolt_ctrl_nodes: Vec<usize> = Vec::with_capacity(bolt_specs.len());
    if !bolt_specs.is_empty() {
        let _ = writeln!(inp, "*NODE, NSET=N_PRETENSION_CTRL");
        for (bi, _) in bolt_specs.iter().enumerate() {
            let cid = nodes.len() + 1 + bi;
            bolt_ctrl_nodes.push(cid);
            let _ = writeln!(
                inp,
                "{}, {:.6}, {:.6}, {:.6}",
                cid,
                cx,
                bmin[1] - 5.0 * ((bi + 1) as f64),
                cz
            );
        }
    }

    // *ELEMENT, TYPE=C3D4
    let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=EALL");
    for (eidx, tet) in tets.iter().enumerate() {
        let _ = writeln!(
            inp,
            "{}, {}, {}, {}, {}",
            eidx + 1,
            tet[0] + 1,
            tet[1] + 1,
            tet[2] + 1,
            tet[3] + 1
        );
    }

    // *MATERIAL + *SOLID SECTION
    let _ = writeln!(inp, "*MATERIAL, NAME={mat_id}");
    let _ = writeln!(inp, "*ELASTIC");
    let _ = writeln!(inp, "{e_mpa:.3}, {nu:.4}");
    let _ = writeln!(inp, "*DENSITY");
    let _ = writeln!(inp, "{rho_tonne_mm3:.6e}");
    let _ = writeln!(inp, "*SOLID SECTION, ELSET=EALL, MATERIAL={mat_id}");

    // *NSET definitions
    write_ccx_nset(&mut inp, "N_SPINDLE_FIX", &n_spindle_fix);
    write_ccx_nset(&mut inp, "N_CONE_CONTACT", &n_cone_contact);
    write_ccx_nset(&mut inp, "N_DRAW_LOAD", &n_draw_load);
    write_ccx_nset(&mut inp, "N_BOLT_RING", &n_bolt_ring);

    // Optional *CONTACT PAIR with friction
    if cfg.include_contact_pair {
        let _ = writeln!(inp, "*SURFACE, TYPE=NODE, NAME=SURF_CONE_SLAVE");
        let _ = writeln!(inp, "N_CONE_CONTACT");
        let _ = writeln!(inp, "*SURFACE, TYPE=NODE, NAME=SURF_CONE_MASTER");
        let _ = writeln!(inp, "N_DRAW_LOAD");
        let _ = writeln!(inp, "*SURFACE INTERACTION, NAME=INT_CONE_CONTACT");
        let _ = writeln!(inp, "*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR");
        let _ = writeln!(inp, "1.0E5");
        let _ = writeln!(inp, "*FRICTION");
        let _ = writeln!(inp, "{:.4}", load_case.cone_friction_mu.clamp(0.01, 0.6));
        let _ = writeln!(
            inp,
            "*CONTACT PAIR, INTERACTION=INT_CONE_CONTACT, TYPE=NODE TO SURFACE"
        );
        let _ = writeln!(inp, "SURF_CONE_SLAVE, SURF_CONE_MASTER");
    }

    // Optional *PRE-TENSION SECTION per bolt ring
    for (bi, bolt) in bolt_specs.iter().enumerate() {
        let surf_name = format!("SURF_BOLT_{}", bi + 1);
        let ctrl_id = bolt_ctrl_nodes[bi];
        let _ = writeln!(
            inp,
            "** Bolt Ring {}: {} ({}x {} @ BCD {:.1} mm)",
            bi + 1,
            bolt.name,
            bolt.bolt_count,
            bolt.bolt_size_label,
            bolt.bolt_circle_dia_mm
        );
        let _ = writeln!(inp, "*SURFACE, TYPE=NODE, NAME={surf_name}");
        let _ = writeln!(inp, "N_BOLT_RING");
        let _ = writeln!(
            inp,
            "*PRE-TENSION SECTION, SURFACE={surf_name}, NODE={ctrl_id}"
        );
        let _ = writeln!(inp, "0.0, 1.0, 0.0");
    }

    // Global spindle flange fixity
    let _ = writeln!(inp, "*BOUNDARY");
    let _ = writeln!(inp, "N_SPINDLE_FIX, 1, 3, 0.0");

    // Step 1: Bolt Pre-Tension + Axial Draw Force
    let _ = writeln!(inp, "*STEP, NLGEOM");
    let _ = writeln!(inp, "*STATIC");
    let _ = writeln!(inp, "0.25, 1.0, 1.0E-5, 0.5");
    let _ = writeln!(inp, "*CLOAD");
    for (bi, bolt) in bolt_specs.iter().enumerate() {
        let ctrl_id = bolt_ctrl_nodes[bi];
        let total_preload = (bolt.bolt_count.max(1) as f64) * bolt.preload_per_bolt_n.max(0.0);
        let _ = writeln!(inp, "{ctrl_id}, 1, {total_preload:.3}");
    }
    let f_draw_per_node = -load_case.axial_draw_force_n / (n_draw_load.len().max(1) as f64);
    for &nid in &n_draw_load {
        let _ = writeln!(inp, "{nid}, 2, {f_draw_per_node:.4}");
    }
    let _ = writeln!(inp, "*NODE FILE");
    let _ = writeln!(inp, "U");
    let _ = writeln!(inp, "*EL FILE");
    let _ = writeln!(inp, "S, E");
    if cfg.include_contact_pair {
        let _ = writeln!(inp, "*CONTACT FILE");
        let _ = writeln!(inp, "CDIS, CSTR");
    }
    let _ = writeln!(inp, "*END STEP");

    // Step 2: Centrifugal Speed + Cutting Load
    let _ = writeln!(inp, "*STEP, NLGEOM");
    let _ = writeln!(inp, "*STATIC");
    let _ = writeln!(inp, "0.25, 1.0, 1.0E-5, 0.5");
    if cfg.include_centrifugal && load_case.spindle_rpm > 0.0 {
        let omega = 2.0 * PI * load_case.spindle_rpm / 60.0;
        let omega_sq = omega * omega;
        let _ = writeln!(inp, "*DLOAD");
        let _ = writeln!(
            inp,
            "EALL, CENTRIF, {omega_sq:.4}, {cx:.4}, {bmin_y:.4}, {cz:.4}, 0.0, 1.0, 0.0",
            bmin_y = bmin[1]
        );
    }
    let _ = writeln!(inp, "*CLOAD");
    let f_rad_node = load_case.radial_cutting_force_n / (n_cone_contact.len().max(1) as f64);
    let f_ax_cut_node = -load_case.axial_cutting_force_n / (n_cone_contact.len().max(1) as f64);
    for &nid in &n_cone_contact {
        let _ = writeln!(inp, "{nid}, 1, {f_rad_node:.4}");
        if f_ax_cut_node.abs() > 1e-6 {
            let _ = writeln!(inp, "{nid}, 2, {f_ax_cut_node:.4}");
        }
    }
    let _ = writeln!(inp, "*NODE FILE");
    let _ = writeln!(inp, "U");
    let _ = writeln!(inp, "*EL FILE");
    let _ = writeln!(inp, "S, E");
    if cfg.include_contact_pair {
        let _ = writeln!(inp, "*CONTACT FILE");
        let _ = writeln!(inp, "CDIS, CSTR");
    }
    let _ = writeln!(inp, "*END STEP");

    if let Some(parent) = out_path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)?;
        }
    }
    std::fs::write(out_path, inp.as_bytes())?;

    Ok(CalculixExportReport {
        output_path: out_path.to_string_lossy().to_string(),
        node_count: nodes.len() + bolt_ctrl_nodes.len(),
        element_count: tets.len(),
        bolt_pretension_sections: bolt_specs.len(),
        defeature_report,
        mesher_used,
        file_size_bytes: inp.len(),
    })
}

fn write_ccx_nset(buf: &mut String, name: &str, ids: &[usize]) {
    let _ = writeln!(buf, "*NSET, NSET={name}");
    for chunk in ids.chunks(10) {
        for (i, id) in chunk.iter().enumerate() {
            if i > 0 {
                buf.push_str(", ");
            }
            let _ = write!(buf, "{id}");
        }
        buf.push('\n');
    }
}

fn sanitize_ccx_ident(raw: &str) -> String {
    let mut out = String::with_capacity(24);
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' {
            out.push(ch.to_ascii_uppercase());
        } else if (ch == ' ' || ch == '-' || ch == '.') && !out.ends_with('_') && !out.is_empty() {
            out.push('_');
        }
        if out.len() >= 24 {
            break;
        }
    }
    let trimmed = out.trim_matches('_').to_string();
    if trimmed.is_empty() {
        "STEEL_42CRMO4".into()
    } else if trimmed.chars().next().is_some_and(|c| c.is_ascii_digit()) {
        format!("M_{trimmed}")
    } else {
        trimmed
    }
}

/// Deterministic structured conformal 5-tetrahedra-per-voxel fallback mesher used when Gmsh is
/// unavailable, guaranteeing matching diagonals across adjacent hexes via parity alternation.
#[allow(clippy::type_complexity)]
fn build_structured_5tet_fallback(
    solid: &BrepSolid,
    mp: &MassProperties,
    grid_res: usize,
) -> Result<(Vec<[f64; 3]>, Vec<[usize; 4]>), CoreError> {
    let res = grid_res.clamp(4, 16);
    let span = [
        (mp.bbox_max[0] - mp.bbox_min[0]).max(1e-3),
        (mp.bbox_max[1] - mp.bbox_min[1]).max(1e-3),
        (mp.bbox_max[2] - mp.bbox_min[2]).max(1e-3),
    ];
    let max_span = span[0].max(span[1]).max(span[2]);
    let nx = ((span[0] / max_span * res as f64).round() as usize).clamp(3, res);
    let ny = ((span[1] / max_span * res as f64).round() as usize).clamp(3, res);
    let nz = ((span[2] / max_span * res as f64).round() as usize).clamp(3, res);

    let dx = span[0] / (nx as f64);
    let dy = span[1] / (ny as f64);
    let dz = span[2] / (nz as f64);

    let mut centers: Vec<[f64; 3]> = Vec::with_capacity(nx * ny * nz);
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                centers.push([
                    mp.bbox_min[0] + (ix as f64 + 0.5) * dx,
                    mp.bbox_min[1] + (iy as f64 + 0.5) * dy,
                    mp.bbox_min[2] + (iz as f64 + 0.5) * dz,
                ]);
            }
        }
    }

    let mut inside = solid.classify_points_in_solid(&centers);
    if !inside.iter().any(|&v| v) {
        // Fallback for ultra-thin parts where cell centers miss the skin
        inside.fill(true);
    }

    let mut grid_to_node: HashMap<(usize, usize, usize), usize> = HashMap::new();
    let mut nodes: Vec<[f64; 3]> = Vec::new();
    let mut tets: Vec<[usize; 4]> = Vec::new();

    let mut get_node = |gx: usize, gy: usize, gz: usize| -> usize {
        if let Some(&id) = grid_to_node.get(&(gx, gy, gz)) {
            return id;
        }
        let id = nodes.len();
        nodes.push([
            mp.bbox_min[0] + gx as f64 * dx,
            mp.bbox_min[1] + gy as f64 * dy,
            mp.bbox_min[2] + gz as f64 * dz,
        ]);
        grid_to_node.insert((gx, gy, gz), id);
        id
    };

    let mut cidx = 0usize;
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                let active = inside[cidx];
                cidx += 1;
                if !active {
                    continue;
                }
                let n000 = get_node(ix, iy, iz);
                let n100 = get_node(ix + 1, iy, iz);
                let n010 = get_node(ix, iy + 1, iz);
                let n110 = get_node(ix + 1, iy + 1, iz);
                let n001 = get_node(ix, iy, iz + 1);
                let n101 = get_node(ix + 1, iy, iz + 1);
                let n011 = get_node(ix, iy + 1, iz + 1);
                let n111 = get_node(ix + 1, iy + 1, iz + 1);

                // Parity-alternating Kuhn 5-tet split ensures conformal shared face diagonals
                if (ix + iy + iz) % 2 == 0 {
                    tets.push([n000, n100, n110, n101]);
                    tets.push([n000, n110, n010, n011]);
                    tets.push([n000, n101, n001, n011]);
                    tets.push([n110, n101, n111, n011]);
                    tets.push([n000, n110, n101, n011]);
                } else {
                    tets.push([n100, n110, n010, n111]);
                    tets.push([n100, n010, n000, n001]);
                    tets.push([n100, n111, n101, n001]);
                    tets.push([n010, n111, n011, n001]);
                    tets.push([n100, n010, n111, n001]);
                }
            }
        }
    }

    if tets.is_empty() || nodes.len() < 4 {
        return Err(CoreError::InvalidDocument(
            "Konnte kein gueltiges C3D4-Volumennetz erzeugen".into(),
        ));
    }
    Ok((nodes, tets))
}

// ============================================================================
// Unit & Integration Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BasePlane, PlaneRef};
    use hainbuch_sketch::Sketch2D;
    use std::path::PathBuf;

    #[test]
    fn auto_defeature_suppresses_engraving_and_small_chamfer_preserves_cone() {
        let mut doc = PartDocument::empty("DefeatureTest");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 30.0, false);
        let sk_id = doc.push_feature(
            "Basis_Skizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Grundkoerper",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 40.0,
                symmetric: false,
                reverse: false,
            },
        );
        let small_chamf_id = doc.push_feature(
            "Entgratfase_1mm",
            FeatureKind::Chamfer {
                edge_ids: vec![1],
                edge_signatures: Vec::new(),
                distance_mm: 1.0,
            },
        );
        let func_cone_id = doc.push_feature(
            "Kegel_Spannfase_1mm",
            FeatureKind::Chamfer {
                edge_ids: vec![2],
                edge_signatures: Vec::new(),
                distance_mm: 1.0,
            },
        );
        let engrave_id = doc.push_feature(
            "Logo_Gravur",
            FeatureKind::TextEngrave {
                text: "HB-65".into(),
                plane: PlaneRef::new(BasePlane::Top, 40.0),
                plane_feature_id: None,
                face_id: None,
                face_signature: None,
                height_mm: 5.0,
                depth_mm: 0.5,
                spacing_mm: 1.0,
                emboss: false,
            },
        );

        let (def_doc, rep) = defeature_for_simulation(&doc, &DefeatureConfig::default(), false);
        assert!(rep.suppressed_feature_ids.contains(&small_chamf_id));
        assert!(rep.suppressed_feature_ids.contains(&engrave_id));
        assert!(!rep.suppressed_feature_ids.contains(&func_cone_id));
        assert!(def_doc.feature(small_chamf_id).unwrap().suppressed);
        assert!(def_doc.feature(engrave_id).unwrap().suppressed);
        assert!(!def_doc.feature(func_cone_id).unwrap().suppressed);
        assert!(rep.preserved_functional_features >= 1);
    }

    #[test]
    fn angst_toleranzen_scan_verifies_elastic_averaging_overconstraint_and_gap() {
        let lc = ScanLoadCase::default();
        let specs = default_chuck_tolerance_specs();
        let rep = run_assembly_tolerance_scan("TOPlus_65_Test", &lc, &specs, 128);

        // (a) Elastic averaging strictly beats naive rigid worst-case stack-up
        assert!(
            rep.elastic_p99_runout_um < rep.rigid_worst_case_runout_um,
            "expected elastic P99 ({:.2}) < rigid worst-case ({:.2})",
            rep.elastic_p99_runout_um,
            rep.rigid_worst_case_runout_um
        );
        assert!(rep.elastic_averaging_gain_pct > 25.0);

        // (b) Cone angle mismatch stays RedKeepTight or YellowControlDirection
        let cone_item = rep
            .items
            .iter()
            .find(|i| i.category == ToleranceCategory::ConeAnglePairing)
            .expect("cone item");
        assert!(
            matches!(
                cone_item.traffic_light,
                TrafficLight::RedKeepTight | TrafficLight::YellowControlDirection
            ),
            "cone angle unexpectedly classified as {:?}",
            cone_item.traffic_light
        );

        // (c) Non-functional pockets come out GreenLoosen
        let pocket_item = rep
            .items
            .iter()
            .find(|i| i.category == ToleranceCategory::NonFunctionalPocket)
            .expect("pocket item");
        assert_eq!(pocket_item.traffic_light, TrafficLight::GreenLoosen);

        // (d) Overly tight rear piston guide triggers static overconstraint / RedOverconstrained
        let guide_item = rep
            .items
            .iter()
            .find(|i| i.category == ToleranceCategory::PistonGuideClearance)
            .expect("guide item");
        assert!(rep.overconstraint_detected);
        assert_eq!(guide_item.traffic_light, TrafficLight::RedOverconstrained);
        assert!(guide_item.overconstrained_relief_um > 0.5);
        assert!(!rep.chip_coolant_ingress_risk);

        // (e) High radial cutting load + low bolt preload triggers flange lift-off & chip/coolant ingress risk
        let mut weak_bolts_lc = ScanLoadCase {
            radial_cutting_force_n: 26_000.0,
            cutting_overhang_mm: 120.0,
            ..ScanLoadCase::default()
        };
        weak_bolts_lc.bolts[0].preload_per_bolt_n = 4_000.0;
        let rep_gap = run_assembly_tolerance_scan("WeakBolts_Test", &weak_bolts_lc, &specs, 64);
        assert!(rep_gap.bolt_lift_off_safety_factor < 1.0);
        assert!(rep_gap.max_joint_gap_opening_um > weak_bolts_lc.max_allowed_gap_um);
        assert!(rep_gap.chip_coolant_ingress_risk);
    }

    #[test]
    fn calculix_inp_export_writes_valid_cards_for_flange_and_example_chuck() {
        let doc = PartDocument::sample_hainbuch_flange();
        let lc = ScanLoadCase::default();
        let cfg = CalculixExportConfig {
            grid_resolution: 5,
            ..CalculixExportConfig::default()
        };
        let tmp_flange =
            std::env::temp_dir().join(format!("hainbuch_ccx_flange_{}.inp", std::process::id()));
        let rep = export_calculix_inp(&doc, &lc, &cfg, &tmp_flange).expect("export flange inp");
        assert!(rep.node_count >= 8);
        assert!(rep.element_count >= 5);
        assert_eq!(rep.bolt_pretension_sections, 1);
        assert!(rep.file_size_bytes > 500);
        let text = std::fs::read_to_string(&tmp_flange).expect("read flange inp");
        let _ = std::fs::remove_file(&tmp_flange);
        for card in [
            "*HEADING",
            "*NODE",
            "*ELEMENT, TYPE=C3D4",
            "*MATERIAL",
            "*ELASTIC",
            "*DENSITY",
            "*SOLID SECTION",
            "*CONTACT PAIR",
            "*PRE-TENSION SECTION",
            "*BOUNDARY",
            "*STEP, NLGEOM",
            "CENTRIF",
            "*END STEP",
        ] {
            assert!(text.contains(card), "missing CalculiX card '{card}'");
        }

        // Also verify real catalog chuck example if present in workspace
        let example_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/futterkoerper_toplus_mini_65_ap140_10000747.hcad");
        if example_path.exists() {
            let chuck_doc =
                PartDocument::load_from_file(&example_path).expect("load example chuck");
            let tmp_chuck =
                std::env::temp_dir().join(format!("hainbuch_ccx_chuck_{}.inp", std::process::id()));
            let chuck_rep = export_calculix_inp(&chuck_doc, &lc, &cfg, &tmp_chuck)
                .expect("export example chuck inp");
            assert!(chuck_rep.element_count >= 10);
            let chuck_txt = std::fs::read_to_string(&tmp_chuck).expect("read chuck inp");
            let _ = std::fs::remove_file(&tmp_chuck);
            assert!(chuck_txt.contains("*ELEMENT, TYPE=C3D4"));
            assert!(chuck_txt.contains("*PRE-TENSION SECTION"));
            assert!(chuck_txt.contains("*CONTACT PAIR"));
            assert!(chuck_txt.contains("CENTRIF"));
            let def_rep = chuck_rep.defeature_report.expect("defeature report");
            assert!(
                !def_rep.suppressed_feature_ids.is_empty(),
                "expected auto-defeaturing to simplify non-functional features on example chuck"
            );
        }
    }

    #[test]
    fn infer_scan_params_from_example_chuck_assembly_and_run_scan() {
        let asm_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm");
        if !asm_path.exists() {
            return;
        }
        let asm = AssemblyDocument::load_from_file(&asm_path).expect("load example hcasm");
        let build = asm.solve_and_build(0.5);
        let (lc, specs) = infer_scan_params_from_assembly(&asm, Some(&build));
        assert!(lc.segment_mass_kg > 0.05 && lc.segment_mass_kg < 5.0);
        assert!(lc.workpiece_dia_mm >= 10.0 && lc.workpiece_dia_mm <= 100.0);
        assert!(!lc.bolts.is_empty());
        let rep = run_assembly_tolerance_scan(&asm.name, &lc, &specs, 96);
        assert!(rep.effective_radial_clamping_force_n > 50_000.0);
        assert!(rep.elastic_p99_runout_um < rep.rigid_worst_case_runout_um);
        assert!(rep.total_safe_cost_saving_pct > 20.0);
    }
}
