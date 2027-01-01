//! Auto-defeaturing for simulation, 360° elastic vs. rigid assembly tolerance sensitivity
//! ("Angst-Toleranzen" scanner), and CalculiX (`.inp`) nonlinear contact/pretension exporter.
//!
//! Designed for precision rotating clamping systems (e.g. Hainbuch TOPlus / Spanntop chucks)
//! where 30–50 kN axial draw forces create substantial elastic averaging across 360° clamping
//! segments while static overconstraint ("Doppelpassung"), cone angle mismatch, and bolted-joint
//! lift-off ("Klaffen") govern real workpiece runout (`TIR`) and wear.

use crate::assembly::{AssemblyBuildOutput, AssemblyDocument, ComponentSource, MateKind};
use crate::drawing::GdtSymbol;
pub use crate::fem::{
    SolverBinaryFingerprint, SolverProbeReport, SolverProbeStatus,
    DEFAULT_SOLVER_PROBE_TIMEOUT_SECS,
};
use crate::{CoreError, FeatureKind, MaterialKind, PartDocument};
use hainbuch_kernel::{BrepSolid, MassProperties, SurfaceKind};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;
use std::fmt::Write as FmtWrite;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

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

/// Diagnostic code emitted when any fastener specification lacks explicit verified thread,
/// ISO 898-1 strength class, and structural interface provenance.
pub const FASTENER_SPEC_UNVERIFIED_CODE: &str = "FASTENER_SPEC_UNVERIFIED";

/// Diagnostic code emitted when a bolt specification originates from an unthreaded / ambiguous
/// nominal hole diameter (e.g. `Ø8.5 mm` M10×1.5 tap-drill vs M8 clearance ambiguity).
pub const AMBIGUOUS_HOLE_DIAMETER_CODE: &str = "AMBIGUOUS_HOLE_DIAMETER";

/// Diagnostic code emitted when a release-grade tolerance scan has zero bolted joint definitions.
pub const FASTENER_SPEC_MISSING_CODE: &str = "FASTENER_SPEC_MISSING";

/// Diagnostic code emitted when a claimed `ExplicitVerified` fastener specification contains
/// inconsistent thread, pitch, strength class, label, or out-of-envelope preload parameters.
pub const FASTENER_SPEC_INCONSISTENT_CODE: &str = "FASTENER_SPEC_INCONSISTENT";

/// Diagnostic code emitted when a load case is a synthetic demo/template default (e.g.
/// `ScanLoadCase::default()` or heuristic inference) without verified operating load provenance.
pub const LOAD_CONTRACT_DEMO_DEFAULT_CODE: &str = "LOAD_CONTRACT_DEMO_DEFAULT";

/// Diagnostic code emitted when a fastener lacks a verified [`BoltGeometryBinding`] or its
/// geometry binding contradicts the actual CAD feature tree or solid envelope.
pub const LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE: &str = "LOAD_CONTRACT_UNBOUND_GEOMETRY";

/// Diagnostic code emitted when requested bolt count differs from effective or parsed B31 bolt count.
pub const LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE: &str = "LOAD_CONTRACT_BOLT_COUNT_MISMATCH";

/// Diagnostic code emitted when the meshed solid lacks enough unique free flange nodes to attach
/// all requested B31 bolts without violating CalculiX `*EQUATION` dependent-DOF uniqueness.
pub const LOAD_CONTRACT_INSUFFICIENT_FLANGE_NODES_CODE: &str =
    "LOAD_CONTRACT_INSUFFICIENT_FLANGE_NODES";

/// Diagnostic code emitted when a requested bolt circle radius lies outside the solid/flange
/// radial envelope or exceeds the permissible mesh-node radial snap tolerance.
pub const LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE: &str = "LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE";

/// Diagnostic code emitted when requested bolt preload differs from effective/parsed `*CLOAD`
/// force or violates admissible physical/VDI 2230 preload bounds.
pub const LOAD_CONTRACT_PRELOAD_MISMATCH_CODE: &str = "LOAD_CONTRACT_PRELOAD_MISMATCH";

/// Diagnostic code emitted when requested bolt shank diameter differs from the effective/parsed
/// CalculiX `*BEAM SECTION` equivalent shank diameter.
pub const LOAD_CONTRACT_SHANK_MISMATCH_CODE: &str = "LOAD_CONTRACT_SHANK_MISMATCH";

/// Diagnostic code emitted when synthetic proxy geometry (e.g. hardcoded clamped length,
/// hardcoded flange plane Y, proxy cone area, or host-part material) is substituted for verified
/// CAD fastener/interface data.
pub const LOAD_CONTRACT_PROXY_GEOMETRY_CODE: &str = "LOAD_CONTRACT_PROXY_GEOMETRY";

/// Diagnostic code emitted when an operating load parameter is clamped or outside the shared
/// 1D/CCX valid range.
pub const LOAD_CONTRACT_OPERATING_LOAD_CLAMPED_CODE: &str = "LOAD_CONTRACT_OPERATING_LOAD_CLAMPED";

/// Diagnostic code emitted when a required input parameter is non-finite, zero, or negative.
pub const LOAD_CONTRACT_INVALID_INPUT_CODE: &str = "LOAD_CONTRACT_INVALID_INPUT";

/// Diagnostic code emitted when the independently parsed generated CalculiX `.inp` deck disagrees
/// with the requested load contract.
pub const LOAD_CONTRACT_DECK_MISMATCH_CODE: &str = "LOAD_CONTRACT_DECK_MISMATCH";

/// Diagnostic code emitted when the declared operating load unit system is missing or unsupported.
pub const LOAD_CONTRACT_UNIT_MISMATCH_CODE: &str = "LOAD_CONTRACT_UNIT_MISMATCH";

/// Diagnostic code emitted when effective 1D analytical bolt/load parameters disagree with
/// effective CalculiX B31 deck parameters.
pub const LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE: &str = "LOAD_CONTRACT_CROSS_SOLVER_MISMATCH";

/// Diagnostic code emitted when discrete mesh-node placement exceeds the declared snap tolerance,
/// violates the physical overturning-moment lever-arm sensitivity cap, declares an overly
/// permissive or invalid snap tolerance, or fails CAD hole-rim verification.
pub const LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE: &str = "LOAD_CONTRACT_PLACEMENT_TOLERANCE";

/// Required consistent SI/engineering unit-system tag for release-grade `ScanLoadCase` inputs
/// and CalculiX `.inp` exports (`mm`, `N`, `MPa`, `tonne`, `s`).
pub const VERIFIED_LOAD_UNIT_SYSTEM: &str = "mm-N-MPa-tonne-s";

/// Maximum supported bolts per ring for deterministic 1D/B31 modeling without arbitrary 12-bolt
/// truncation (requests above this ceiling fail closed explicitly as `BlockedUnsupported`).
pub const MAX_SUPPORTED_BOLTS_PER_RING: usize = 64;

/// Geometric coincidence tolerance floor (mm) below which radial and axial bolt placement is
/// classified as mathematically exact ([`LoadContractStatus::ExactMatch`]). Any discrete mesh
/// attachment offset above this floor (such as Gmsh hole-rim snapping `60.22 mm` vs `60.00 mm`)
/// is classified as [`LoadContractStatus::ExactLoadWithinPlacementTolerance`] when bounded and
/// hole-rim verified rather than claiming bit-exact `ExactMatch`.
pub const EXACT_PLACEMENT_EPSILON_MM: f64 = 1e-6;

/// Maximum permissible caller-declared `BoltGeometryBinding::max_radial_snap_tolerance_mm` as a
/// fraction of requested bolt-circle radius (`5.0%`, capped at `8.0 mm`). Callers requesting a
/// wider tolerance fail closed so arbitrarily misplaced bolts cannot bypass release validation.
pub const MAX_PERMISSIBLE_RADIAL_SNAP_TOLERANCE_RATIO: f64 = 0.05;

/// Hard upper ceiling (mm) on caller-declared `BoltGeometryBinding::max_radial_snap_tolerance_mm`.
pub const MAX_PERMISSIBLE_RADIAL_SNAP_TOLERANCE_CAP_MM: f64 = 8.0;

/// Maximum permissible caller-declared `BoltGeometryBinding::max_axial_snap_tolerance_mm` as a
/// fraction of bound `clamped_length_mm` (`25.0%`, capped at `8.0 mm`).
pub const MAX_PERMISSIBLE_AXIAL_SNAP_TOLERANCE_RATIO: f64 = 0.25;

/// Hard upper ceiling (mm) on caller-declared `BoltGeometryBinding::max_axial_snap_tolerance_mm`.
pub const MAX_PERMISSIBLE_AXIAL_SNAP_TOLERANCE_CAP_MM: f64 = 8.0;

/// Maximum permissible actual single-bolt relative overturning-moment lever-arm sensitivity bound
/// (`max_radial_snap_error_mm / requested_radius_mm`) allowed for release-grade
/// [`LoadContractStatus::ExactLoadWithinPlacementTolerance`] approval (`3.5%`).
///
/// Physical & numerical rationale:
/// - On a circular bolt ring of radius `r`, individual bolt overturning-moment force scales as
///   `F_tip ~ M_tip / (N * r)` (`|dF_tip / F_tip| <= dr_max / r <= 3.5%`), strictly tighter than
///   both the `5.0%` caller snap-tolerance ceiling and the `+4.7%` CalculiX `SECTION=RECT` bending
///   inertia proxy (and well below `±17%` VDI 2230 tightening scatter `alpha_A = 1.4`).
/// - Under Gmsh conformal Tet4 meshing (`Mesh.MeshSizeFromCurvature = 10`, ~10–14 vertices per
///   cut bolt hole), discrete hole-rim half-chord quantization `~ r_hole * sin(pi / M)` yields
///   `~1.1–1.2 mm` worst-bolt offset on standard M8/M10 clearance holes (`2.01%` on `r=60 mm`,
///   `2.20%` on `r=50 mm`, `2.75%` on `DN110 r=44 mm`), while total axial preload `sum(F_M)` has
///   `0.0%` sensitivity when bolt count and `*CLOAD` are exact.
pub const MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND: f64 = 0.035;

/// Maximum permissible ring-averaged relative radial bias
/// (`|mean_actual_radius_mm - requested_radius_mm| / requested_radius_mm`) allowed for
/// release-grade [`LoadContractStatus::ExactLoadWithinPlacementTolerance`] approval (`1.5%`).
///
/// Prevents a systematic ring-wide radial shift from passing release even if every individual
/// bolt stays below `MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND`, bounding net ring overturning
/// lever-arm bias to `<= 1.5%` (and net rotational stiffness `K_theta ~ r^2` bias to `<= 3.0%`).
pub const MAX_RELEASE_MEAN_LEVER_ARM_BIAS: f64 = 0.015;

/// Computes the maximum permissible caller-declared radial snap tolerance (mm) for a bolt circle
/// of radius `r_bolt_mm` (`<= 5.0%` of `r_bolt_mm`, capped at `8.0 mm`).
pub fn max_permissible_radial_snap_tolerance_mm(r_bolt_mm: f64) -> f64 {
    if !r_bolt_mm.is_finite() || r_bolt_mm <= 0.0 {
        return 0.0;
    }
    (MAX_PERMISSIBLE_RADIAL_SNAP_TOLERANCE_RATIO * r_bolt_mm)
        .min(MAX_PERMISSIBLE_RADIAL_SNAP_TOLERANCE_CAP_MM)
}

/// Computes the maximum permissible caller-declared axial snap tolerance (mm) for a bound clamped
/// grip length `clamped_length_mm` (`<= 25.0%` of `clamped_length_mm`, capped at `8.0 mm`).
pub fn max_permissible_axial_snap_tolerance_mm(clamped_length_mm: f64) -> f64 {
    if !clamped_length_mm.is_finite() || clamped_length_mm <= 0.0 {
        return 0.0;
    }
    (MAX_PERMISSIBLE_AXIAL_SNAP_TOLERANCE_RATIO * clamped_length_mm)
        .min(MAX_PERMISSIBLE_AXIAL_SNAP_TOLERANCE_CAP_MM)
}

/// Default ISO 898-1 alloy steel fastener Young's modulus (`210,000 MPa`).
pub const DEFAULT_BOLT_STEEL_YOUNGS_MODULUS_MPA: f64 = 210_000.0;

fn default_bolt_steel_youngs_modulus_mpa() -> f64 {
    DEFAULT_BOLT_STEEL_YOUNGS_MODULUS_MPA
}

/// Conservative unverified lower-bound exploratory screening preload (N) assigned to ambiguous
/// nominal-bore `UnknownExploratory` bolt circles (`~M6 8.8` VDI 2230 minimum floor).
///
/// Strictly for non-release exploratory screening so numeric calculators remain finite without
/// ever promoting an unthreaded nominal bore (e.g. `Ø8.5 mm`) to `"M8 12.9"` (`21 kN`) or
/// `"M10 12.9"` (`32 kN`). Always blocked fail-closed by [`validate_tolerance_scan_release_readiness`].
pub const UNVERIFIED_EXPLORATORY_SCREENING_PRELOAD_N: f64 = 6_500.0;

/// Explicit provenance of a [`BoltPreloadSpec`] separating release-grade verified fastener
/// specifications from ambiguous or unthreaded nominal-bore exploratory estimates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FastenerSpecProvenance {
    /// Explicitly specified, release-grade fastener definition with verified ISO 261/DIN 13
    /// metric thread, pitch, ISO 898-1 strength class, and structural interface role.
    ExplicitVerified {
        thread_designation: String,
        pitch_mm: f64,
        strength_class: String,
        interface_role: String,
    },
    /// Unverified / ambiguous nominal hole diameter (e.g. plain `CircularHolePattern` or
    /// unthreaded bore lacking explicit thread designation, ISO 898-1 strength class, or
    /// structural interface role). NEVER permitted to pass a release-grade approval gate.
    UnknownExploratory {
        nominal_hole_dia_mm: f64,
        candidate_interpretations: Vec<String>,
        reason: String,
    },
}

fn default_unverified_fastener_provenance() -> FastenerSpecProvenance {
    FastenerSpecProvenance::UnknownExploratory {
        nominal_hole_dia_mm: 0.0,
        candidate_interpretations: Vec::new(),
        reason: "Fastener provenance missing (legacy or unspecified input); explicit ISO thread designation, ISO 898-1 strength class, and structural interface role required for release."
            .into(),
    }
}

/// Verified ISO 898-1 / VDI 2230 Blatt 1 metric fastener preload computation result.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Vdi2230FastenerPreload {
    pub thread_designation: String,
    pub nominal_dia_mm: f64,
    pub pitch_mm: f64,
    pub strength_class: String,
    pub yield_strength_mpa: f64,
    pub stress_area_mm2: f64,
    /// Maximum permissible assembly preload `F_M,zul` (VDI 2230 Table A7, `nu = 0.90`, `mu_G = 0.12`).
    pub max_permissible_preload_n: f64,
    /// Minimum guaranteed assembly preload `F_M,min = F_M,zul / alpha_A` (`alpha_A = 1.4`).
    pub min_assembly_preload_n: f64,
    /// Estimated nominal bolt axial stiffness `k_s` (N/mm) at reference clamping length `l_k = 3 * d`.
    pub estimated_bolt_stiffness_n_per_mm: f64,
}

fn iso898_yield_strength_mpa(strength_class: &str) -> Option<(&'static str, f64)> {
    match strength_class.trim() {
        "8.8" => Some(("8.8", 640.0)),
        "10.9" => Some(("10.9", 900.0)),
        "12.9" => Some(("12.9", 1_080.0)),
        _ => None,
    }
}

/// Computes exact ISO 898-1 / VDI 2230 Blatt 1 metric fastener assembly preload from an explicit
/// ISO metric thread designation (e.g. `"M8"`, `"M10"`, `"M10x1.5"`) and ISO 898-1 strength class
/// (`"8.8"`, `"10.9"`, or `"12.9"`).
pub fn compute_vdi2230_verified_preload_n(
    thread_designation: &str,
    strength_class: &str,
) -> Result<Vdi2230FastenerPreload, String> {
    let spec = crate::threads::lookup_thread_spec(thread_designation).ok_or_else(|| {
        format!(
            "Unknown or unsupported ISO metric thread designation '{}' (explicit ISO 261 / DIN 13 thread required)",
            thread_designation.trim()
        )
    })?;
    if spec.is_pipe() {
        return Err(format!(
            "Pipe thread '{}' is not a valid structural ISO 898-1 metric fastener thread",
            spec.designation
        ));
    }
    let (canonical_class, rp02_mpa) = iso898_yield_strength_mpa(strength_class).ok_or_else(|| {
        format!(
            "Unsupported ISO 898-1 fastener strength class '{}' (expected '8.8', '10.9', or '12.9')",
            strength_class.trim()
        )
    })?;

    let d = spec.nominal_dia_mm;
    let p = spec.pitch_mm;
    let d2 = d - 0.649_519_052_838 * p;
    let d3 = d - 1.226_869_321_978 * p;
    let ds = 0.5 * (d2 + d3);
    let stress_area_mm2 = 0.25 * PI * ds * ds;
    let core_area_mm2 = 0.25 * PI * d3 * d3;

    // VDI 2230 Blatt 1 Section 5.4.2 Eq. (171) / Table A7: combined axial + torsional tightening
    // yield evaluated on minor/core cross-section A_0 = pi/4 * d_3^2 (nu = 0.90, mu_G = 0.12).
    const NU_YIELD: f64 = 0.90;
    const MU_THREAD: f64 = 0.12;
    const ALPHA_A_TORQUE: f64 = 1.40;
    let tan_phi_rho = p / (PI * d2) + 1.155 * MU_THREAD;
    let torsion_term = 1.5 * (d2 / d3) * tan_phi_rho;
    let von_mises_factor = (1.0 + 3.0 * torsion_term * torsion_term).sqrt();
    let max_permissible_preload_n = core_area_mm2 * (NU_YIELD * rp02_mpa) / von_mises_factor;
    let min_assembly_preload_n = max_permissible_preload_n / ALPHA_A_TORQUE;
    let estimated_bolt_stiffness_n_per_mm = 210_000.0 * stress_area_mm2 / (3.0 * d).max(6.0);

    Ok(Vdi2230FastenerPreload {
        thread_designation: spec.designation.to_string(),
        nominal_dia_mm: d,
        pitch_mm: p,
        strength_class: canonical_class.to_string(),
        yield_strength_mpa: rp02_mpa,
        stress_area_mm2,
        max_permissible_preload_n,
        min_assembly_preload_n,
        estimated_bolt_stiffness_n_per_mm,
    })
}

/// Standardized DIN 336 tap-drill & ISO 273 (DIN EN 20273) clearance-hole reference entry.
struct IsoHoleReference {
    thread_label: &'static str,
    tap_drill_mm: f64,
    clearance_fine_mm: f64,
    clearance_medium_mm: f64,
    clearance_coarse_mm: f64,
}

const ISO_HOLE_REFERENCES: &[IsoHoleReference] = &[
    IsoHoleReference {
        thread_label: "M4×0.7",
        tap_drill_mm: 3.3,
        clearance_fine_mm: 4.3,
        clearance_medium_mm: 4.5,
        clearance_coarse_mm: 4.8,
    },
    IsoHoleReference {
        thread_label: "M5×0.8",
        tap_drill_mm: 4.2,
        clearance_fine_mm: 5.3,
        clearance_medium_mm: 5.5,
        clearance_coarse_mm: 5.8,
    },
    IsoHoleReference {
        thread_label: "M6×1.0",
        tap_drill_mm: 5.0,
        clearance_fine_mm: 6.4,
        clearance_medium_mm: 6.6,
        clearance_coarse_mm: 7.0,
    },
    IsoHoleReference {
        thread_label: "M8×1.25",
        tap_drill_mm: 6.8,
        clearance_fine_mm: 8.4,
        clearance_medium_mm: 9.0,
        clearance_coarse_mm: 10.0,
    },
    IsoHoleReference {
        thread_label: "M10×1.5",
        tap_drill_mm: 8.5,
        clearance_fine_mm: 10.5,
        clearance_medium_mm: 11.0,
        clearance_coarse_mm: 12.0,
    },
    IsoHoleReference {
        thread_label: "M12×1.75",
        tap_drill_mm: 10.2,
        clearance_fine_mm: 13.0,
        clearance_medium_mm: 13.5,
        clearance_coarse_mm: 14.5,
    },
    IsoHoleReference {
        thread_label: "M14×2.0",
        tap_drill_mm: 12.0,
        clearance_fine_mm: 15.0,
        clearance_medium_mm: 15.5,
        clearance_coarse_mm: 16.5,
    },
    IsoHoleReference {
        thread_label: "M16×2.0",
        tap_drill_mm: 14.0,
        clearance_fine_mm: 17.0,
        clearance_medium_mm: 17.5,
        clearance_coarse_mm: 18.5,
    },
    IsoHoleReference {
        thread_label: "M18×2.5",
        tap_drill_mm: 15.5,
        clearance_fine_mm: 19.0,
        clearance_medium_mm: 20.0,
        clearance_coarse_mm: 21.0,
    },
    IsoHoleReference {
        thread_label: "M20×2.5",
        tap_drill_mm: 17.5,
        clearance_fine_mm: 21.0,
        clearance_medium_mm: 22.0,
        clearance_coarse_mm: 24.0,
    },
    IsoHoleReference {
        thread_label: "M24×3.0",
        tap_drill_mm: 21.0,
        clearance_fine_mm: 25.0,
        clearance_medium_mm: 26.0,
        clearance_coarse_mm: 28.0,
    },
];

/// Classifies an unthreaded nominal bore diameter (mm) against DIN 336 tap-drill and ISO 273
/// clearance-hole standards.
///
/// ALWAYS returns [`FastenerSpecProvenance::UnknownExploratory`]: a bare nominal bore diameter
/// without explicit thread designation, ISO 898-1 strength class, and structural interface role
/// is fundamentally ambiguous (e.g. `Ø8.5 mm` is the exact `M10×1.5` tap drill AND sits within
/// `0.1 mm` of `M8` ISO 273 fine clearance `Ø8.4 mm`) and MUST NEVER be promoted to a release-grade
/// fastener preload.
pub fn classify_nominal_hole_diameter_mm(nominal_hole_dia_mm: f64) -> FastenerSpecProvenance {
    if !nominal_hole_dia_mm.is_finite() || nominal_hole_dia_mm <= 0.0 {
        return FastenerSpecProvenance::UnknownExploratory {
            nominal_hole_dia_mm: 0.0,
            candidate_interpretations: Vec::new(),
            reason: "Non-finite or non-positive nominal hole diameter; explicit thread, strength class, and interface specification required."
                .into(),
        };
    }

    const MATCH_WINDOW_MM: f64 = 0.55;
    let mut matches: Vec<(f64, u8, String)> = Vec::new();
    for entry in ISO_HOLE_REFERENCES {
        let roles: [(&str, &str, f64, u8); 4] = [
            ("tap-drill", "DIN 336", entry.tap_drill_mm, 0),
            ("fine clearance", "ISO 273", entry.clearance_fine_mm, 1),
            ("medium clearance", "ISO 273", entry.clearance_medium_mm, 2),
            ("coarse clearance", "ISO 273", entry.clearance_coarse_mm, 3),
        ];
        for (role, std_ref, ref_d, rank) in roles {
            let delta = nominal_hole_dia_mm - ref_d;
            if delta.abs() <= MATCH_WINDOW_MM {
                let text = format!(
                    "{} {} ({} Ø{:.2} mm, Δ={:+.2} mm)",
                    entry.thread_label, role, std_ref, ref_d, delta
                );
                matches.push((delta.abs(), rank, text));
            }
        }
    }

    // Also inspect metric fine-pitch tap drills from ISO_THREAD_SPECS for exact overlaps (e.g. M10x1.0 Ø9.0, M12x1.0 Ø11.0)
    for spec in crate::threads::ISO_THREAD_SPECS {
        if !spec.is_fine || spec.is_pipe() {
            continue;
        }
        let delta = nominal_hole_dia_mm - spec.core_drill_mm;
        if delta.abs() <= 0.15 {
            let text = format!(
                "{} fine tap-drill (DIN 336 Ø{:.2} mm, Δ={:+.2} mm)",
                spec.designation.replace('x', "×"),
                spec.core_drill_mm,
                delta
            );
            matches.push((delta.abs(), 4, text));
        }
    }

    matches.sort_by(|a, b| {
        a.0.total_cmp(&b.0)
            .then_with(|| a.1.cmp(&b.1))
            .then_with(|| a.2.cmp(&b.2))
    });
    let candidate_interpretations: Vec<String> = matches.into_iter().map(|(_, _, s)| s).collect();

    let reason = if candidate_interpretations.is_empty() {
        format!(
            "Unthreaded nominal bore Ø{:.2} mm has no unambiguous ISO fastener mapping and lacks explicit thread designation, ISO 898-1 strength class, and structural interface role; cannot promote to release-grade preload.",
            nominal_hole_dia_mm
        )
    } else {
        format!(
            "Unthreaded nominal bore Ø{:.2} mm is ambiguous across DIN 336 tap-drill / ISO 273 clearance-hole standards ({}) and lacks explicit thread designation, ISO 898-1 strength class, and structural interface role; cannot promote to release-grade preload.",
            nominal_hole_dia_mm,
            candidate_interpretations.join("; ")
        )
    };

    FastenerSpecProvenance::UnknownExploratory {
        nominal_hole_dia_mm,
        candidate_interpretations,
        reason,
    }
}

/// Formats an explicit `UNKNOWN (...)` exploratory bolt label from a nominal hole diameter and its
/// DIN 336 / ISO 273 candidate interpretations.
pub fn format_unknown_exploratory_bolt_label(
    nominal_hole_dia_mm: f64,
    candidate_interpretations: &[String],
) -> String {
    let headline = candidate_interpretations
        .first()
        .map(|s| s.split(" (").next().unwrap_or(s.as_str()).trim())
        .filter(|s| !s.is_empty())
        .unwrap_or("unclassified bore");
    format!(
        "UNKNOWN (Ø{:.1} mm — {} / ambiguous; explicit thread & strength class required)",
        nominal_hole_dia_mm, headline
    )
}

/// Explicit CAD geometry, flange interface, and mesh-compatibility binding proving that a
/// [`BoltPreloadSpec`] corresponds to a real physical bolt circle on the analyzed part/assembly
/// (eliminating synthetic proxy bolt length, proxy flange plane Y, host-material substitution,
/// and out-of-envelope radii).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoltGeometryBinding {
    /// Optional CAD feature ID (`CircularHolePattern` / `HoleWizard`) verified against the part tree.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cad_feature_id: Option<u32>,
    /// Non-empty CAD feature, datum, or assembly interface identifier.
    pub cad_interface_id: String,
    /// Verified CAD hole count (must equal `BoltPreloadSpec::bolt_count`).
    pub verified_hole_count: usize,
    /// Verified CAD bolt circle diameter in mm (must equal `BoltPreloadSpec::bolt_circle_dia_mm`).
    pub verified_bolt_circle_dia_mm: f64,
    /// Verified CAD nominal hole/bore diameter in mm (checked for DIN 336 tap-drill or ISO 273
    /// clearance compatibility against the declared ISO thread designation).
    pub verified_hole_dia_mm: f64,
    /// Explicit axial Y coordinate of the bolted flange seating plane (mm) in part/assembly space.
    pub flange_plane_y_mm: f64,
    /// Explicit clamped bolt grip length `l_k` (mm) derived from CAD flange thickness.
    pub clamped_length_mm: f64,
    /// Verified solid outer radius of the mounting flange (mm).
    pub flange_outer_radius_mm: f64,
    /// Verified solid inner bore radius of the mounting flange (mm, `0.0` when solid).
    pub flange_inner_radius_mm: f64,
    /// Maximum permissible radial deviation (mm) between requested bolt radius and attached mesh node.
    pub max_radial_snap_tolerance_mm: f64,
    /// Maximum permissible axial deviation (mm) between `flange_plane_y_mm` and attached mesh node Y.
    pub max_axial_snap_tolerance_mm: f64,
    /// Verified fastener steel Young's modulus (MPa, ISO 898-1 standard `210,000 MPa`).
    #[serde(default = "default_bolt_steel_youngs_modulus_mpa")]
    pub bolt_youngs_modulus_mpa: f64,
}

impl BoltGeometryBinding {
    /// Derives a verified [`BoltGeometryBinding`] directly from an unsuppressed
    /// `CircularHolePattern` feature in `part` and its rebuilt 3D solid radial/axial envelope.
    pub fn from_part_hole_pattern(
        part: &PartDocument,
        feature_id: u32,
        flange_plane_y_mm: f64,
        clamped_length_mm: f64,
        max_radial_snap_tolerance_mm: f64,
        max_axial_snap_tolerance_mm: f64,
    ) -> Result<Self, String> {
        let feat = part
            .features
            .iter()
            .find(|f| f.id == feature_id)
            .ok_or_else(|| {
                format!(
                    "Feature F{feature_id} not found in part '{}' for BoltGeometryBinding",
                    part.name
                )
            })?;
        if feat.suppressed {
            return Err(format!(
                "Feature F{feature_id} ('{}') is suppressed in part '{}'",
                feat.name, part.name
            ));
        }
        let (bolt_circle_dia_mm, hole_dia_mm, count) = match &feat.kind {
            FeatureKind::CircularHolePattern {
                bolt_circle_dia_mm,
                hole_dia_mm,
                count,
                ..
            } => (*bolt_circle_dia_mm, *hole_dia_mm, *count as usize),
            other => {
                return Err(format!(
                    "Feature F{feature_id} ('{}') is not a CircularHolePattern (got {:?})",
                    feat.name, other
                ));
            }
        };
        let rebuild = part.rebuild(0.3);
        if rebuild.mesh.positions.is_empty() {
            return Err(format!(
                "Part '{}' rebuilt with empty mesh; cannot establish solid radial envelope",
                part.name
            ));
        }
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        for p in &rebuild.mesh.positions {
            for k in 0..3 {
                let v = f64::from(p[k]);
                bmin[k] = bmin[k].min(v);
                bmax[k] = bmax[k].max(v);
            }
        }
        let cx = 0.5 * (bmin[0] + bmax[0]);
        let cz = 0.5 * (bmin[2] + bmax[2]);
        let mut r_min = f64::INFINITY;
        let mut r_max = 0.0_f64;
        for p in &rebuild.mesh.positions {
            let r = (f64::from(p[0]) - cx).hypot(f64::from(p[2]) - cz);
            r_min = r_min.min(r);
            r_max = r_max.max(r);
        }
        if !r_min.is_finite() {
            r_min = 0.0;
        }
        if !flange_plane_y_mm.is_finite()
            || flange_plane_y_mm < bmin[1] - 0.5
            || flange_plane_y_mm > bmax[1] + 0.5
        {
            return Err(format!(
                "flange_plane_y_mm={flange_plane_y_mm} lies outside part '{}' axial Y envelope [{:.2}, {:.2}] mm",
                part.name, bmin[1], bmax[1]
            ));
        }
        if !clamped_length_mm.is_finite() || clamped_length_mm <= 0.0 {
            return Err(format!(
                "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: clamped_length_mm={clamped_length_mm} must be finite and > 0"
            ));
        }
        let r_bolt = 0.5 * bolt_circle_dia_mm;
        let max_rad_tol = max_permissible_radial_snap_tolerance_mm(r_bolt);
        if !max_radial_snap_tolerance_mm.is_finite()
            || max_radial_snap_tolerance_mm < 0.0
            || max_radial_snap_tolerance_mm > max_rad_tol
        {
            return Err(format!(
                "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: max_radial_snap_tolerance_mm={max_radial_snap_tolerance_mm:.3} mm is invalid or overly permissive for r_bolt={r_bolt:.2} mm (must lie in [0.000, {max_rad_tol:.3}] mm, <= {:.1}% of r_bolt)",
                MAX_PERMISSIBLE_RADIAL_SNAP_TOLERANCE_RATIO * 100.0
            ));
        }
        let max_ax_tol = max_permissible_axial_snap_tolerance_mm(clamped_length_mm);
        if !max_axial_snap_tolerance_mm.is_finite()
            || max_axial_snap_tolerance_mm < 0.0
            || max_axial_snap_tolerance_mm > max_ax_tol
        {
            return Err(format!(
                "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: max_axial_snap_tolerance_mm={max_axial_snap_tolerance_mm:.3} mm is invalid or overly permissive for clamped_length_mm={clamped_length_mm:.2} mm (must lie in [0.000, {max_ax_tol:.3}] mm)",
            ));
        }
        Ok(Self {
            cad_feature_id: Some(feature_id),
            cad_interface_id: format!("part:{}:F{}:{}", part.name, feat.id, feat.name),
            verified_hole_count: count,
            verified_bolt_circle_dia_mm: bolt_circle_dia_mm,
            verified_hole_dia_mm: hole_dia_mm,
            flange_plane_y_mm,
            clamped_length_mm,
            flange_outer_radius_mm: r_max,
            flange_inner_radius_mm: r_min,
            max_radial_snap_tolerance_mm,
            max_axial_snap_tolerance_mm,
            bolt_youngs_modulus_mpa: DEFAULT_BOLT_STEEL_YOUNGS_MODULUS_MPA,
        })
    }
}

/// Provenance & unit-system declaration for a [`ScanLoadCase`], separating synthetic demo/template
/// defaults from verified engineering operating load envelopes with explicit `mm-N-MPa-tonne-s` units.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum LoadCaseProvenance {
    /// Synthetic demo/template load case (e.g. `ScanLoadCase::default()` or heuristic inference
    /// without verified operating load & CAD interface provenance).
    /// Strictly for exploratory screening; NEVER permitted to pass release-grade gates or emit
    /// unqualified production/manufacturing recommendations.
    SyntheticDemoDefault { source: String, reason: String },
    /// Explicitly verified engineering operating load case with declared consistent unit system
    /// (`mm-N-MPa-tonne-s`), load-case identifier, and specification reference.
    VerifiedOperatingEnvelope {
        load_case_id: String,
        specification_ref: String,
        unit_system: String,
    },
}

fn default_synthetic_load_case_provenance() -> LoadCaseProvenance {
    LoadCaseProvenance::SyntheticDemoDefault {
        source: "ScanLoadCase::default".into(),
        reason: "Synthetic demo/template operating load case without verified CAD interface or operating envelope specification; exploratory screening only.".into(),
    }
}

/// Shared contract status governing both 1D analytical tolerance scanning and CalculiX B31 export.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum LoadContractStatus {
    /// Requested == Effective across all discrete/load parameters (exact bolt count, ring count,
    /// `*CLOAD` preload force, shank diameter, material `E`, clamped length, operating loads, SI
    /// units, CAD geometry bindings, and parsed `.inp` verification) AND exact mathematical bolt
    /// placement (`max_radial_snap_error_mm <= 1e-6 mm` and `max_axial_snap_error_mm <= 1e-6 mm`,
    /// e.g. analytical 1D or exact coincident mesh nodes).
    ExactMatch,
    /// Exact discrete & load specification match (ZERO count/preload/shank/load clamping) with
    /// discrete mesh-node attachment bounded within verified CAD hole-rim placement tolerance
    /// (`max_radial_snap_error_mm > 1e-6 mm` or `max_axial_snap_error_mm > 1e-6 mm`, within both
    /// declared snap tolerances and the `<= 2.0%` physical overturning lever-arm sensitivity cap).
    /// Release-grade ready when CAD hole-rim binding is verified and zero blocking discrepancies exist.
    ExactLoadWithinPlacementTolerance,
    /// Exploratory screening completed with one or more discrepancies, proxy geometry assumptions,
    /// unverified fasteners, or synthetic demo defaults. NEVER release-grade ready.
    #[default]
    ExploratoryWithDiscrepancies,
    /// One or more requested parameters are invalid, non-finite, out of solid geometry envelope,
    /// exceed placement/lever-arm tolerance, declare an overly permissive snap tolerance, or are
    /// unsupported (e.g. insufficient free flange nodes, zero bolts, parsed deck mismatch).
    BlockedUnsupported,
}

/// Classification of geometric bolt-node placement relative to the nominal CAD bolt circle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum PlacementMatchKind {
    /// Mathematically coincident placement (`max_radial_snap_error_mm <= 1e-6 mm` and
    /// `max_axial_snap_error_mm <= 1e-6 mm`, e.g. analytical 1D or exact coincident mesh nodes).
    ExactCoincident,
    /// Discrete mesh-node snap (`> 1e-6 mm`) verified on/adjacent to the CAD hole rim, within both
    /// declared radial/axial snap tolerances and the `<= 2.0%` physical lever-arm sensitivity cap.
    BoundedHoleRimSnap,
    /// Placement exceeds declared snap tolerance, exceeds the physical lever-arm sensitivity cap,
    /// lacks verified CAD hole-rim binding, or is invalid/unverified. NEVER release-grade ready.
    #[default]
    UnverifiedOrOutOfTolerance,
}

/// Typed per-ring geometric placement & overturning-moment lever-arm sensitivity audit.
///
/// Explicitly separates discrete/load contract fidelity (exact bolt count, exact `*CLOAD` preload,
/// exact shank diameter, exact material `E`) from discrete finite-element mesh-node attachment
/// onto the physical CAD hole rim (`r_bolt ± (hole_radius + mesh_snap_margin)`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlacementToleranceAudit {
    pub ring_index: usize,
    pub ring_name: String,
    pub placement_kind: PlacementMatchKind,
    /// Nominal CAD bolt circle radius `r_bolt = bolt_circle_dia_mm / 2` (mm).
    pub requested_radius_mm: f64,
    /// Mean actual radial coordinate of attached bolt nodes (mm).
    pub mean_actual_radius_mm: f64,
    /// Maximum radial snap error `max_k |r_actual,k - r_bolt|` across the ring (mm).
    pub max_radial_snap_error_mm: f64,
    /// Maximum axial snap error `max_k |y_actual,k - flange_plane_y_mm|` across the ring (mm).
    pub max_axial_snap_error_mm: f64,
    /// Declared radial snap tolerance from `BoltGeometryBinding` (or proxy exploratory bound) (mm).
    pub allowed_radial_snap_tolerance_mm: f64,
    /// Declared axial snap tolerance from `BoltGeometryBinding` (or proxy exploratory bound) (mm).
    pub allowed_axial_snap_tolerance_mm: f64,
    /// Explicit physical lever-arm sensitivity bound `max_radial_snap_error_mm / requested_radius_mm`.
    /// Directly bounds worst-bolt overturning-moment sensitivity `|dF_tip / F_tip| <= dr_max / r`.
    pub relative_bending_lever_arm_bound: f64,
    /// Explicit maximum release-grade worst-bolt lever-arm sensitivity cap (`MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND = 0.035`).
    pub max_release_lever_arm_bound: f64,
    /// Ring-averaged relative radial lever-arm bias `|mean_actual_radius_mm - requested_radius_mm| / requested_radius_mm`.
    /// Directly bounds net ring overturning-moment bias (and linearized ring rotational stiffness `K_theta ~ r^2` bias `<= 2 * mean_bias`).
    #[serde(default)]
    pub mean_radius_relative_bias: f64,
    /// Explicit maximum release-grade ring-averaged lever-arm bias cap (`MAX_RELEASE_MEAN_LEVER_ARM_BIAS = 0.015`).
    #[serde(default)]
    pub max_release_mean_lever_arm_bias: f64,
    /// Nominal CAD hole radius `verified_hole_dia_mm / 2` (mm) when geometry-bound.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cad_hole_radius_mm: Option<f64>,
    /// Maximum 2D planar distance from attached node to its target CAD hole center (mm) on 3D meshes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_hole_center_distance_mm: Option<f64>,
    /// `true` ONLY when a verified CAD [`BoltGeometryBinding`] exists and every attached node lies
    /// on/adjacent to the CAD hole rim envelope `r_bolt ± (hole_radius + mesh_snap_margin)` (and,
    /// on 3D meshes, on the exterior solid boundary at the cut CAD hole rim rather than an
    /// arbitrary interior flange node).
    pub cad_hole_rim_verified: bool,
}

impl PlacementToleranceAudit {
    /// Returns `true` ONLY when this ring's placement audit is self-consistent, CAD hole-rim
    /// verified, within declared radial/axial snap tolerances (themselves within permissible caps),
    /// and within the explicit physical lever-arm sensitivity bound (`<= 2.0%`).
    pub fn is_release_grade_valid(&self) -> bool {
        if !self.cad_hole_rim_verified
            || !self.requested_radius_mm.is_finite()
            || self.requested_radius_mm <= 0.0
            || !self.mean_actual_radius_mm.is_finite()
            || self.mean_actual_radius_mm <= 0.0
            || !self.max_radial_snap_error_mm.is_finite()
            || self.max_radial_snap_error_mm < 0.0
            || !self.max_axial_snap_error_mm.is_finite()
            || self.max_axial_snap_error_mm < 0.0
            || !self.allowed_radial_snap_tolerance_mm.is_finite()
            || self.allowed_radial_snap_tolerance_mm < 0.0
            || !self.allowed_axial_snap_tolerance_mm.is_finite()
            || self.allowed_axial_snap_tolerance_mm < 0.0
            || !self.relative_bending_lever_arm_bound.is_finite()
            || self.relative_bending_lever_arm_bound < 0.0
            || !self.max_release_lever_arm_bound.is_finite()
            || self.max_release_lever_arm_bound <= 0.0
            || self.max_release_lever_arm_bound > MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND + 1e-9
            || !self.mean_radius_relative_bias.is_finite()
            || self.mean_radius_relative_bias < 0.0
            || !self.max_release_mean_lever_arm_bias.is_finite()
            || self.max_release_mean_lever_arm_bias <= 0.0
            || self.max_release_mean_lever_arm_bias > MAX_RELEASE_MEAN_LEVER_ARM_BIAS + 1e-9
        {
            return false;
        }
        let max_rad_cap = max_permissible_radial_snap_tolerance_mm(self.requested_radius_mm);
        if self.allowed_radial_snap_tolerance_mm > max_rad_cap + 1e-9 {
            return false;
        }
        if self.max_radial_snap_error_mm > self.allowed_radial_snap_tolerance_mm + 1e-9
            || self.max_axial_snap_error_mm > self.allowed_axial_snap_tolerance_mm + 1e-9
        {
            return false;
        }
        let expected_lever = self.max_radial_snap_error_mm / self.requested_radius_mm;
        if (self.relative_bending_lever_arm_bound - expected_lever).abs() > 1e-9 {
            return false;
        }
        if self.relative_bending_lever_arm_bound > self.max_release_lever_arm_bound + 1e-9 {
            return false;
        }
        let expected_mean_bias = (self.mean_actual_radius_mm - self.requested_radius_mm).abs()
            / self.requested_radius_mm;
        if (self.mean_radius_relative_bias - expected_mean_bias).abs() > 1e-9 {
            return false;
        }
        if self.mean_radius_relative_bias > self.max_release_mean_lever_arm_bias + 1e-9 {
            return false;
        }
        match self.placement_kind {
            PlacementMatchKind::ExactCoincident => {
                self.max_radial_snap_error_mm <= EXACT_PLACEMENT_EPSILON_MM
                    && self.max_axial_snap_error_mm <= EXACT_PLACEMENT_EPSILON_MM
            }
            PlacementMatchKind::BoundedHoleRimSnap => {
                self.max_radial_snap_error_mm > EXACT_PLACEMENT_EPSILON_MM
                    || self.max_axial_snap_error_mm > EXACT_PLACEMENT_EPSILON_MM
            }
            PlacementMatchKind::UnverifiedOrOutOfTolerance => false,
        }
    }
}

/// Scope in which a [`LoadContractDiscrepancy`] or [`LoadContractAudit`] was evaluated.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LoadContractScope {
    Analytical1D,
    CalculixB31Deck,
    CrossSolver1DVsCcx,
}

/// Requested bolt-ring specification recorded verbatim before any solver discretization.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RequestedBoltRing {
    pub ring_index: usize,
    pub name: String,
    pub bolt_count: usize,
    pub bolt_circle_dia_mm: f64,
    pub bolt_circle_radius_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shank_diameter_mm: Option<f64>,
    pub preload_per_bolt_n: f64,
    pub bolt_stiffness_n_per_mm: f64,
    pub flange_stiffness_n_per_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flange_plane_y_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clamped_length_mm: Option<f64>,
    pub has_verified_provenance: bool,
    pub has_geometry_binding: bool,
}

/// Effective bolt-ring parameters actually realized by the 1D solver or CalculiX B31 exporter.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EffectiveBoltRing {
    pub ring_index: usize,
    pub name: String,
    pub effective_bolt_count: usize,
    pub effective_radius_mean_mm: f64,
    pub effective_radius_min_mm: f64,
    pub effective_radius_max_mm: f64,
    pub max_radial_error_mm: f64,
    pub max_axial_error_mm: f64,
    pub effective_shank_diameter_mm: f64,
    pub effective_preload_per_bolt_n: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub effective_bolt_length_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub effective_flange_plane_y_mm: Option<f64>,
    pub used_proxy_bolt_length: bool,
    pub used_proxy_flange_plane: bool,
    pub used_proxy_part_material: bool,
    pub used_proxy_shank_diameter: bool,
}

/// Itemized requested-vs-effective discrepancy recorded by the shared load contract.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LoadContractDiscrepancy {
    pub code: String,
    pub scope: LoadContractScope,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ring_index: Option<usize>,
    pub field: String,
    pub requested: String,
    pub effective: String,
    pub blocks_release: bool,
    pub unsupported: bool,
    pub message: String,
}

/// Shared typed load-contract audit embedded in both [`ToleranceScanReport`] and
/// [`CalculixExportReport`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct LoadContractAudit {
    pub status: LoadContractStatus,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scope: Option<LoadContractScope>,
    pub unit_system: String,
    pub release_grade_ready: bool,
    /// `true` ONLY when all discrete and load specification parameters match verbatim with ZERO
    /// clamping/truncation: exact ring count, exact `bolt_count`, exact `*CLOAD` preload force,
    /// exact shank diameter, exact material `E`, exact clamped length, exact operating loads,
    /// canonical SI units (`mm-N-MPa-tonne-s`), verified fastener provenance, and verified operating envelope.
    #[serde(default)]
    pub exact_load_spec_match: bool,
    /// Aggregate placement classification across all bolt rings (`ExactCoincident`,
    /// `BoundedHoleRimSnap`, or `UnverifiedOrOutOfTolerance`).
    #[serde(default)]
    pub placement_match: PlacementMatchKind,
    #[serde(default)]
    pub requested_rings: Vec<RequestedBoltRing>,
    #[serde(default)]
    pub effective_rings: Vec<EffectiveBoltRing>,
    /// Per-ring geometric mesh-node placement & physical lever-arm sensitivity audits.
    #[serde(default)]
    pub placement_audits: Vec<PlacementToleranceAudit>,
    #[serde(default)]
    pub discrepancies: Vec<LoadContractDiscrepancy>,
    #[serde(default)]
    pub proxy_caveats: Vec<String>,
}

impl LoadContractAudit {
    /// Returns `true` ONLY when:
    /// - `status` is [`LoadContractStatus::ExactMatch`] or
    ///   [`LoadContractStatus::ExactLoadWithinPlacementTolerance`],
    /// - `release_grade_ready` is `true`,
    /// - `exact_load_spec_match` is `true` (ZERO count/preload/shank/load clamping),
    /// - zero discrepancies block release,
    /// - every bolt ring has a valid, CAD hole-rim verified [`PlacementToleranceAudit`] within
    ///   declared radial/axial snap tolerances and within the physical lever-arm sensitivity cap
    ///   (`<= 2.0%`), and
    /// - `ExactMatch` additionally satisfies `max_radial_snap_error_mm <= 1e-6 mm` and
    ///   `max_axial_snap_error_mm <= 1e-6 mm` on every ring.
    pub fn is_release_grade_ready(&self) -> bool {
        if !self.release_grade_ready
            || !self.exact_load_spec_match
            || self.discrepancies.iter().any(|d| d.blocks_release)
            || self.requested_rings.is_empty()
            || self.placement_audits.len() != self.requested_rings.len()
        {
            return false;
        }
        if !self
            .placement_audits
            .iter()
            .all(PlacementToleranceAudit::is_release_grade_valid)
        {
            return false;
        }
        match self.status {
            LoadContractStatus::ExactMatch => {
                self.placement_match == PlacementMatchKind::ExactCoincident
                    && self
                        .placement_audits
                        .iter()
                        .all(|pa| pa.placement_kind == PlacementMatchKind::ExactCoincident)
            }
            LoadContractStatus::ExactLoadWithinPlacementTolerance => {
                self.placement_match == PlacementMatchKind::BoundedHoleRimSnap
                    && self
                        .placement_audits
                        .iter()
                        .any(|pa| pa.placement_kind == PlacementMatchKind::BoundedHoleRimSnap)
            }
            LoadContractStatus::ExploratoryWithDiscrepancies
            | LoadContractStatus::BlockedUnsupported => false,
        }
    }

    /// Returns formatted blocking discrepancy messages in deterministic order.
    pub fn blocking_messages(&self) -> Vec<String> {
        self.discrepancies
            .iter()
            .filter(|d| d.blocks_release)
            .map(|d| d.message.clone())
            .collect()
    }

    fn finalize_status(&mut self) {
        let no_non_placement_discrepancies = !self
            .discrepancies
            .iter()
            .any(|d| d.code != LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE);

        let all_rings_exact_spec = !self.requested_rings.is_empty()
            && self.effective_rings.len() == self.requested_rings.len()
            && self.unit_system == VERIFIED_LOAD_UNIT_SYSTEM
            && self
                .requested_rings
                .iter()
                .zip(self.effective_rings.iter())
                .all(|(req, eff)| {
                    req.has_verified_provenance
                        && req.has_geometry_binding
                        && req.bolt_count >= 3
                        && eff.effective_bolt_count == req.bolt_count
                        && req.preload_per_bolt_n.is_finite()
                        && req.preload_per_bolt_n > 0.0
                        && eff.effective_preload_per_bolt_n.is_finite()
                        && (eff.effective_preload_per_bolt_n - req.preload_per_bolt_n).abs()
                            <= (1e-6 * req.preload_per_bolt_n.abs()).max(1e-3)
                        && !eff.used_proxy_bolt_length
                        && !eff.used_proxy_flange_plane
                        && !eff.used_proxy_part_material
                        && !eff.used_proxy_shank_diameter
                        && req
                            .shank_diameter_mm
                            .is_some_and(|d| (eff.effective_shank_diameter_mm - d).abs() <= 1e-3)
                        && req.clamped_length_mm.is_some_and(|l| {
                            eff.effective_bolt_length_mm
                                .is_some_and(|el| (el - l).abs() <= 1e-3)
                        })
                });

        self.exact_load_spec_match = no_non_placement_discrepancies && all_rings_exact_spec;

        let has_placement_discrepancy = self
            .discrepancies
            .iter()
            .any(|d| d.code == LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE && d.blocks_release);
        let all_placements_valid = !has_placement_discrepancy
            && !self.requested_rings.is_empty()
            && self.placement_audits.len() == self.requested_rings.len()
            && self
                .placement_audits
                .iter()
                .all(PlacementToleranceAudit::is_release_grade_valid);

        self.placement_match = if !all_placements_valid {
            PlacementMatchKind::UnverifiedOrOutOfTolerance
        } else if self
            .placement_audits
            .iter()
            .all(|pa| pa.placement_kind == PlacementMatchKind::ExactCoincident)
        {
            PlacementMatchKind::ExactCoincident
        } else {
            PlacementMatchKind::BoundedHoleRimSnap
        };

        if self.discrepancies.iter().any(|d| d.unsupported) {
            self.status = LoadContractStatus::BlockedUnsupported;
            self.release_grade_ready = false;
        } else if self.discrepancies.iter().any(|d| d.blocks_release) {
            self.status = LoadContractStatus::ExploratoryWithDiscrepancies;
            self.release_grade_ready = false;
        } else if !self.exact_load_spec_match
            || self.placement_match == PlacementMatchKind::UnverifiedOrOutOfTolerance
        {
            self.status = LoadContractStatus::BlockedUnsupported;
            self.release_grade_ready = false;
        } else if self.placement_match == PlacementMatchKind::ExactCoincident {
            self.status = LoadContractStatus::ExactMatch;
            self.release_grade_ready = true;
        } else {
            self.status = LoadContractStatus::ExactLoadWithinPlacementTolerance;
            self.release_grade_ready = true;
        }
    }
}

/// Parsed `*BEAM SECTION` record reconstructed directly from a generated CalculiX `.inp` deck.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParsedB31BeamSection {
    pub elset: String,
    pub material: String,
    pub section_type: String,
    pub side_a_mm: f64,
    pub side_b_mm: f64,
    pub area_mm2: f64,
    pub equivalent_shank_dia_mm: f64,
}

/// Individual 1D `B31` pre-tensioned bolt reconstructed purely from a generated `.inp` deck.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParsedB31Bolt {
    pub upper_elem_id: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_elem_id: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bot_node_id: Option<usize>,
    pub mid_node_id: usize,
    pub top_node_id: usize,
    pub ctrl_node_id: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub coupled_solid_node_id: Option<usize>,
    pub head_pos_mm: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base_pos_mm: Option<[f64; 3]>,
    /// Radial coordinate `hypot(head_x - cx, head_z - cz)` reconstructed from generated `*NODE` coords.
    pub radius_mm: f64,
    pub bolt_length_mm: f64,
    pub equivalent_shank_dia_mm: f64,
    pub beam_material: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cload_preload_n: Option<f64>,
    pub pretension_normal: [f64; 3],
}

/// Reconstructed geometric bolt ring clustered directly from parsed `.inp` `B31` bolts.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParsedB31Ring {
    pub ring_index: usize,
    pub bolt_count: usize,
    pub mean_radius_mm: f64,
    pub min_radius_mm: f64,
    pub max_radius_mm: f64,
    pub mean_head_y_mm: f64,
    pub mean_bolt_length_mm: f64,
    pub mean_equivalent_shank_dia_mm: f64,
    pub mean_cload_preload_n: f64,
    pub min_cload_preload_n: f64,
    pub max_cload_preload_n: f64,
}

/// Deterministic parse summary of the ACTUALLY GENERATED CalculiX `.inp` `B31` pretension deck.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct ParsedCcxB31Deck {
    pub solid_node_count: usize,
    pub solid_axis_center_xz: [f64; 2],
    pub solid_r_min_mm: f64,
    pub solid_r_max_mm: f64,
    pub b31_element_count: usize,
    pub pretension_section_count: usize,
    pub step1_pretension_cload_count: usize,
    pub step2_pretension_locked: bool,
    #[serde(default)]
    pub beam_sections: Vec<ParsedB31BeamSection>,
    #[serde(default)]
    pub bolts: Vec<ParsedB31Bolt>,
    #[serde(default)]
    pub rings: Vec<ParsedB31Ring>,
    #[serde(default)]
    pub parse_errors: Vec<String>,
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
    /// Explicit provenance distinguishing release-grade verified fastener specifications from
    /// unverified/exploratory nominal-bore estimates. Deserializing legacy JSON without this field
    /// defaults fail-closed to [`FastenerSpecProvenance::UnknownExploratory`].
    #[serde(default = "default_unverified_fastener_provenance")]
    pub provenance: FastenerSpecProvenance,
    /// Explicit CAD geometry, flange interface, and mesh-tolerance binding proof.
    /// Deserializing legacy JSON without this field defaults fail-closed to `None`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry_binding: Option<BoltGeometryBinding>,
}

impl BoltPreloadSpec {
    /// Constructs an ISO 261/DIN 13 + ISO 898-1 + VDI 2230 [`BoltPreloadSpec`] with verified
    /// thread, strength class, and structural interface role.
    ///
    /// Note: release-grade validation ALSO requires a verified [`BoltGeometryBinding`] (attach via
    /// [`Self::with_geometry_binding`] or construct directly with [`Self::explicit_verified_bound`])
    /// so radius, hole diameter, hole count, flange plane, and clamped length are bound to real CAD
    /// geometry end-to-end.
    pub fn explicit_verified(
        name: impl Into<String>,
        bolt_count: usize,
        bolt_circle_dia_mm: f64,
        thread_designation: &str,
        strength_class: &str,
        interface_role: impl Into<String>,
        flange_stiffness_n_per_mm: f64,
    ) -> Result<Self, String> {
        if bolt_count < 3 {
            return Err(format!(
                "Bolted flange ring requires at least 3 bolts, got {bolt_count}"
            ));
        }
        if bolt_count > MAX_SUPPORTED_BOLTS_PER_RING {
            return Err(format!(
                "Bolted flange ring bolt_count={bolt_count} exceeds MAX_SUPPORTED_BOLTS_PER_RING ({MAX_SUPPORTED_BOLTS_PER_RING})"
            ));
        }
        if !bolt_circle_dia_mm.is_finite() || bolt_circle_dia_mm <= 0.0 {
            return Err(format!(
                "Invalid bolt_circle_dia_mm ({bolt_circle_dia_mm}); must be finite and > 0"
            ));
        }
        if !flange_stiffness_n_per_mm.is_finite() || flange_stiffness_n_per_mm <= 0.0 {
            return Err(format!(
                "Invalid flange_stiffness_n_per_mm ({flange_stiffness_n_per_mm}); must be finite and > 0"
            ));
        }
        let role_str = interface_role.into();
        if role_str.trim().is_empty() {
            return Err(
                "Explicit verified fastener specification requires a non-empty structural interface_role"
                    .into(),
            );
        }
        let vdi = compute_vdi2230_verified_preload_n(thread_designation, strength_class)?;
        Ok(Self {
            name: name.into(),
            bolt_count,
            bolt_size_label: format!("{} {}", vdi.thread_designation, vdi.strength_class),
            bolt_circle_dia_mm,
            preload_per_bolt_n: vdi.min_assembly_preload_n,
            bolt_stiffness_n_per_mm: vdi.estimated_bolt_stiffness_n_per_mm,
            flange_stiffness_n_per_mm,
            provenance: FastenerSpecProvenance::ExplicitVerified {
                thread_designation: vdi.thread_designation,
                pitch_mm: vdi.pitch_mm,
                strength_class: vdi.strength_class,
                interface_role: role_str,
            },
            geometry_binding: None,
        })
    }

    /// Attaches and validates a [`BoltGeometryBinding`] against this fastener specification,
    /// updating `bolt_stiffness_n_per_mm` to use the verified CAD `clamped_length_mm` and
    /// `bolt_youngs_modulus_mpa` rather than the `3 * d` proxy length.
    pub fn with_geometry_binding(mut self, binding: BoltGeometryBinding) -> Result<Self, String> {
        let vdi = match &self.provenance {
            FastenerSpecProvenance::ExplicitVerified {
                thread_designation,
                strength_class,
                ..
            } => compute_vdi2230_verified_preload_n(thread_designation, strength_class)?,
            FastenerSpecProvenance::UnknownExploratory { .. } => {
                return Err(
                    "Cannot attach release-grade BoltGeometryBinding to an UnknownExploratory fastener"
                        .into(),
                );
            }
        };
        if binding.clamped_length_mm.is_finite()
            && binding.clamped_length_mm > 0.0
            && binding.bolt_youngs_modulus_mpa.is_finite()
            && binding.bolt_youngs_modulus_mpa > 0.0
        {
            self.bolt_stiffness_n_per_mm =
                binding.bolt_youngs_modulus_mpa * vdi.stress_area_mm2 / binding.clamped_length_mm;
        }
        let errs = validate_bolt_geometry_binding_discrepancies(0, &self, &binding, Some(&vdi));
        if !errs.is_empty() {
            return Err(errs
                .into_iter()
                .map(|d| d.message)
                .collect::<Vec<_>>()
                .join(" | "));
        }
        self.geometry_binding = Some(binding);
        Ok(self)
    }

    /// Constructs a release-grade verified [`BoltPreloadSpec`] with full ISO 261/ISO 898-1/VDI 2230
    /// fastener provenance AND verified [`BoltGeometryBinding`].
    #[allow(clippy::too_many_arguments)]
    pub fn explicit_verified_bound(
        name: impl Into<String>,
        bolt_count: usize,
        bolt_circle_dia_mm: f64,
        thread_designation: &str,
        strength_class: &str,
        interface_role: impl Into<String>,
        flange_stiffness_n_per_mm: f64,
        binding: BoltGeometryBinding,
    ) -> Result<Self, String> {
        Self::explicit_verified(
            name,
            bolt_count,
            bolt_circle_dia_mm,
            thread_designation,
            strength_class,
            interface_role,
            flange_stiffness_n_per_mm,
        )?
        .with_geometry_binding(binding)
    }

    /// Constructs an explicitly unverified exploratory [`BoltPreloadSpec`] from a plain unthreaded
    /// nominal bore diameter without ever promoting it to a release-grade bolt size or preload.
    pub fn unknown_from_nominal_hole(
        name: impl Into<String>,
        bolt_count: usize,
        bolt_circle_dia_mm: f64,
        nominal_hole_dia_mm: f64,
    ) -> Self {
        let provenance = classify_nominal_hole_diameter_mm(nominal_hole_dia_mm);
        let bolt_size_label = match &provenance {
            FastenerSpecProvenance::UnknownExploratory {
                candidate_interpretations,
                ..
            } => format_unknown_exploratory_bolt_label(
                nominal_hole_dia_mm,
                candidate_interpretations,
            ),
            FastenerSpecProvenance::ExplicitVerified { .. } => {
                "UNKNOWN (unverified nominal hole)".into()
            }
        };
        Self {
            name: name.into(),
            bolt_count,
            bolt_size_label,
            bolt_circle_dia_mm,
            preload_per_bolt_n: UNVERIFIED_EXPLORATORY_SCREENING_PRELOAD_N,
            bolt_stiffness_n_per_mm: 450_000.0,
            flange_stiffness_n_per_mm: 1_800_000.0,
            provenance,
            geometry_binding: None,
        }
    }

    /// Returns `true` ONLY when this bolt specification carries [`FastenerSpecProvenance::ExplicitVerified`],
    /// a verified [`BoltGeometryBinding`], AND passes all structural/geometric consistency checks.
    pub fn is_release_grade_verified(&self) -> bool {
        validate_single_bolt_release_readiness(0, self).is_empty()
    }
}

impl Default for BoltPreloadSpec {
    fn default() -> Self {
        Self {
            name: "Spindelflansch DIN 912 M10 12.9 (Demo-Vorlage)".into(),
            bolt_count: 6,
            bolt_size_label: "M10 12.9".into(),
            bolt_circle_dia_mm: 112.0,
            preload_per_bolt_n: 32_000.0,
            bolt_stiffness_n_per_mm: 450_000.0,
            flange_stiffness_n_per_mm: 1_800_000.0,
            provenance: FastenerSpecProvenance::UnknownExploratory {
                nominal_hole_dia_mm: 0.0,
                candidate_interpretations: Vec::new(),
                reason: "Synthetic BoltPreloadSpec::default() template without identified CAD hole or verified BoltGeometryBinding; exploratory screening only.".into(),
            },
            geometry_binding: None,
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
    /// Operating load envelope & unit-system provenance. Defaults fail-closed to
    /// [`LoadCaseProvenance::SyntheticDemoDefault`] so synthetic/demo defaults can NEVER pass
    /// release-grade validation.
    #[serde(default = "default_synthetic_load_case_provenance")]
    pub load_case_provenance: LoadCaseProvenance,
}

impl ScanLoadCase {
    /// Marks this [`ScanLoadCase`] with an explicit verified engineering operating envelope and
    /// canonical `mm-N-MPa-tonne-s` unit system after validating non-empty metadata.
    pub fn with_verified_operating_envelope(
        mut self,
        load_case_id: impl Into<String>,
        specification_ref: impl Into<String>,
    ) -> Result<Self, String> {
        let id = load_case_id.into();
        let spec_ref = specification_ref.into();
        if id.trim().is_empty() {
            return Err("VerifiedOperatingEnvelope requires a non-empty load_case_id".into());
        }
        if spec_ref.trim().is_empty() {
            return Err("VerifiedOperatingEnvelope requires a non-empty specification_ref".into());
        }
        self.load_case_provenance = LoadCaseProvenance::VerifiedOperatingEnvelope {
            load_case_id: id,
            specification_ref: spec_ref,
            unit_system: VERIFIED_LOAD_UNIT_SYSTEM.to_string(),
        };
        Ok(self)
    }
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
            load_case_provenance: default_synthetic_load_case_provenance(),
        }
    }
}

/// Diagnostic code emitted when a tolerance scan relies on exploratory chuck template defaults
/// rather than CAD-bound PMI / ISO 286 / assembly constraints.
pub const TOLERANCE_SPEC_EXPLORATORY_DEFAULT_CODE: &str = "TOLERANCE_SPEC_EXPLORATORY_DEFAULT";

/// Diagnostic code emitted when a tolerance specification lacks a concrete CAD target binding
/// (`UnknownUnbound`) or its target binding cannot be resolved uniquely.
pub const TOLERANCE_SPEC_UNBOUND_CODE: &str = "TOLERANCE_SPEC_UNBOUND";

/// Diagnostic code emitted when multiple tolerance specs share conflicting/duplicate `spec_id`
/// or bind ambiguously to overlapping CAD targets.
pub const TOLERANCE_SPEC_AMBIGUOUS_BINDING_CODE: &str = "TOLERANCE_SPEC_AMBIGUOUS_BINDING";

/// Diagnostic code emitted when a tolerance spec uses an unsupported, missing, or physically
/// incompatible engineering unit.
pub const TOLERANCE_SPEC_UNIT_INVALID_CODE: &str = "TOLERANCE_SPEC_UNIT_INVALID";

/// Diagnostic code emitted when a tolerance spec is an explicit manual override (kept verbatim
/// during scans, but distinct from CAD-bound PMI/ISO 286/assembly provenance).
pub const TOLERANCE_SPEC_MANUAL_OVERRIDE_CODE: &str = "TOLERANCE_SPEC_MANUAL_OVERRIDE";

/// Diagnostic code emitted when a claimed `face_id` is 0 or does not exist in live `build.mesh.faces`
/// (e.g. `face_id = 999999` on a 25-face part).
pub const TOLERANCE_TARGET_INVALID_FACE_ID_CODE: &str = "TOLERANCE_TARGET_INVALID_FACE_ID";

/// Diagnostic code emitted when a claimed `tnp_face_key` is missing, deleted, ambiguously split,
/// or resolves to a face absent from live `build.mesh.faces`.
pub const TOLERANCE_TARGET_STALE_TNP_CODE: &str = "TOLERANCE_TARGET_STALE_TNP";

/// Diagnostic code emitted when `tnp_face_key` resolves to a different live face ID than an
/// explicitly supplied `face_id` or PMI entity face reference (renumbered face mismatch).
pub const TOLERANCE_TARGET_FACE_MISMATCH_CODE: &str = "TOLERANCE_TARGET_FACE_MISMATCH";

/// Diagnostic code emitted when a claimed `feature_id` does not exist or is suppressed in live
/// `doc.features`.
pub const TOLERANCE_TARGET_INVALID_FEATURE_ID_CODE: &str = "TOLERANCE_TARGET_INVALID_FEATURE_ID";

/// Diagnostic code emitted when a claimed `pmi_gdt_index` or `pmi_dimension_entity_id` does not
/// exist uniquely in live `doc.pmi_gdt` / `doc.pmi_dimensions` or has partial member loss.
pub const TOLERANCE_TARGET_INVALID_PMI_REF_CODE: &str = "TOLERANCE_TARGET_INVALID_PMI_REF";

/// Diagnostic code emitted when a target `part_id` does not match the active live `PartDocument`.
pub const TOLERANCE_TARGET_PART_MISMATCH_CODE: &str = "TOLERANCE_TARGET_PART_MISMATCH";

/// Diagnostic code emitted when a live B-Rep solid/mesh is unavailable so a CAD target binding
/// cannot be verified against live geometry.
pub const TOLERANCE_TARGET_NO_LIVE_MODEL_CODE: &str = "TOLERANCE_TARGET_NO_LIVE_MODEL";

/// Diagnostic code emitted when a tolerance scan or 3D Monte-Carlo run is rejected fail-closed
/// because the part or assembly has no valid positive-volume finite 3D solid geometry.
pub const TOLERANCE_GEOMETRY_INVALID_CODE: &str = "TOLERANCE_GEOMETRY_INVALID";

/// Default production capability floor (`Cpk >= 1.33`) for part-bound 3D Monte-Carlo evaluations.
pub const DEFAULT_MIN_REQUIRED_CPK_PRODUCTION: f64 = 1.33;

fn default_true_for_legacy_scan_report() -> bool {
    true
}

/// Stable, unambiguous CAD target binding for a manufacturing tolerance specification.
/// Replaces fragile display-name substring heuristics across parts, assemblies, and optimizer runs.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct ToleranceBindingTarget {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spec_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub case_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub component_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feature_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub face_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tnp_face_key: Option<crate::tnp::TnpFaceKey>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pmi_dimension_entity_id: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pmi_gdt_index: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assembly_mate_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub iso286_designation: Option<String>,
}

impl ToleranceBindingTarget {
    /// Syntactic presence check ONLY: returns `true` when at least one non-zero CAD geometry/mate
    /// reference is populated (never relying on display names alone).
    ///
    /// NOTE: This does NOT verify that the referenced face/TNP/feature/PMI actually exists in the
    /// live B-Rep model! Authoritative live validation MUST call
    /// [`validate_binding_target_against_live_model`].
    pub fn has_concrete_cad_target(&self) -> bool {
        let has_valid_face_id = self.face_id.is_some_and(|id| id > 0);
        let has_valid_feature_id = self.feature_id.is_some_and(|id| id > 0);
        let has_geom = has_valid_face_id || self.tnp_face_key.is_some() || has_valid_feature_id;
        let has_pmi_with_geom =
            (self.pmi_dimension_entity_id.is_some() || self.pmi_gdt_index.is_some()) && has_geom;
        has_pmi_with_geom || self.assembly_mate_id.is_some_and(|id| id > 0) || has_geom
    }

    /// Deterministic human-readable target summary for diagnostics and audit trails.
    pub fn canonical_summary(&self) -> String {
        let mut parts: Vec<String> = Vec::new();
        if let Some(ref p) = self.part_id {
            parts.push(format!("part={p}"));
        }
        if let Some(cid) = self.component_id {
            parts.push(format!("comp=#{cid}"));
        }
        if let Some(fid) = self.feature_id {
            parts.push(format!("feat=F{fid}"));
        }
        if let Some(face) = self.face_id {
            parts.push(format!("face=#{face}"));
        }
        if self.tnp_face_key.is_some() {
            parts.push("tnp=bound".to_string());
        }
        if let Some(eid) = self.pmi_dimension_entity_id {
            parts.push(format!("pmi_dim=#{eid}"));
        }
        if let Some(gi) = self.pmi_gdt_index {
            parts.push(format!("pmi_gdt=[{gi}]"));
        }
        if let Some(mid) = self.assembly_mate_id {
            parts.push(format!("mate=#{mid}"));
        }
        if let Some(ref iso) = self.iso286_designation {
            parts.push(format!("iso286={iso}"));
        }
        if parts.is_empty() {
            "<unbound>".to_string()
        } else {
            parts.join(",")
        }
    }
}

/// Authoritative live-model validation status for a [`ToleranceBindingTarget`] verified against
/// the rebuilt B-Rep faces, [`crate::tnp::TnpRegistry`], feature tree, and PMI tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ToleranceTargetValidationStatus {
    /// Target resolved unambiguously and verified against live B-Rep faces, TNP, features, and PMI.
    BoundVerified,
    /// Target lacks any concrete CAD entity reference.
    Unbound,
    /// Target `part_id` does not match the active live `PartDocument`.
    PartMismatch,
    /// Target `face_id` is 0 or does not exist in live `build.mesh.faces` (e.g. `999999` on 25-face part).
    InvalidFaceId,
    /// Target `tnp_face_key` is deleted/missing/ambiguously split in live `TnpRegistry` or resolves
    /// to a face missing from live `build.mesh.faces`.
    StaleOrUnresolvedTnp,
    /// `tnp_face_key` resolved to a different live face ID than `face_id` or the referenced PMI entity.
    RenumberedFaceMismatch,
    /// Target `feature_id` does not exist or is suppressed in live `doc.features`.
    InvalidFeatureId,
    /// Target `pmi_gdt_index` or `pmi_dimension_entity_id` is missing, ambiguous, or has partial loss.
    InvalidPmiReference,
    /// Live B-Rep solid/mesh is unavailable so target binding cannot be verified.
    NotVerifiedNoLiveModel,
}

impl ToleranceTargetValidationStatus {
    /// Returns `true` ONLY when every supplied reference verified cleanly against the live model.
    pub fn is_bound_verified(self) -> bool {
        matches!(self, Self::BoundVerified)
    }

    /// Returns the standardized fail-closed diagnostic code for any non-verified status.
    pub fn diagnostic_code(self) -> Option<&'static str> {
        match self {
            Self::BoundVerified => None,
            Self::Unbound => Some(TOLERANCE_SPEC_UNBOUND_CODE),
            Self::PartMismatch => Some(TOLERANCE_TARGET_PART_MISMATCH_CODE),
            Self::InvalidFaceId => Some(TOLERANCE_TARGET_INVALID_FACE_ID_CODE),
            Self::StaleOrUnresolvedTnp => Some(TOLERANCE_TARGET_STALE_TNP_CODE),
            Self::RenumberedFaceMismatch => Some(TOLERANCE_TARGET_FACE_MISMATCH_CODE),
            Self::InvalidFeatureId => Some(TOLERANCE_TARGET_INVALID_FEATURE_ID_CODE),
            Self::InvalidPmiReference => Some(TOLERANCE_TARGET_INVALID_PMI_REF_CODE),
            Self::NotVerifiedNoLiveModel => Some(TOLERANCE_TARGET_NO_LIVE_MODEL_CODE),
        }
    }
}

/// Detailed live-model verification report for a single [`ToleranceBindingTarget`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ToleranceTargetBindingReport {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spec_id: Option<String>,
    #[serde(default)]
    pub spec_name: String,
    pub status: ToleranceTargetValidationStatus,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resolved_face_id: Option<u32>,
    #[serde(default)]
    pub live_face_count: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diagnostic_code: Option<String>,
    pub detail: String,
}

impl ToleranceTargetBindingReport {
    pub fn is_bound_verified(&self) -> bool {
        self.status.is_bound_verified()
    }
}

/// Authoritatively validates a [`ToleranceBindingTarget`] against a live rebuilt [`PartDocument`],
/// its live [`crate::eval::RebuildOutput`] (`mesh.faces`), and its live [`crate::tnp::TnpRegistry`].
///
/// Reuses C19B2 `TnpRegistry::resolve_face_with_policy(..., TnpResolutionPolicy::ExactOne)` fail-closed
/// semantics (ZERO silent fallback on deleted/split TNP keys, ZERO acceptance of out-of-range
/// `face_id` such as `999999` on a 25-face part, and strict verification of `feature_id`,
/// `pmi_gdt_index`, and `pmi_dimension_entity_id`).
pub fn validate_binding_target_against_live_model(
    target: &ToleranceBindingTarget,
    doc: &PartDocument,
    build: &crate::eval::RebuildOutput,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
) -> ToleranceTargetBindingReport {
    let reg = tnp_registry.unwrap_or(&build.tnp_registry);
    let live_face_count = build.mesh.faces.len();
    let live_has_face =
        |fid: u32| -> bool { fid > 0 && build.mesh.faces.iter().any(|f| f.id == fid) };
    let make_report = |status: ToleranceTargetValidationStatus,
                       resolved_face_id: Option<u32>,
                       detail: String| ToleranceTargetBindingReport {
        spec_id: target.spec_id.clone(),
        spec_name: String::new(),
        status,
        resolved_face_id,
        live_face_count,
        diagnostic_code: status.diagnostic_code().map(str::to_string),
        detail,
    };

    if build.solid.is_none() || live_face_count == 0 {
        return make_report(
            ToleranceTargetValidationStatus::NotVerifiedNoLiveModel,
            None,
            format!(
                "Kein lebender B-Rep-Festkoerper/Mesh fuer '{}' vorhanden (live_face_count={live_face_count}) — Ziel {} nicht verifizierbar.",
                doc.name,
                target.canonical_summary()
            ),
        );
    }

    if !target.has_concrete_cad_target() {
        return make_report(
            ToleranceTargetValidationStatus::Unbound,
            None,
            format!(
                "Keine konkrete CAD-Zielreferenz (Face/TNP/Feature/Mate) vorhanden: {}.",
                target.canonical_summary()
            ),
        );
    }

    if let Some(ref pid) = target.part_id {
        let p_trim = pid.trim();
        if !p_trim.is_empty() && p_trim != doc.name {
            return make_report(
                ToleranceTargetValidationStatus::PartMismatch,
                None,
                format!(
                    "Ziel-Part '{p_trim}' stimmt nicht mit aktivem Bauteil '{}' ueberein.",
                    doc.name
                ),
            );
        }
    }

    let mut resolved_face_id: Option<u32> = None;

    // 1. TNP face key takes strict priority (Cycle 19B2 ExactOne fail-closed law)
    if let Some(ref tk) = target.tnp_face_key {
        match reg.resolve_face_with_policy(tk, crate::tnp::TnpResolutionPolicy::ExactOne) {
            crate::tnp::TnpResolutionOutcome::Resolved(hits) if hits.len() == 1 => {
                let tnp_fid = hits[0];
                if !live_has_face(tnp_fid) {
                    return make_report(
                        ToleranceTargetValidationStatus::StaleOrUnresolvedTnp,
                        None,
                        format!(
                            "TNP-Schluessel {tk} loest auf Flaeche F#{tnp_fid} auf, die im lebenden B-Rep ({live_face_count} Flaechen) nicht existiert."
                        ),
                    );
                }
                if let Some(req_fid) = target.face_id {
                    if !live_has_face(req_fid) {
                        return make_report(
                            ToleranceTargetValidationStatus::InvalidFaceId,
                            None,
                            format!(
                                "Angegebene face_id=#{req_fid} existiert nicht im lebenden B-Rep '{}' ({live_face_count} Flaechen; TNP {tk} -> F#{tnp_fid}).",
                                doc.name
                            ),
                        );
                    }
                    if req_fid != tnp_fid {
                        return make_report(
                            ToleranceTargetValidationStatus::RenumberedFaceMismatch,
                            None,
                            format!(
                                "Umnummerierte Flaechen-Diskrepanz: TNP {tk} loest auf F#{tnp_fid} auf, aber target.face_id=#{req_fid}."
                            ),
                        );
                    }
                }
                resolved_face_id = Some(tnp_fid);
            }
            crate::tnp::TnpResolutionOutcome::AmbiguousSplit(hits) => {
                return make_report(
                    ToleranceTargetValidationStatus::StaleOrUnresolvedTnp,
                    None,
                    format!(
                        "TNP-Schluessel {tk} ist im lebenden Modell mehrdeutig aufgespalten ({hits:?}) — Fail-Closed (kein stiller Fallback)."
                    ),
                );
            }
            crate::tnp::TnpResolutionOutcome::Missing
            | crate::tnp::TnpResolutionOutcome::Resolved(_) => {
                return make_report(
                    ToleranceTargetValidationStatus::StaleOrUnresolvedTnp,
                    None,
                    format!(
                        "TNP-Schluessel {tk} fehlt oder wurde im lebenden Modell '{}' geloescht — Fail-Closed (kein stiller Fallback).",
                        doc.name
                    ),
                );
            }
        }
    } else if let Some(req_fid) = target.face_id {
        if !live_has_face(req_fid) {
            return make_report(
                ToleranceTargetValidationStatus::InvalidFaceId,
                None,
                format!(
                    "Angegebene face_id=#{req_fid} existiert nicht im lebenden B-Rep '{}' ({live_face_count} Flaechen).",
                    doc.name
                ),
            );
        }
        resolved_face_id = Some(req_fid);
    }

    // 2. Live feature_id verification (must exist and not be suppressed)
    if let Some(feat_id) = target.feature_id {
        match doc.features.iter().find(|f| f.id == feat_id) {
            None => {
                return make_report(
                    ToleranceTargetValidationStatus::InvalidFeatureId,
                    None,
                    format!(
                        "Angegebene feature_id=F{feat_id} existiert nicht in doc.features von '{}' ({} Features).",
                        doc.name,
                        doc.features.len()
                    ),
                );
            }
            Some(feat) if feat.suppressed => {
                return make_report(
                    ToleranceTargetValidationStatus::InvalidFeatureId,
                    None,
                    format!(
                        "Angegebene feature_id=F{feat_id} ('{}') ist in '{}' unterdrueckt.",
                        feat.name, doc.name
                    ),
                );
            }
            Some(_) => {}
        }
    }

    // 3. Live PMI GD&T index verification
    if let Some(g_idx) = target.pmi_gdt_index {
        let Some(gdt) = doc.pmi_gdt.get(g_idx) else {
            return make_report(
                ToleranceTargetValidationStatus::InvalidPmiReference,
                None,
                format!(
                    "PMI-GD&T Index [{g_idx}] existiert nicht in '{}' (doc.pmi_gdt.len()={}).",
                    doc.name,
                    doc.pmi_gdt.len()
                ),
            );
        };
        if let Some(ref gdt_tnp) = gdt.tnp_face_key {
            match reg.resolve_face_with_policy(gdt_tnp, crate::tnp::TnpResolutionPolicy::ExactOne) {
                crate::tnp::TnpResolutionOutcome::Resolved(hits) if hits.len() == 1 => {
                    let gf = hits[0];
                    if !live_has_face(gf) {
                        return make_report(
                            ToleranceTargetValidationStatus::StaleOrUnresolvedTnp,
                            None,
                            format!(
                                "PMI-GD&T [{g_idx}] TNP {gdt_tnp} verweist auf fehlende lebende Flaeche F#{gf}."
                            ),
                        );
                    }
                    if let Some(rf) = resolved_face_id {
                        if rf != gf {
                            return make_report(
                                ToleranceTargetValidationStatus::RenumberedFaceMismatch,
                                None,
                                format!(
                                    "PMI-GD&T [{g_idx}] TNP {gdt_tnp} -> F#{gf} widerspricht Ziel-Flaeche F#{rf}."
                                ),
                            );
                        }
                    } else {
                        resolved_face_id = Some(gf);
                    }
                }
                _ => {
                    return make_report(
                        ToleranceTargetValidationStatus::StaleOrUnresolvedTnp,
                        None,
                        format!(
                            "PMI-GD&T [{g_idx}] TNP-Schluessel {gdt_tnp} im lebenden Modell nicht eindeutig aufloesbar."
                        ),
                    );
                }
            }
        }
        if let Some(gdt_fid) = gdt.target_face_id {
            if !live_has_face(gdt_fid) {
                return make_report(
                    ToleranceTargetValidationStatus::InvalidFaceId,
                    None,
                    format!(
                        "PMI-GD&T [{g_idx}] target_face_id=#{gdt_fid} existiert nicht im lebenden B-Rep ({live_face_count} Flaechen)."
                    ),
                );
            }
            if let Some(rf) = resolved_face_id {
                if rf != gdt_fid {
                    return make_report(
                        ToleranceTargetValidationStatus::RenumberedFaceMismatch,
                        None,
                        format!(
                            "PMI-GD&T [{g_idx}] target_face_id=#{gdt_fid} widerspricht aufgeloester Flaeche F#{rf}."
                        ),
                    );
                }
            } else {
                resolved_face_id = Some(gdt_fid);
            }
        }
    }

    // 4. Live PMI Dimension entity verification
    if let Some(eid) = target.pmi_dimension_entity_id {
        let matching: Vec<&crate::step_validation::HydratedStepDimension> = doc
            .pmi_dimensions
            .iter()
            .filter(|d| d.step_entity_id == eid)
            .collect();
        if matching.is_empty() {
            return make_report(
                ToleranceTargetValidationStatus::InvalidPmiReference,
                None,
                format!(
                    "PMI-Dimension #{eid} existiert nicht in '{}' (doc.pmi_dimensions.len()={}).",
                    doc.name,
                    doc.pmi_dimensions.len()
                ),
            );
        }
        if matching.len() > 1 {
            return make_report(
                ToleranceTargetValidationStatus::InvalidPmiReference,
                None,
                format!(
                    "PMI-Dimension #{eid} ist mehrdeutig ({} Eintraege) in '{}'.",
                    matching.len(),
                    doc.name
                ),
            );
        }
        let dim = matching[0];
        if dim.has_partial_member_loss() {
            return make_report(
                ToleranceTargetValidationStatus::InvalidPmiReference,
                None,
                format!(
                    "PMI-Dimension #{eid} hat unvollstaendige Flaechenbindung (partial member loss)."
                ),
            );
        }
        if let Some(ref dim_tnp) = dim.tnp_face_key {
            match reg.resolve_face_with_policy(dim_tnp, crate::tnp::TnpResolutionPolicy::ExactOne) {
                crate::tnp::TnpResolutionOutcome::Resolved(hits) if hits.len() == 1 => {
                    let df = hits[0];
                    if !live_has_face(df) {
                        return make_report(
                            ToleranceTargetValidationStatus::StaleOrUnresolvedTnp,
                            None,
                            format!(
                                "PMI-Dimension #{eid} TNP {dim_tnp} verweist auf fehlende lebende Flaeche F#{df}."
                            ),
                        );
                    }
                    if let Some(rf) = resolved_face_id {
                        if rf != df {
                            return make_report(
                                ToleranceTargetValidationStatus::RenumberedFaceMismatch,
                                None,
                                format!(
                                    "PMI-Dimension #{eid} TNP {dim_tnp} -> F#{df} widerspricht Ziel-Flaeche F#{rf}."
                                ),
                            );
                        }
                    } else {
                        resolved_face_id = Some(df);
                    }
                }
                _ => {
                    return make_report(
                        ToleranceTargetValidationStatus::StaleOrUnresolvedTnp,
                        None,
                        format!(
                            "PMI-Dimension #{eid} TNP-Schluessel {dim_tnp} im lebenden Modell nicht eindeutig aufloesbar."
                        ),
                    );
                }
            }
        }
        if let Some(dim_fid) = dim.target_face_id {
            if !live_has_face(dim_fid) {
                return make_report(
                    ToleranceTargetValidationStatus::InvalidFaceId,
                    None,
                    format!(
                        "PMI-Dimension #{eid} target_face_id=#{dim_fid} existiert nicht im lebenden B-Rep ({live_face_count} Flaechen)."
                    ),
                );
            }
            if let Some(rf) = resolved_face_id {
                if rf != dim_fid {
                    return make_report(
                        ToleranceTargetValidationStatus::RenumberedFaceMismatch,
                        None,
                        format!(
                            "PMI-Dimension #{eid} target_face_id=#{dim_fid} widerspricht aufgeloester Flaeche F#{rf}."
                        ),
                    );
                }
            } else {
                resolved_face_id = Some(dim_fid);
            }
        }
    }

    make_report(
        ToleranceTargetValidationStatus::BoundVerified,
        resolved_face_id,
        format!(
            "Live-CAD-Bindung verifiziert ({}, live_faces={live_face_count}, resolved_face={resolved_face_id:?}).",
            target.canonical_summary()
        ),
    )
}

/// Explicit provenance distinguishing CAD-bound tolerances from manual overrides, exploratory
/// chuck templates, and unbound/ambiguous inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum ToleranceSpecProvenance {
    BoundPmiDimension,
    BoundPmiGdt,
    BoundIso286Fit,
    BoundAssemblyConstraint,
    ExplicitManualOverride,
    ExploratoryTemplateDefault,
    #[default]
    UnknownUnbound,
}

impl ToleranceSpecProvenance {
    /// Returns `true` ONLY for real CAD-bound PMI / ISO 286 / assembly tolerance sources.
    pub fn is_cad_bound(self) -> bool {
        matches!(
            self,
            Self::BoundPmiDimension
                | Self::BoundPmiGdt
                | Self::BoundIso286Fit
                | Self::BoundAssemblyConstraint
        )
    }

    /// Returns `true` for CAD-bound tolerances OR explicit user-supplied manual overrides.
    pub fn is_explicit_or_bound(self) -> bool {
        self.is_cad_bound() || matches!(self, Self::ExplicitManualOverride)
    }

    pub fn label_de(self) -> &'static str {
        match self {
            Self::BoundPmiDimension => "Gebundene PMI-Masstoleranz",
            Self::BoundPmiGdt => "Gebundene PMI-Form-/Lagetoleranz (GD&T)",
            Self::BoundIso286Fit => "Gebundene ISO-286-Passung",
            Self::BoundAssemblyConstraint => "Gebundene Baugruppen-Bedingung",
            Self::ExplicitManualOverride => "Expliziter manueller Override",
            Self::ExploratoryTemplateDefault => "Explorative Standard-Vorlage (NICHT gebunden)",
            Self::UnknownUnbound => "Unbekannt / Ungebunden",
        }
    }
}

/// Persistent typed tolerance-binding record stored alongside `PartDocument::pmi_dimensions` and
/// `PartDocument::pmi_gdt` in `.hcad` / `.hcproj` files (`#[serde(default)]` backwards-compatible).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PmiToleranceBinding {
    pub spec_id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub case_id: Option<String>,
    pub display_name: String,
    pub category: ToleranceCategory,
    pub unit: String,
    #[serde(default)]
    pub provenance: ToleranceSpecProvenance,
    #[serde(default)]
    pub binding_target: ToleranceBindingTarget,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub candidate_wider_tol: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub estimated_cost_saving_pct: Option<f64>,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub provenance_note: String,
}

/// Content-addressed identity digest binding a [`ToleranceScanReport`] to the exact geometry
/// B-Rep SHA, tolerance specs, load case, sample count, Halton seed, active configuration, and
/// document revision so stale scans are detected immediately after any edit or reopen.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct ToleranceScanIdentity {
    pub scope: String,
    pub target_name: String,
    pub geometry_brep_sha256: String,
    pub tolerance_specs_sha256: String,
    pub load_case_sha256: String,
    pub sample_count: usize,
    pub halton_seed: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_configuration: Option<String>,
    pub revision_sha256: String,
    pub combined_identity_sha256: String,
}

/// Candidate manufacturing tolerance evaluated by the "Angst-Toleranzen" scanner.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToleranceParameterSpec {
    pub name: String,
    pub category: ToleranceCategory,
    pub unit: String,
    pub current_tol: f64,
    pub candidate_wider_tol: f64,
    pub current_machining_process: String,
    pub candidate_machining_process: String,
    pub estimated_cost_saving_pct: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spec_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub case_id: Option<String>,
    #[serde(default)]
    pub provenance: ToleranceSpecProvenance,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub binding_target: Option<ToleranceBindingTarget>,
}

impl Default for ToleranceParameterSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            category: ToleranceCategory::NonFunctionalPocket,
            unit: "mm".into(),
            current_tol: 0.01,
            candidate_wider_tol: 0.02,
            current_machining_process: String::new(),
            candidate_machining_process: String::new(),
            estimated_cost_saving_pct: 0.0,
            spec_id: None,
            case_id: None,
            provenance: ToleranceSpecProvenance::UnknownUnbound,
            binding_target: None,
        }
    }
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spec_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub case_id: Option<String>,
    #[serde(default)]
    pub provenance: ToleranceSpecProvenance,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub binding_target: Option<ToleranceBindingTarget>,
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
    /// `true` ONLY when every bolted joint in the scan carries an explicit, release-grade verified
    /// ISO thread + ISO 898-1 strength class + structural interface specification passing
    /// [`validate_tolerance_scan_release_readiness`]. Always `false` for unverified / inferred
    /// nominal-bore bolt circles.
    #[serde(default)]
    pub release_grade_fastener_verified: bool,
    /// Structured fastener specification & release-gate diagnostics (empty when verified;
    /// contains `FASTENER_SPEC_UNVERIFIED` / `AMBIGUOUS_HOLE_DIAMETER` / `LOAD_CONTRACT_*` codes when blocked).
    #[serde(default)]
    pub fastener_spec_diagnostics: Vec<String>,
    /// Shared typed requested-vs-effective load contract audit for the 1D analytical solver.
    #[serde(default)]
    pub load_contract: LoadContractAudit,
    /// Deterministic Halton quasi-Monte-Carlo index seed offset (`0` = canonical base sequence).
    #[serde(default)]
    pub halton_seed: u64,
    /// Content-addressed identity digest of the exact geometry/B-Rep, tolerance specs, load case,
    /// sample count/seed, and configuration/revision evaluated in this report.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scan_identity: Option<ToleranceScanIdentity>,
    /// `true` ONLY when every evaluated tolerance spec is authentically CAD-bound (PMI dimension,
    /// PMI GD&T, ISO 286 fit, or assembly constraint) with unambiguous target & valid explicit unit.
    #[serde(default)]
    pub all_tolerances_bound: bool,
    /// `true` ONLY when BOTH `all_tolerances_bound` AND `release_grade_fastener_verified` hold
    /// with zero tolerance-binding diagnostics. Always `false` for exploratory template defaults!
    #[serde(default)]
    pub release_grade_tolerance_verified: bool,
    /// Structured provenance & target-binding diagnostics for all evaluated tolerance specs.
    #[serde(default)]
    pub tolerance_binding_diagnostics: Vec<String>,
    /// `true` whenever fallback chuck template defaults (`ExploratoryTemplateDefault`) were used
    /// because no CAD-bound PMI tolerances existed (exploratory orientation only, never release-grade!).
    #[serde(default)]
    pub using_exploratory_template_defaults: bool,
    /// Exact count of evaluated tolerance specs that are authentically bound to CAD PMI / ISO 286 /
    /// assembly constraints (`0` when using fallback exploratory chuck template defaults).
    #[serde(default)]
    pub pmi_bound_spec_count: usize,
    /// Explicit warning banner emitted whenever exploratory template defaults are in use.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exploratory_template_warning: Option<String>,
    /// Authoritative live B-Rep / TNP / Feature / PMI target-binding verification reports
    /// populated whenever a live CAD model context is evaluated.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub target_binding_reports: Vec<ToleranceTargetBindingReport>,
    /// Target maximum P99 workpiece TIR runout (µm) evaluated against `elastic_p99_runout_um`.
    #[serde(default)]
    pub target_max_runout_um: f64,
    /// `true` ONLY when geometry is valid, `elastic_p99_runout_um` and `target_max_runout_um` are
    /// finite, `target_max_runout_um > 0.0`, and `elastic_p99_runout_um <= target_max_runout_um`.
    #[serde(default)]
    pub target_runout_met: bool,
    /// `true` ONLY when geometry is valid, `target_runout_met` is `true`, all computed metrics are
    /// finite, and no blocking failure (such as bolted-joint lift-off chip/coolant ingress risk)
    /// occurred.
    #[serde(default)]
    pub passed: bool,
    /// Authoritative top-level engineering verdict (`PASS` | `FAIL` | `NOT_VERIFIED`).
    /// - `Fail`: invalid/empty geometry, invalid/non-finite target, `p99 > target_max_runout_um`,
    ///   or blocking bolted-joint lift-off (`chip_coolant_ingress_risk`).
    /// - `NotVerified`: target met in exploratory screening using fallback chuck template defaults
    ///   (`using_exploratory_template_defaults == true`), never certified production release.
    /// - `Pass`: valid geometry, part/assembly tolerance specs, target met, zero blocking failures.
    #[serde(default)]
    pub overall_verdict: crate::verify::OverallEngineeringVerdict,
    /// Explicit German engineering explanation of `overall_verdict` (e.g.
    /// `"Rundlauf P99 (39.70 µm) überschreitet Zielwert (10.00 µm)"`).
    #[serde(default)]
    pub verdict_reason: String,
    /// `true` iff input part/assembly geometry passed finite positive-volume validation (`false`
    /// for empty 0-feature / zero-volume / non-finite-bbox documents).
    #[serde(default = "default_true_for_legacy_scan_report")]
    pub geometry_valid: bool,
    /// Explicit rejection reason when `geometry_valid == false`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry_rejection_reason: Option<String>,
}

/// Part- or assembly-bound 3D statistical tolerance Monte-Carlo report with fail-closed geometry
/// validation, explicit P99.73 runout and Cpk target verdicts, and authoritative
/// [`crate::verify::OverallEngineeringVerdict`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MonteCarlo3dPartReport {
    #[serde(flatten)]
    pub report: crate::metrology::MonteCarlo3DReport,
    pub part_name: String,
    pub geometry_valid: bool,
    #[serde(default)]
    pub target_max_runout_um: f64,
    #[serde(default)]
    pub target_runout_met: bool,
    #[serde(default)]
    pub min_required_cpk: f64,
    #[serde(default)]
    pub cpk_target_met: bool,
    #[serde(default)]
    pub overall_verdict: crate::verify::OverallEngineeringVerdict,
    #[serde(default)]
    pub verdict_reason: String,
}

/// Returns the 6 industrial clamping-chuck exploratory template tolerance parameters audited by the
/// Angst-Toleranzen scanner when no real CAD-bound PMI/ISO 286/assembly tolerances are present.
/// Every item is explicitly marked [`ToleranceSpecProvenance::ExploratoryTemplateDefault`] so
/// exploratory defaults are NEVER confused with release-grade CAD-bound tolerances.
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
            spec_id: Some("template:cone_angle_pairing".into()),
            case_id: Some("template_chuck_default".into()),
            provenance: ToleranceSpecProvenance::ExploratoryTemplateDefault,
            binding_target: None,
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
            spec_id: Some("template:endstop_flatness".into()),
            case_id: Some("template_chuck_default".into()),
            provenance: ToleranceSpecProvenance::ExploratoryTemplateDefault,
            binding_target: None,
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
            spec_id: Some("template:piston_guide_clearance".into()),
            case_id: Some("template_chuck_default".into()),
            provenance: ToleranceSpecProvenance::ExploratoryTemplateDefault,
            binding_target: None,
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
            spec_id: Some("template:segment_wall_thickness".into()),
            case_id: Some("template_chuck_default".into()),
            provenance: ToleranceSpecProvenance::ExploratoryTemplateDefault,
            binding_target: None,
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
            spec_id: Some("template:elastomer_slot_width".into()),
            case_id: Some("template_chuck_default".into()),
            provenance: ToleranceSpecProvenance::ExploratoryTemplateDefault,
            binding_target: None,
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
            spec_id: Some("template:non_functional_pocket".into()),
            case_id: Some("template_chuck_default".into()),
            provenance: ToleranceSpecProvenance::ExploratoryTemplateDefault,
            binding_target: None,
        },
    ]
}

fn hole_dia_compatible_with_thread(
    thread_designation: &str,
    hole_dia_mm: f64,
) -> Result<(), String> {
    if !hole_dia_mm.is_finite() || hole_dia_mm <= 0.0 {
        return Err(format!(
            "Non-finite or non-positive verified_hole_dia_mm={hole_dia_mm}"
        ));
    }
    let iso = crate::threads::lookup_thread_spec(thread_designation).ok_or_else(|| {
        format!(
            "Unknown ISO metric thread '{}' while validating CAD hole Ø{:.2} mm",
            thread_designation.trim(),
            hole_dia_mm
        )
    })?;
    if iso.is_pipe() {
        return Err(format!(
            "Pipe thread '{}' cannot bind to a structural metric bolt hole",
            iso.designation
        ));
    }
    if (hole_dia_mm - iso.core_drill_mm).abs() <= 0.35 {
        return Ok(());
    }
    let nom_d = iso.nominal_dia_mm;
    let ref_match = ISO_HOLE_REFERENCES.iter().find(|entry| {
        let prefix = format!("M{}×", nom_d as u32);
        entry.thread_label.starts_with(&prefix)
    });
    if let Some(entry) = ref_match {
        if (hole_dia_mm - entry.tap_drill_mm).abs() <= 0.35
            || (hole_dia_mm >= entry.clearance_fine_mm - 0.35
                && hole_dia_mm <= entry.clearance_coarse_mm + 0.35)
        {
            return Ok(());
        }
        return Err(format!(
            "CAD hole Ø{:.2} mm is physically incompatible with ISO thread '{}' (expected DIN 336 tap-drill Ø{:.2}±0.35 mm or ISO 273 clearance Ø{:.2}..Ø{:.2} mm)",
            hole_dia_mm,
            iso.designation,
            iso.core_drill_mm,
            entry.clearance_fine_mm,
            entry.clearance_coarse_mm
        ));
    }
    if hole_dia_mm >= nom_d + 0.15 && hole_dia_mm <= nom_d * 1.25 + 1.0 {
        return Ok(());
    }
    Err(format!(
        "CAD hole Ø{:.2} mm is physically incompatible with ISO thread '{}' (expected tap-drill Ø{:.2}±0.35 mm or clearance Ø{:.2}..Ø{:.2} mm)",
        hole_dia_mm,
        iso.designation,
        iso.core_drill_mm,
        nom_d + 0.15,
        nom_d * 1.25 + 1.0
    ))
}

fn validate_bolt_geometry_binding_discrepancies(
    idx: usize,
    bolt: &BoltPreloadSpec,
    binding: &BoltGeometryBinding,
    vdi_opt: Option<&Vdi2230FastenerPreload>,
) -> Vec<LoadContractDiscrepancy> {
    let mut out = Vec::new();
    let push_err = |out: &mut Vec<LoadContractDiscrepancy>,
                    code: &str,
                    field: &str,
                    requested: String,
                    effective: String,
                    unsupported: bool,
                    msg: String| {
        out.push(LoadContractDiscrepancy {
            code: code.to_string(),
            scope: LoadContractScope::Analytical1D,
            ring_index: Some(idx),
            field: field.to_string(),
            requested,
            effective,
            blocks_release: true,
            unsupported,
            message: format!("{code}: Bolt ring #{idx} ('{}'): {msg}", bolt.name),
        });
    };

    if binding.cad_interface_id.trim().is_empty() {
        push_err(
            &mut out,
            LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE,
            "geometry_binding.cad_interface_id",
            "<empty>".into(),
            "missing".into(),
            false,
            "BoltGeometryBinding requires a non-empty cad_interface_id.".into(),
        );
    }
    if binding.verified_hole_count != bolt.bolt_count {
        push_err(
            &mut out,
            LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE,
            "geometry_binding.verified_hole_count",
            bolt.bolt_count.to_string(),
            binding.verified_hole_count.to_string(),
            true,
            format!(
                "Requested bolt_count={} disagrees with CAD verified_hole_count={}.",
                bolt.bolt_count, binding.verified_hole_count
            ),
        );
    }
    if !binding.verified_bolt_circle_dia_mm.is_finite()
        || !bolt.bolt_circle_dia_mm.is_finite()
        || (binding.verified_bolt_circle_dia_mm - bolt.bolt_circle_dia_mm).abs() > 1e-3
    {
        push_err(
            &mut out,
            LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE,
            "geometry_binding.verified_bolt_circle_dia_mm",
            format!("{:.3} mm", bolt.bolt_circle_dia_mm),
            format!("{:.3} mm", binding.verified_bolt_circle_dia_mm),
            true,
            format!(
                "Requested bolt_circle_dia_mm={:.3} disagrees with CAD verified_bolt_circle_dia_mm={:.3}.",
                bolt.bolt_circle_dia_mm, binding.verified_bolt_circle_dia_mm
            ),
        );
    }
    if !binding.flange_outer_radius_mm.is_finite()
        || !binding.flange_inner_radius_mm.is_finite()
        || binding.flange_inner_radius_mm < 0.0
        || binding.flange_outer_radius_mm <= binding.flange_inner_radius_mm
    {
        push_err(
            &mut out,
            LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE,
            "geometry_binding.flange_radius_envelope",
            format!("BCD={:.3} mm", bolt.bolt_circle_dia_mm),
            format!(
                "[{:.3}, {:.3}] mm",
                binding.flange_inner_radius_mm, binding.flange_outer_radius_mm
            ),
            true,
            format!(
                "Invalid flange radial envelope [r_inner={:.3}, r_outer={:.3}] mm.",
                binding.flange_inner_radius_mm, binding.flange_outer_radius_mm
            ),
        );
    } else if bolt.bolt_circle_dia_mm.is_finite() && binding.verified_hole_dia_mm.is_finite() {
        let r_bolt = 0.5 * bolt.bolt_circle_dia_mm;
        let r_hole = 0.5 * binding.verified_hole_dia_mm.max(0.0);
        let min_wall = 0.5_f64;
        if r_bolt - r_hole <= binding.flange_inner_radius_mm + min_wall
            || r_bolt + r_hole >= binding.flange_outer_radius_mm - min_wall
        {
            push_err(
                &mut out,
                LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE,
                "bolt_circle_radius_mm",
                format!(
                    "r={:.3} mm (hole Ø{:.2} mm -> span [{:.3}, {:.3}] mm)",
                    r_bolt,
                    binding.verified_hole_dia_mm,
                    r_bolt - r_hole,
                    r_bolt + r_hole
                ),
                format!(
                    "flange [{:.3}, {:.3}] mm (min wall {:.2} mm)",
                    binding.flange_inner_radius_mm, binding.flange_outer_radius_mm, min_wall
                ),
                true,
                format!(
                    "Bolt circle r={:.3} mm with Ø{:.2} mm holes violates flange radial envelope [{:.3}, {:.3}] mm.",
                    r_bolt,
                    binding.verified_hole_dia_mm,
                    binding.flange_inner_radius_mm,
                    binding.flange_outer_radius_mm
                ),
            );
        }
    }

    if !binding.flange_plane_y_mm.is_finite() {
        push_err(
            &mut out,
            LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE,
            "geometry_binding.flange_plane_y_mm",
            format!("{}", binding.flange_plane_y_mm),
            "non-finite".into(),
            true,
            "flange_plane_y_mm must be finite.".into(),
        );
    }
    if !binding.clamped_length_mm.is_finite() || binding.clamped_length_mm <= 0.0 {
        push_err(
            &mut out,
            LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE,
            "geometry_binding.clamped_length_mm",
            format!("{}", binding.clamped_length_mm),
            "invalid".into(),
            true,
            format!(
                "Invalid clamped_length_mm={} (must be finite and > 0).",
                binding.clamped_length_mm
            ),
        );
    }
    if !binding.bolt_youngs_modulus_mpa.is_finite()
        || !(180_000.0..=230_000.0).contains(&binding.bolt_youngs_modulus_mpa)
    {
        push_err(
            &mut out,
            LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE,
            "geometry_binding.bolt_youngs_modulus_mpa",
            format!("{:.1} MPa", binding.bolt_youngs_modulus_mpa),
            "expected [180000, 230000] MPa".into(),
            true,
            format!(
                "bolt_youngs_modulus_mpa={:.1} MPa outside ISO 898-1 steel range [180000, 230000] MPa.",
                binding.bolt_youngs_modulus_mpa
            ),
        );
    }

    let r_bolt_safe = if bolt.bolt_circle_dia_mm.is_finite() && bolt.bolt_circle_dia_mm > 0.0 {
        0.5 * bolt.bolt_circle_dia_mm
    } else {
        10.0
    };
    let max_allowed_rad_tol = max_permissible_radial_snap_tolerance_mm(r_bolt_safe);
    if !binding.max_radial_snap_tolerance_mm.is_finite()
        || binding.max_radial_snap_tolerance_mm < 0.0
        || binding.max_radial_snap_tolerance_mm > max_allowed_rad_tol
    {
        push_err(
            &mut out,
            LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE,
            "geometry_binding.max_radial_snap_tolerance_mm",
            format!("{:.3} mm", binding.max_radial_snap_tolerance_mm),
            format!(
                "[0.000, {:.3}] mm (<= {:.1}% of r_bolt={r_bolt_safe:.2} mm)",
                max_allowed_rad_tol,
                MAX_PERMISSIBLE_RADIAL_SNAP_TOLERANCE_RATIO * 100.0
            ),
            true,
            format!(
                "max_radial_snap_tolerance_mm={:.3} mm is non-finite, negative, or overly permissive (must lie in [0.000, {:.3}] mm, <= {:.1}% of r_bolt={r_bolt_safe:.2} mm).",
                binding.max_radial_snap_tolerance_mm,
                max_allowed_rad_tol,
                MAX_PERMISSIBLE_RADIAL_SNAP_TOLERANCE_RATIO * 100.0
            ),
        );
    }
    let max_allowed_ax_tol =
        if binding.clamped_length_mm.is_finite() && binding.clamped_length_mm > 0.0 {
            max_permissible_axial_snap_tolerance_mm(binding.clamped_length_mm)
        } else {
            5.0
        };
    if !binding.max_axial_snap_tolerance_mm.is_finite()
        || binding.max_axial_snap_tolerance_mm < 0.0
        || binding.max_axial_snap_tolerance_mm > max_allowed_ax_tol
    {
        push_err(
            &mut out,
            LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE,
            "geometry_binding.max_axial_snap_tolerance_mm",
            format!("{:.3} mm", binding.max_axial_snap_tolerance_mm),
            format!("[0.000, {:.3}] mm", max_allowed_ax_tol),
            true,
            format!(
                "max_axial_snap_tolerance_mm={:.3} mm is non-finite, negative, or overly permissive (must lie in [0.000, {:.3}] mm).",
                binding.max_axial_snap_tolerance_mm, max_allowed_ax_tol
            ),
        );
    }

    if let Some(vdi) = vdi_opt {
        if let Err(msg) =
            hole_dia_compatible_with_thread(&vdi.thread_designation, binding.verified_hole_dia_mm)
        {
            push_err(
                &mut out,
                LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE,
                "geometry_binding.verified_hole_dia_mm",
                format!(
                    "{} / Ø{:.2} mm",
                    vdi.thread_designation, binding.verified_hole_dia_mm
                ),
                "incompatible".into(),
                true,
                msg,
            );
        }
        if binding.clamped_length_mm.is_finite() && binding.clamped_length_mm > 0.0 {
            let min_lk = vdi.nominal_dia_mm;
            let max_lk = 20.0 * vdi.nominal_dia_mm;
            if binding.clamped_length_mm < min_lk || binding.clamped_length_mm > max_lk {
                push_err(
                    &mut out,
                    LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE,
                    "geometry_binding.clamped_length_mm",
                    format!("{:.2} mm", binding.clamped_length_mm),
                    format!("[{:.2}, {:.2}] mm", min_lk, max_lk),
                    true,
                    format!(
                        "clamped_length_mm={:.2} mm outside VDI 2230 structural grip range [{:.2}, {:.2}] mm for {}.",
                        binding.clamped_length_mm, min_lk, max_lk, vdi.thread_designation
                    ),
                );
            } else if binding.bolt_youngs_modulus_mpa.is_finite()
                && binding.bolt_youngs_modulus_mpa > 0.0
                && bolt.bolt_stiffness_n_per_mm.is_finite()
                && bolt.bolt_stiffness_n_per_mm > 0.0
            {
                let ref_ks = binding.bolt_youngs_modulus_mpa * vdi.stress_area_mm2
                    / binding.clamped_length_mm;
                let lo_ks = 0.35 * ref_ks;
                let hi_ks = 1.50 * ref_ks;
                if bolt.bolt_stiffness_n_per_mm < lo_ks || bolt.bolt_stiffness_n_per_mm > hi_ks {
                    push_err(
                        &mut out,
                        FASTENER_SPEC_INCONSISTENT_CODE,
                        "bolt_stiffness_n_per_mm",
                        format!("{:.1} N/mm", bolt.bolt_stiffness_n_per_mm),
                        format!("expected [{:.1}, {:.1}] N/mm for E*As/lk={:.1}", lo_ks, hi_ks, ref_ks),
                        false,
                        format!(
                            "bolt_stiffness_n_per_mm={:.1} N/mm is inconsistent with bound grip length lk={:.2} mm (E*As/lk={:.1} N/mm).",
                            bolt.bolt_stiffness_n_per_mm, binding.clamped_length_mm, ref_ks
                        ),
                    );
                }
            }
        }
    }

    out
}

fn validate_single_bolt_release_readiness(idx: usize, bolt: &BoltPreloadSpec) -> Vec<String> {
    let mut errs = Vec::new();
    if bolt.bolt_count < 3 {
        errs.push(format!(
            "{FASTENER_SPEC_INCONSISTENT_CODE}: Bolt ring #{idx} ('{}') has bolt_count={} (< 3).",
            bolt.name, bolt.bolt_count
        ));
    }
    if bolt.bolt_count > MAX_SUPPORTED_BOLTS_PER_RING {
        errs.push(format!(
            "{LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE}: Bolt ring #{idx} ('{}') has bolt_count={} (> MAX_SUPPORTED_BOLTS_PER_RING={MAX_SUPPORTED_BOLTS_PER_RING}).",
            bolt.name, bolt.bolt_count
        ));
    }
    if !bolt.bolt_circle_dia_mm.is_finite() || bolt.bolt_circle_dia_mm <= 0.0 {
        errs.push(format!(
            "{FASTENER_SPEC_INCONSISTENT_CODE}: Bolt ring #{idx} ('{}') has invalid bolt_circle_dia_mm={}.",
            bolt.name, bolt.bolt_circle_dia_mm
        ));
    }
    if !bolt.bolt_stiffness_n_per_mm.is_finite()
        || bolt.bolt_stiffness_n_per_mm < 1_000.0
        || !bolt.flange_stiffness_n_per_mm.is_finite()
        || bolt.flange_stiffness_n_per_mm < 1_000.0
    {
        errs.push(format!(
            "{FASTENER_SPEC_INCONSISTENT_CODE}: Bolt ring #{idx} ('{}') has invalid stiffness values (must be finite and >= 1000 N/mm).",
            bolt.name
        ));
    }

    let mut verified_vdi: Option<Vdi2230FastenerPreload> = None;

    match &bolt.provenance {
        FastenerSpecProvenance::UnknownExploratory {
            nominal_hole_dia_mm,
            candidate_interpretations,
            reason,
        } => {
            let ambig_tag = if *nominal_hole_dia_mm > 0.0 {
                format!(
                    " | {AMBIGUOUS_HOLE_DIAMETER_CODE} (Ø{:.2} mm; candidates: [{}])",
                    nominal_hole_dia_mm,
                    candidate_interpretations.join("; ")
                )
            } else {
                String::new()
            };
            errs.push(format!(
                "{FASTENER_SPEC_UNVERIFIED_CODE}: Bolt ring #{idx} ('{}', label='{}') is unverified/exploratory and BLOCKS release approval{ambig_tag}. Reason: {reason}",
                bolt.name, bolt.bolt_size_label
            ));
        }
        FastenerSpecProvenance::ExplicitVerified {
            thread_designation,
            pitch_mm,
            strength_class,
            interface_role,
        } => {
            if interface_role.trim().is_empty() {
                errs.push(format!(
                    "{FASTENER_SPEC_UNVERIFIED_CODE}: Bolt ring #{idx} ('{}') is missing an explicit structural interface_role.",
                    bolt.name
                ));
            }
            if bolt
                .bolt_size_label
                .to_ascii_uppercase()
                .contains("UNKNOWN")
            {
                errs.push(format!(
                    "{FASTENER_SPEC_INCONSISTENT_CODE}: Bolt ring #{idx} ('{}') claims ExplicitVerified provenance but bolt_size_label '{}' is marked UNKNOWN.",
                    bolt.name, bolt.bolt_size_label
                ));
            }
            match compute_vdi2230_verified_preload_n(thread_designation, strength_class) {
                Ok(vdi) => {
                    if !pitch_mm.is_finite() || (pitch_mm - vdi.pitch_mm).abs() > 1e-3 {
                        errs.push(format!(
                            "{FASTENER_SPEC_INCONSISTENT_CODE}: Bolt ring #{idx} ('{}') pitch_mm={pitch_mm} disagrees with ISO spec '{}' pitch={:.3} mm.",
                            bolt.name, vdi.thread_designation, vdi.pitch_mm
                        ));
                    }
                    let label_up = bolt.bolt_size_label.to_ascii_uppercase();
                    let desig_up = vdi.thread_designation.to_ascii_uppercase();
                    let class_up = vdi.strength_class.to_ascii_uppercase();
                    if !label_up.contains(&desig_up) || !label_up.contains(&class_up) {
                        errs.push(format!(
                            "{FASTENER_SPEC_INCONSISTENT_CODE}: Bolt ring #{idx} ('{}') bolt_size_label '{}' is inconsistent with verified provenance '{} {}'.",
                            bolt.name, bolt.bolt_size_label, vdi.thread_designation, vdi.strength_class
                        ));
                    }
                    let min_env = 0.25 * vdi.max_permissible_preload_n;
                    let max_env = 1.05 * vdi.max_permissible_preload_n;
                    if !bolt.preload_per_bolt_n.is_finite()
                        || bolt.preload_per_bolt_n < min_env
                        || bolt.preload_per_bolt_n > max_env
                    {
                        errs.push(format!(
                            "{FASTENER_SPEC_INCONSISTENT_CODE}: Bolt ring #{idx} ('{}') preload_per_bolt_n={:.1} N is outside VDI 2230 admissible envelope [{:.1}, {:.1}] N for '{} {}'.",
                            bolt.name,
                            bolt.preload_per_bolt_n,
                            min_env,
                            max_env,
                            vdi.thread_designation,
                            vdi.strength_class
                        ));
                    }
                    verified_vdi = Some(vdi);
                }
                Err(msg) => {
                    errs.push(format!(
                        "{FASTENER_SPEC_UNVERIFIED_CODE}: Bolt ring #{idx} ('{}') invalid ExplicitVerified spec: {msg}",
                        bolt.name
                    ));
                }
            }
        }
    }

    match &bolt.geometry_binding {
        None => {
            errs.push(format!(
                "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: Bolt ring #{idx} ('{}') lacks a verified BoltGeometryBinding (CAD feature/interface, flange envelope, flange plane Y, and clamped length required for release).",
                bolt.name
            ));
        }
        Some(binding) => {
            for d in validate_bolt_geometry_binding_discrepancies(
                idx,
                bolt,
                binding,
                verified_vdi.as_ref(),
            ) {
                errs.push(d.message);
            }
        }
    }

    errs
}

/// Evaluates the shared typed requested-vs-effective load contract for the 1D analytical tolerance
/// scanner, catching every operating-load clamp, invalid/non-finite input, synthetic demo default,
/// unverified fastener provenance, and missing/inconsistent CAD geometry binding.
pub fn audit_1d_load_contract(load_case: &ScanLoadCase) -> LoadContractAudit {
    let mut audit = LoadContractAudit {
        status: LoadContractStatus::ExactMatch,
        scope: Some(LoadContractScope::Analytical1D),
        unit_system: match &load_case.load_case_provenance {
            LoadCaseProvenance::VerifiedOperatingEnvelope { unit_system, .. } => {
                unit_system.clone()
            }
            LoadCaseProvenance::SyntheticDemoDefault { .. } => {
                "UNVERIFIED_DEMO (assumed mm-N-MPa-tonne-s)".into()
            }
        },
        release_grade_ready: false,
        exact_load_spec_match: false,
        placement_match: PlacementMatchKind::UnverifiedOrOutOfTolerance,
        requested_rings: Vec::with_capacity(load_case.bolts.len()),
        effective_rings: Vec::with_capacity(load_case.bolts.len()),
        placement_audits: Vec::with_capacity(load_case.bolts.len()),
        discrepancies: Vec::new(),
        proxy_caveats: vec![
            "1D analytical VDI 2230 evaluates each bolt ring conservatively against 100% of external tipping moment and axial cutting load (no parallel multi-ring stiffness load sharing).".into(),
            "1D elastic ensemble uses analytical screening parameters (body_rear_coax_mean=10.5 um, cone lock micro-slip s_slip=0.045 mm, nominal elastomer slot=2.5 mm, spindle lateral stiffness=500 kN/mm).".into(),
        ],
    };

    // 1. Operating load provenance & unit-system check
    match &load_case.load_case_provenance {
        LoadCaseProvenance::SyntheticDemoDefault { source, reason } => {
            audit.discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_DEMO_DEFAULT_CODE.into(),
                scope: LoadContractScope::Analytical1D,
                ring_index: None,
                field: "load_case_provenance".into(),
                requested: source.clone(),
                effective: "exploratory_only".into(),
                blocks_release: true,
                unsupported: false,
                message: format!(
                    "{LOAD_CONTRACT_DEMO_DEFAULT_CODE}: Synthetic/demo load case ('{source}') BLOCKS release approval. {reason}"
                ),
            });
        }
        LoadCaseProvenance::VerifiedOperatingEnvelope {
            load_case_id,
            specification_ref,
            unit_system,
        } => {
            if load_case_id.trim().is_empty() || specification_ref.trim().is_empty() {
                audit.discrepancies.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_DEMO_DEFAULT_CODE.into(),
                    scope: LoadContractScope::Analytical1D,
                    ring_index: None,
                    field: "load_case_provenance".into(),
                    requested: format!("id='{load_case_id}', ref='{specification_ref}'"),
                    effective: "incomplete".into(),
                    blocks_release: true,
                    unsupported: false,
                    message: format!(
                        "{LOAD_CONTRACT_DEMO_DEFAULT_CODE}: VerifiedOperatingEnvelope requires non-empty load_case_id and specification_ref."
                    ),
                });
            }
            if unit_system.trim() != VERIFIED_LOAD_UNIT_SYSTEM {
                audit.discrepancies.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_UNIT_MISMATCH_CODE.into(),
                    scope: LoadContractScope::Analytical1D,
                    ring_index: None,
                    field: "unit_system".into(),
                    requested: unit_system.clone(),
                    effective: VERIFIED_LOAD_UNIT_SYSTEM.into(),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_UNIT_MISMATCH_CODE}: Declared unit_system '{unit_system}' does not match required canonical '{VERIFIED_LOAD_UNIT_SYSTEM}'."
                    ),
                });
            }
        }
    }

    // 2. Operating load & 1D parameter bounds (ZERO silent clamps!)
    let mut check_range = |field: &str, val: f64, min: f64, max: f64, unit: &str, hard_lo: f64| {
        if !val.is_finite() || val < hard_lo {
            audit.discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_INVALID_INPUT_CODE.into(),
                scope: LoadContractScope::Analytical1D,
                ring_index: None,
                field: field.into(),
                requested: format!("{val} {unit}"),
                effective: format!("clamped/fallback to [{min}, {max}] {unit}"),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Operating parameter '{field}'={val} {unit} is non-finite or below physical lower bound {hard_lo} {unit}."
                ),
            });
        } else if val < min || val > max {
            let eff = val.clamp(min, max);
            audit.discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_OPERATING_LOAD_CLAMPED_CODE.into(),
                scope: LoadContractScope::Analytical1D,
                ring_index: None,
                field: field.into(),
                requested: format!("{val:.4} {unit}"),
                effective: format!("{eff:.4} {unit}"),
                blocks_release: true,
                unsupported: false,
                message: format!(
                    "{LOAD_CONTRACT_OPERATING_LOAD_CLAMPED_CODE}: Operating parameter '{field}'={val:.4} {unit} lies outside shared 1D/CCX range [{min:.4}, {max:.4}] {unit} (would be clamped to {eff:.4})."
                ),
            });
        }
    };

    check_range(
        "axial_draw_force_n",
        load_case.axial_draw_force_n,
        0.0,
        1.0e7,
        "N",
        0.0,
    );
    check_range("spindle_rpm", load_case.spindle_rpm, 0.0, 1.0e6, "rpm", 0.0);
    check_range(
        "cone_half_angle_deg",
        load_case.cone_half_angle_deg,
        1.0,
        45.0,
        "deg",
        1e-6,
    );
    check_range(
        "cone_friction_mu",
        load_case.cone_friction_mu,
        0.0,
        0.6,
        "-",
        0.0,
    );
    check_range(
        "segment_mass_kg",
        load_case.segment_mass_kg,
        0.0,
        500.0,
        "kg",
        0.0,
    );
    check_range(
        "segment_cg_radius_mm",
        load_case.segment_cg_radius_mm,
        0.0,
        2000.0,
        "mm",
        0.0,
    );
    check_range(
        "cone_contact_length_mm",
        load_case.cone_contact_length_mm,
        5.0,
        1000.0,
        "mm",
        1e-6,
    );
    check_range(
        "workpiece_dia_mm",
        load_case.workpiece_dia_mm,
        5.0,
        2000.0,
        "mm",
        1e-6,
    );
    check_range(
        "radial_cutting_force_n",
        load_case.radial_cutting_force_n,
        0.0,
        5.0e6,
        "N",
        0.0,
    );
    check_range(
        "axial_cutting_force_n",
        load_case.axial_cutting_force_n,
        0.0,
        5.0e6,
        "N",
        0.0,
    );
    check_range(
        "cutting_overhang_mm",
        load_case.cutting_overhang_mm,
        0.0,
        2000.0,
        "mm",
        0.0,
    );
    check_range(
        "segment_radial_stiffness_n_per_mm",
        load_case.segment_radial_stiffness_n_per_mm,
        1_000.0,
        1.0e9,
        "N/mm",
        1e-6,
    );
    check_range(
        "elastomer_stiffness_n_per_mm",
        load_case.elastomer_stiffness_n_per_mm,
        10.0,
        1.0e8,
        "N/mm",
        1e-6,
    );
    check_range(
        "target_max_runout_um",
        load_case.target_max_runout_um,
        1e-6,
        1.0e5,
        "um",
        1e-6,
    );
    check_range(
        "max_allowed_gap_um",
        load_case.max_allowed_gap_um,
        0.0,
        1.0e5,
        "um",
        0.0,
    );

    if !(3..=6).contains(&load_case.segment_count) {
        let eff_seg = load_case.segment_count.clamp(3, 6);
        audit.discrepancies.push(LoadContractDiscrepancy {
            code: LOAD_CONTRACT_OPERATING_LOAD_CLAMPED_CODE.into(),
            scope: LoadContractScope::Analytical1D,
            ring_index: None,
            field: "segment_count".into(),
            requested: load_case.segment_count.to_string(),
            effective: eff_seg.to_string(),
            blocks_release: true,
            unsupported: load_case.segment_count == 0,
            message: format!(
                "{LOAD_CONTRACT_OPERATING_LOAD_CLAMPED_CODE}: segment_count={} lies outside supported 360-deg ensemble range [3, 6] (clamped to {eff_seg}).",
                load_case.segment_count
            ),
        });
    }

    // 3. Bolted joint specifications
    if load_case.bolts.is_empty() {
        audit.discrepancies.push(LoadContractDiscrepancy {
            code: FASTENER_SPEC_MISSING_CODE.into(),
            scope: LoadContractScope::Analytical1D,
            ring_index: None,
            field: "bolts".into(),
            requested: "0 rings".into(),
            effective: "0 rings".into(),
            blocks_release: true,
            unsupported: true,
            message: format!(
                "{FASTENER_SPEC_MISSING_CODE}: {FASTENER_SPEC_UNVERIFIED_CODE}: No bolted joint specification provided; release approval requires explicit verified fastener provenance and CAD geometry binding."
            ),
        });
    }

    for (idx, bolt) in load_case.bolts.iter().enumerate() {
        let req_shank = try_resolve_explicit_shank_diameter_mm(bolt);
        let eff_shank = resolve_b31_bolt_shank_diameter_mm(bolt);
        let r_req = 0.5 * bolt.bolt_circle_dia_mm;
        audit.requested_rings.push(RequestedBoltRing {
            ring_index: idx,
            name: bolt.name.clone(),
            bolt_count: bolt.bolt_count,
            bolt_circle_dia_mm: bolt.bolt_circle_dia_mm,
            bolt_circle_radius_mm: r_req,
            shank_diameter_mm: req_shank,
            preload_per_bolt_n: bolt.preload_per_bolt_n,
            bolt_stiffness_n_per_mm: bolt.bolt_stiffness_n_per_mm,
            flange_stiffness_n_per_mm: bolt.flange_stiffness_n_per_mm,
            flange_plane_y_mm: bolt.geometry_binding.as_ref().map(|b| b.flange_plane_y_mm),
            clamped_length_mm: bolt.geometry_binding.as_ref().map(|b| b.clamped_length_mm),
            has_verified_provenance: matches!(
                bolt.provenance,
                FastenerSpecProvenance::ExplicitVerified { .. }
            ),
            has_geometry_binding: bolt.geometry_binding.is_some(),
        });

        let mut ring_invalid = false;
        if bolt.bolt_count == 0 {
            ring_invalid = true;
            audit.discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_INVALID_INPUT_CODE.into(),
                scope: LoadContractScope::Analytical1D,
                ring_index: Some(idx),
                field: "bolt_count".into(),
                requested: "0".into(),
                effective: "blocked".into(),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Bolt ring #{idx} ('{}') requested bolt_count=0 (cannot be silently promoted to 1).",
                    bolt.name
                ),
            });
        }
        if !bolt.bolt_circle_dia_mm.is_finite() || bolt.bolt_circle_dia_mm <= 0.0 {
            ring_invalid = true;
            audit.discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_INVALID_INPUT_CODE.into(),
                scope: LoadContractScope::Analytical1D,
                ring_index: Some(idx),
                field: "bolt_circle_dia_mm".into(),
                requested: format!("{}", bolt.bolt_circle_dia_mm),
                effective: "blocked".into(),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Bolt ring #{idx} ('{}') has invalid bolt_circle_dia_mm={}.",
                    bolt.name, bolt.bolt_circle_dia_mm
                ),
            });
        }
        if !bolt.preload_per_bolt_n.is_finite() || bolt.preload_per_bolt_n <= 0.0 {
            ring_invalid = true;
            audit.discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_INVALID_INPUT_CODE.into(),
                scope: LoadContractScope::Analytical1D,
                ring_index: Some(idx),
                field: "preload_per_bolt_n".into(),
                requested: format!("{} N", bolt.preload_per_bolt_n),
                effective: "blocked".into(),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Bolt ring #{idx} ('{}') has invalid preload_per_bolt_n={} N (must be finite and > 0).",
                    bolt.name, bolt.preload_per_bolt_n
                ),
            });
        } else if bolt.preload_per_bolt_n < 100.0 || bolt.preload_per_bolt_n > 1.0e7 {
            audit.discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_PRELOAD_MISMATCH_CODE.into(),
                scope: LoadContractScope::Analytical1D,
                ring_index: Some(idx),
                field: "preload_per_bolt_n".into(),
                requested: format!("{:.3} N", bolt.preload_per_bolt_n),
                effective: format!("{:.3} N (outside structural VDI 2230 range [100, 1e7] N)", bolt.preload_per_bolt_n),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_PRELOAD_MISMATCH_CODE}: Bolt ring #{idx} ('{}') preload_per_bolt_n={:.3} N lies outside structural metric fastener envelope [100.0, 1.0e7] N.",
                    bolt.name, bolt.preload_per_bolt_n
                ),
            });
        }
        if !bolt.bolt_stiffness_n_per_mm.is_finite()
            || bolt.bolt_stiffness_n_per_mm <= 0.0
            || !bolt.flange_stiffness_n_per_mm.is_finite()
            || bolt.flange_stiffness_n_per_mm <= 0.0
        {
            ring_invalid = true;
            audit.discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_INVALID_INPUT_CODE.into(),
                scope: LoadContractScope::Analytical1D,
                ring_index: Some(idx),
                field: "stiffness_n_per_mm".into(),
                requested: format!(
                    "k_s={}, k_p={}",
                    bolt.bolt_stiffness_n_per_mm, bolt.flange_stiffness_n_per_mm
                ),
                effective: "blocked".into(),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Bolt ring #{idx} ('{}') has non-finite or non-positive stiffness.",
                    bolt.name
                ),
            });
        }

        // Fastener provenance + VDI 2230 + BoltGeometryBinding validation
        let mut ring_has_binding_or_placement_err = false;
        for msg in validate_single_bolt_release_readiness(idx, bolt) {
            let code = msg
                .split(':')
                .next()
                .unwrap_or(FASTENER_SPEC_UNVERIFIED_CODE)
                .trim()
                .to_string();
            if code == LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE
                || code == LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE
                || code == LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE
            {
                ring_has_binding_or_placement_err = true;
            }
            let is_unsup = code == LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE
                || code == LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE
                || code == LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE
                || msg.contains("incompatible")
                || msg.contains("violates flange radial envelope");
            if !audit.discrepancies.iter().any(|d| d.message == msg) {
                audit.discrepancies.push(LoadContractDiscrepancy {
                    code,
                    scope: LoadContractScope::Analytical1D,
                    ring_index: Some(idx),
                    field: "fastener_spec".into(),
                    requested: bolt.bolt_size_label.clone(),
                    effective: if bolt.geometry_binding.is_some() {
                        "bound_check_failed".into()
                    } else {
                        "unverified_or_unbound".into()
                    },
                    blocks_release: true,
                    unsupported: is_unsup,
                    message: msg,
                });
            }
        }

        let eff_r = if r_req.is_finite() && r_req > 0.0 {
            r_req
        } else {
            0.0
        };
        let eff_preload = if bolt.preload_per_bolt_n.is_finite() && bolt.preload_per_bolt_n > 0.0 {
            bolt.preload_per_bolt_n
        } else {
            0.0
        };
        audit.effective_rings.push(EffectiveBoltRing {
            ring_index: idx,
            name: bolt.name.clone(),
            effective_bolt_count: if ring_invalid { 0 } else { bolt.bolt_count },
            effective_radius_mean_mm: eff_r,
            effective_radius_min_mm: eff_r,
            effective_radius_max_mm: eff_r,
            max_radial_error_mm: 0.0,
            max_axial_error_mm: 0.0,
            effective_shank_diameter_mm: eff_shank,
            effective_preload_per_bolt_n: eff_preload,
            effective_bolt_length_mm: bolt.geometry_binding.as_ref().map(|b| b.clamped_length_mm),
            effective_flange_plane_y_mm: bolt
                .geometry_binding
                .as_ref()
                .map(|b| b.flange_plane_y_mm),
            used_proxy_bolt_length: bolt.geometry_binding.is_none(),
            used_proxy_flange_plane: bolt.geometry_binding.is_none(),
            used_proxy_part_material: bolt.geometry_binding.is_none(),
            used_proxy_shank_diameter: req_shank.is_none(),
        });

        let cad_rim_ok_1d = !ring_invalid
            && !ring_has_binding_or_placement_err
            && eff_r > 0.0
            && bolt.geometry_binding.as_ref().is_some_and(|b| {
                b.verified_hole_dia_mm.is_finite()
                    && b.verified_hole_dia_mm > 0.0
                    && b.max_radial_snap_tolerance_mm.is_finite()
                    && b.max_radial_snap_tolerance_mm >= 0.0
                    && b.max_radial_snap_tolerance_mm
                        <= max_permissible_radial_snap_tolerance_mm(eff_r) + 1e-9
                    && b.max_axial_snap_tolerance_mm.is_finite()
                    && b.max_axial_snap_tolerance_mm >= 0.0
            });
        audit.placement_audits.push(PlacementToleranceAudit {
            ring_index: idx,
            ring_name: bolt.name.clone(),
            placement_kind: if cad_rim_ok_1d {
                PlacementMatchKind::ExactCoincident
            } else {
                PlacementMatchKind::UnverifiedOrOutOfTolerance
            },
            requested_radius_mm: eff_r,
            mean_actual_radius_mm: eff_r,
            max_radial_snap_error_mm: 0.0,
            max_axial_snap_error_mm: 0.0,
            allowed_radial_snap_tolerance_mm: bolt
                .geometry_binding
                .as_ref()
                .map(|b| b.max_radial_snap_tolerance_mm)
                .unwrap_or(0.0),
            allowed_axial_snap_tolerance_mm: bolt
                .geometry_binding
                .as_ref()
                .map(|b| b.max_axial_snap_tolerance_mm)
                .unwrap_or(0.0),
            relative_bending_lever_arm_bound: 0.0,
            max_release_lever_arm_bound: MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND,
            mean_radius_relative_bias: 0.0,
            max_release_mean_lever_arm_bias: MAX_RELEASE_MEAN_LEVER_ARM_BIAS,
            cad_hole_radius_mm: bolt
                .geometry_binding
                .as_ref()
                .filter(|b| b.verified_hole_dia_mm.is_finite() && b.verified_hole_dia_mm > 0.0)
                .map(|b| 0.5 * b.verified_hole_dia_mm),
            max_hole_center_distance_mm: None,
            cad_hole_rim_verified: cad_rim_ok_1d,
        });
    }

    audit.finalize_status();
    audit
}

/// Fail-closed release-readiness gate verifying that:
/// 1. `load_case` declares a verified operating envelope and canonical `mm-N-MPa-tonne-s` units
///    (blocking `ScanLoadCase::default()` / synthetic demo load cases),
/// 2. every operating load parameter lies within shared 1D/CCX unclamped bounds, and
/// 3. every bolted joint carries explicit, physically consistent ISO 261 + ISO 898-1 + VDI 2230
///    provenance AND a verified [`BoltGeometryBinding`].
pub fn validate_tolerance_scan_release_readiness(
    load_case: &ScanLoadCase,
) -> Result<(), Vec<String>> {
    let audit = audit_1d_load_contract(load_case);
    if audit.is_release_grade_ready() {
        Ok(())
    } else {
        Err(audit.blocking_messages())
    }
}

/// Validates that every bolted ring's [`BoltGeometryBinding`] matches the actual CAD feature tree
/// and rebuilt 3D solid radial/axial envelope of `doc`.
pub fn validate_load_case_against_part(
    doc: &PartDocument,
    load_case: &ScanLoadCase,
) -> Result<(), Vec<String>> {
    let mut errs = Vec::new();
    if let Err(base_errs) = validate_tolerance_scan_release_readiness(load_case) {
        errs.extend(base_errs);
    }
    let rebuild = doc.rebuild(0.3);
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    for p in &rebuild.mesh.positions {
        for k in 0..3 {
            let v = f64::from(p[k]);
            bmin[k] = bmin[k].min(v);
            bmax[k] = bmax[k].max(v);
        }
    }
    let has_solid =
        !rebuild.mesh.positions.is_empty() && bmin[0].is_finite() && bmax[0].is_finite();
    let cx = if has_solid {
        0.5 * (bmin[0] + bmax[0])
    } else {
        0.0
    };
    let cz = if has_solid {
        0.5 * (bmin[2] + bmax[2])
    } else {
        0.0
    };
    let (solid_r_min, solid_r_max) = if has_solid {
        let mut rmin = f64::INFINITY;
        let mut rmax = 0.0_f64;
        for p in &rebuild.mesh.positions {
            let r = (f64::from(p[0]) - cx).hypot(f64::from(p[2]) - cz);
            rmin = rmin.min(r);
            rmax = rmax.max(r);
        }
        (if rmin.is_finite() { rmin } else { 0.0 }, rmax)
    } else {
        (0.0, 0.0)
    };

    for (idx, bolt) in load_case.bolts.iter().enumerate() {
        let Some(ref binding) = bolt.geometry_binding else {
            continue;
        };
        if let Some(fid) = binding.cad_feature_id {
            match doc.features.iter().find(|f| f.id == fid) {
                None => errs.push(format!(
                    "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: Bolt ring #{idx} ('{}') binds to missing feature F{fid} in part '{}'.",
                    bolt.name, doc.name
                )),
                Some(feat) if feat.suppressed => errs.push(format!(
                    "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: Bolt ring #{idx} ('{}') binds to suppressed feature F{fid} ('{}') in part '{}'.",
                    bolt.name, feat.name, doc.name
                )),
                Some(feat) => {
                    if let FeatureKind::CircularHolePattern {
                        bolt_circle_dia_mm,
                        hole_dia_mm,
                        count,
                        ..
                    } = feat.kind
                    {
                        if count as usize != bolt.bolt_count {
                            errs.push(format!(
                                "{LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE}: Bolt ring #{idx} ('{}') requests {} bolts, but CAD feature F{fid} ('{}') has {} holes.",
                                bolt.name, bolt.bolt_count, feat.name, count
                            ));
                        }
                        if (bolt_circle_dia_mm - bolt.bolt_circle_dia_mm).abs() > 1e-3 {
                            errs.push(format!(
                                "{LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE}: Bolt ring #{idx} ('{}') requests BCD={:.3} mm, but CAD feature F{fid} ('{}') has BCD={:.3} mm.",
                                bolt.name, bolt.bolt_circle_dia_mm, feat.name, bolt_circle_dia_mm
                            ));
                        }
                        if (hole_dia_mm - binding.verified_hole_dia_mm).abs() > 1e-3 {
                            errs.push(format!(
                                "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: Bolt ring #{idx} ('{}') binding claims hole Ø{:.2} mm, but CAD feature F{fid} ('{}') has Ø{:.2} mm.",
                                bolt.name, binding.verified_hole_dia_mm, feat.name, hole_dia_mm
                            ));
                        }
                    } else {
                        errs.push(format!(
                            "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: Bolt ring #{idx} ('{}') feature F{fid} ('{}') is not a CircularHolePattern.",
                            bolt.name, feat.name
                        ));
                    }
                }
            }
        }
        if has_solid {
            let r_bolt = 0.5 * bolt.bolt_circle_dia_mm;
            let r_hole = 0.5 * binding.verified_hole_dia_mm.max(0.0);
            if r_bolt + r_hole > solid_r_max + 0.5 || r_bolt - r_hole < solid_r_min - 0.5 {
                errs.push(format!(
                    "{LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE}: Bolt ring #{idx} ('{}') r={:.3} mm (hole Ø{:.2} mm) lies outside part '{}' solid radial envelope [{:.2}, {:.2}] mm.",
                    bolt.name, r_bolt, binding.verified_hole_dia_mm, doc.name, solid_r_min, solid_r_max
                ));
            }
            let env_tol = (0.05 * solid_r_max).max(2.0);
            if (binding.flange_outer_radius_mm - solid_r_max).abs() > env_tol {
                errs.push(format!(
                    "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: Bolt ring #{idx} ('{}') binding flange_outer_radius_mm={:.2} mm disagrees with part '{}' actual outer radius {:.2} mm (tol {:.2} mm).",
                    bolt.name, binding.flange_outer_radius_mm, doc.name, solid_r_max, env_tol
                ));
            }
            if binding.flange_plane_y_mm < bmin[1] - 0.5
                || binding.flange_plane_y_mm > bmax[1] + 0.5
            {
                errs.push(format!(
                    "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: Bolt ring #{idx} ('{}') flange_plane_y_mm={:.2} mm lies outside part '{}' axial envelope [{:.2}, {:.2}] mm.",
                    bolt.name, binding.flange_plane_y_mm, doc.name, bmin[1], bmax[1]
                ));
            }
        }
    }

    if errs.is_empty() {
        Ok(())
    } else {
        Err(errs)
    }
}

/// Validates that every bolted ring's [`BoltGeometryBinding`] matches an unsuppressed embedded
/// part in `asm` (when `cad_feature_id` is specified) and passes all release-grade load-contract checks.
pub fn validate_load_case_against_assembly(
    asm: &AssemblyDocument,
    load_case: &ScanLoadCase,
) -> Result<(), Vec<String>> {
    let mut errs = Vec::new();
    if let Err(base_errs) = validate_tolerance_scan_release_readiness(load_case) {
        errs.extend(base_errs);
    }
    for (idx, bolt) in load_case.bolts.iter().enumerate() {
        let Some(ref binding) = bolt.geometry_binding else {
            continue;
        };
        if let Some(fid) = binding.cad_feature_id {
            let mut matched = false;
            for comp in &asm.components {
                if comp.suppressed {
                    continue;
                }
                if let ComponentSource::EmbeddedPart(part) = &comp.source {
                    if let Some(feat) = part.features.iter().find(|f| f.id == fid && !f.suppressed)
                    {
                        if let FeatureKind::CircularHolePattern {
                            bolt_circle_dia_mm,
                            hole_dia_mm,
                            count,
                            ..
                        } = feat.kind
                        {
                            if count as usize == bolt.bolt_count
                                && (bolt_circle_dia_mm - bolt.bolt_circle_dia_mm).abs() <= 1e-3
                                && (hole_dia_mm - binding.verified_hole_dia_mm).abs() <= 1e-3
                            {
                                matched = true;
                                break;
                            }
                        }
                    }
                }
            }
            if !matched {
                errs.push(format!(
                    "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: Bolt ring #{idx} ('{}') CAD feature F{fid} ({}x Ø{:.2} on BCD {:.2} mm) did not match any unsuppressed embedded part in assembly '{}'.",
                    bolt.name,
                    bolt.bolt_count,
                    binding.verified_hole_dia_mm,
                    bolt.bolt_circle_dia_mm,
                    asm.name
                ));
            }
        }
    }
    if errs.is_empty() {
        Ok(())
    } else {
        Err(errs)
    }
}

struct InferredHoleCircleCandidate {
    feature_id: u32,
    feature_name: String,
    count: usize,
    bolt_circle_dia_mm: f64,
    hole_dia_mm: f64,
}

fn find_largest_circular_hole_pattern_in_part(
    part: &PartDocument,
) -> Option<InferredHoleCircleCandidate> {
    let mut best: Option<InferredHoleCircleCandidate> = None;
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
                let replace = best
                    .as_ref()
                    .is_none_or(|prev| *bolt_circle_dia_mm > prev.bolt_circle_dia_mm);
                if replace {
                    best = Some(InferredHoleCircleCandidate {
                        feature_id: feat.id,
                        feature_name: feat.name.clone(),
                        count: *count as usize,
                        bolt_circle_dia_mm: *bolt_circle_dia_mm,
                        hole_dia_mm: *hole_dia_mm,
                    });
                }
            }
        }
    }
    best
}

fn apply_inferred_hole_pattern_unverified(
    lc: &mut ScanLoadCase,
    cand: &InferredHoleCircleCandidate,
) {
    let spec = BoltPreloadSpec::unknown_from_nominal_hole(
        format!(
            "F{}: {} (unverified nominal hole circle)",
            cand.feature_id, cand.feature_name
        ),
        cand.count,
        cand.bolt_circle_dia_mm,
        cand.hole_dia_mm,
    );
    if let Some(b0) = lc.bolts.first_mut() {
        *b0 = spec;
    } else {
        lc.bolts.push(spec);
    }
}

/// Extracts an explicit ISO 286 designation token (e.g. `H7`, `g6`, `f7`, `js6`) if present as
/// a standalone token in `text`. Never invents a fit when no valid ISO 286 code exists.
fn detect_iso286_token(text: &str) -> Option<String> {
    for raw_tok in text.split(|c: char| !c.is_ascii_alphanumeric()) {
        let tok = raw_tok.trim();
        if tok.len() < 2 || tok.len() > 4 {
            continue;
        }
        if let Ok(code) = crate::iso286::Iso286Code::parse(tok) {
            if matches!(
                code.letter.to_ascii_uppercase().as_str(),
                "D" | "E" | "F" | "G" | "H" | "JS" | "K" | "M" | "N" | "P" | "R" | "S"
            ) && (5..=12).contains(&code.grade)
            {
                return Some(code.canonical());
            }
        }
    }
    None
}

fn infer_category_from_pmi_dimension(
    dim: &crate::step_validation::HydratedStepDimension,
) -> ToleranceCategory {
    if dim.is_angular {
        return ToleranceCategory::ConeAnglePairing;
    }
    let name_l = dim.name.trim().to_ascii_lowercase();
    let fmt_l = dim.formatted_si.to_ascii_lowercase();
    if name_l.contains("cone") || name_l.contains("kegel") || name_l.contains("angle") {
        ToleranceCategory::ConeAnglePairing
    } else if name_l.contains("flat") || name_l.contains("plan") || name_l.contains("endstop") {
        ToleranceCategory::EndstopFlatness
    } else if name_l.contains("pocket") || name_l.contains("tasche") || name_l.contains("relief") {
        ToleranceCategory::NonFunctionalPocket
    } else if name_l.contains("slot") || name_l.contains("schlitz") || name_l.contains("nut") {
        ToleranceCategory::ElastomerSlotWidth
    } else if name_l.contains("wall") || name_l.contains("wand") || name_l.contains("thickness") {
        ToleranceCategory::SegmentWallThickness
    } else if name_l == "diameter"
        || name_l == "radius"
        || name_l.contains("bore")
        || name_l.contains("guide")
        || name_l.contains("fuehr")
        || fmt_l.contains('ø')
    {
        ToleranceCategory::PistonGuideClearance
    } else if dim.kind == crate::step_validation::StepPmiDimensionKind::Location {
        ToleranceCategory::ElastomerSlotWidth
    } else {
        ToleranceCategory::SegmentWallThickness
    }
}

fn infer_category_from_gdt_symbol(symbol: GdtSymbol) -> ToleranceCategory {
    match symbol {
        GdtSymbol::Angularity => ToleranceCategory::ConeAnglePairing,
        GdtSymbol::Flatness
        | GdtSymbol::Straightness
        | GdtSymbol::Parallelism
        | GdtSymbol::Perpendicularity => ToleranceCategory::EndstopFlatness,
        GdtSymbol::Cylindricity
        | GdtSymbol::Circularity
        | GdtSymbol::Concentricity
        | GdtSymbol::Runout => ToleranceCategory::PistonGuideClearance,
        GdtSymbol::ProfileSurface | GdtSymbol::ProfileLine | GdtSymbol::Position => {
            ToleranceCategory::NonFunctionalPocket
        }
    }
}

fn extract_pmi_dimension_band_si(
    dim: &crate::step_validation::HydratedStepDimension,
) -> Option<(f64, &'static str)> {
    let unit = if dim.is_angular { "rad" } else { "mm" };
    if let (Some(lo), Some(hi)) = (dim.lower_tol_si, dim.upper_tol_si) {
        if lo.is_finite() && hi.is_finite() && hi >= lo {
            let band = (hi - lo).abs();
            if band > 1e-12 {
                return Some((band, unit));
            }
        }
    }
    if let (Some(lo), Some(hi)) = (dim.lower_limit_si, dim.upper_limit_si) {
        if lo.is_finite() && hi.is_finite() && hi >= lo {
            let band = (hi - lo).abs();
            if band > 1e-12 {
                return Some((band, unit));
            }
        }
    }
    if let Some(hi) = dim.upper_tol_si {
        if hi.is_finite() && hi.abs() > 1e-12 {
            return Some((hi.abs(), unit));
        }
    }
    if let Some(lo) = dim.lower_tol_si {
        if lo.is_finite() && lo.abs() > 1e-12 {
            return Some((lo.abs(), unit));
        }
    }
    None
}

/// Extracts real CAD-bound PMI dimensional tolerances (`part.pmi_dimensions`), PMI GD&T
/// callouts (`part.pmi_gdt`), and typed `part.pmi_tolerance_bindings` from a [`PartDocument`]
/// and verifies every claimed binding target against the live rebuilt B-Rep / TNP / feature / PMI
/// state (`build`). Invalid, stale, deleted, or out-of-range targets (e.g. `face_id = 999999` on a
/// 25-face part) are downgraded fail-closed to [`ToleranceSpecProvenance::UnknownUnbound`].
pub fn extract_bound_tolerances_from_part_live(
    part: &PartDocument,
    build: &crate::eval::RebuildOutput,
    component_id: Option<u32>,
) -> (
    Vec<ToleranceParameterSpec>,
    Vec<ToleranceTargetBindingReport>,
) {
    let raw = extract_bound_tolerances_from_part_raw(part, component_id);
    resolve_bound_tolerance_specs(&raw, part, build)
}

/// Extracts real CAD-bound PMI dimensional tolerances (`part.pmi_dimensions`), PMI GD&T
/// callouts (`part.pmi_gdt`), and typed `part.pmi_tolerance_bindings` from a [`PartDocument`].
///
/// Whenever PMI entries exist, verifies every claimed target against the live rebuilt B-Rep /
/// TNP / feature / PMI state so invalid or stale references (e.g. `face_id = 999999`) are emitted
/// fail-closed as [`ToleranceSpecProvenance::UnknownUnbound`] rather than falsely marked bound.
pub fn extract_bound_tolerances_from_part(
    part: &PartDocument,
    component_id: Option<u32>,
) -> Vec<ToleranceParameterSpec> {
    let raw = extract_bound_tolerances_from_part_raw(part, component_id);
    if raw.is_empty() {
        return raw;
    }
    let live_build = part.rebuild(0.3);
    resolve_bound_tolerance_specs(&raw, part, &live_build).0
}

fn extract_bound_tolerances_from_part_raw(
    part: &PartDocument,
    component_id: Option<u32>,
) -> Vec<ToleranceParameterSpec> {
    let mut specs: Vec<ToleranceParameterSpec> = Vec::new();
    let comp_prefix = component_id
        .map(|cid| format!("comp{cid}:"))
        .unwrap_or_default();

    // 1. Hydrated PMI dimensional & ISO 286 tolerances (`part.pmi_dimensions`)
    for dim in &part.pmi_dimensions {
        let Some((band_si, si_unit)) = extract_pmi_dimension_band_si(dim) else {
            continue;
        };
        let explicit_binding = part
            .pmi_tolerance_bindings
            .iter()
            .find(|b| b.binding_target.pmi_dimension_entity_id == Some(dim.step_entity_id));

        let face_id = dim
            .target_face_id
            .or_else(|| dim.target_faces.iter().find_map(|fb| fb.target_face_id))
            .or_else(|| explicit_binding.and_then(|b| b.binding_target.face_id));
        let tnp_face_key = dim
            .tnp_face_key
            .clone()
            .or_else(|| {
                dim.target_faces
                    .iter()
                    .find_map(|fb| fb.tnp_face_key.clone())
            })
            .or_else(|| explicit_binding.and_then(|b| b.binding_target.tnp_face_key.clone()));
        let feature_id = explicit_binding.and_then(|b| b.binding_target.feature_id);
        let has_geom_binding =
            (face_id.is_some() || tnp_face_key.is_some() || feature_id.is_some())
                && !dim.has_partial_member_loss();

        let iso286_designation = explicit_binding
            .and_then(|b| b.binding_target.iso286_designation.clone())
            .or_else(|| detect_iso286_token(&dim.formatted_si))
            .or_else(|| detect_iso286_token(&dim.name));

        let category = explicit_binding
            .map(|b| b.category)
            .unwrap_or_else(|| infer_category_from_pmi_dimension(dim));

        let (current_tol, unit_str) = if dim.is_angular {
            // Convert SI radians to arcmin for ConeAnglePairing consistency when angular
            ((band_si.to_degrees() * 60.0), "arcmin".to_string())
        } else {
            (band_si, si_unit.to_string())
        };

        let candidate_wider_tol = explicit_binding
            .and_then(|b| b.candidate_wider_tol)
            .filter(|v| v.is_finite() && *v > current_tol)
            .unwrap_or_else(|| (current_tol * 2.0).max(current_tol + 0.005));

        let spec_id = explicit_binding
            .map(|b| {
                if comp_prefix.is_empty() {
                    b.spec_id.clone()
                } else {
                    format!("{comp_prefix}{}", b.spec_id)
                }
            })
            .unwrap_or_else(|| {
                format!("{comp_prefix}pmi_dim:{}:#{}", part.name, dim.step_entity_id)
            });
        let case_id = explicit_binding.and_then(|b| b.case_id.clone());

        let provenance = if !has_geom_binding {
            ToleranceSpecProvenance::UnknownUnbound
        } else if iso286_designation.is_some() {
            ToleranceSpecProvenance::BoundIso286Fit
        } else {
            ToleranceSpecProvenance::BoundPmiDimension
        };

        let display_name = explicit_binding
            .map(|b| b.display_name.clone())
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| {
                if dim.formatted_si.trim().is_empty() {
                    format!("PMI #{} ({})", dim.step_entity_id, dim.name)
                } else {
                    format!("PMI #{} {}", dim.step_entity_id, dim.formatted_si)
                }
            });

        let target = ToleranceBindingTarget {
            spec_id: Some(spec_id.clone()),
            case_id: case_id.clone(),
            part_id: Some(part.name.clone()),
            component_id,
            feature_id,
            face_id,
            tnp_face_key,
            pmi_dimension_entity_id: Some(dim.step_entity_id),
            pmi_gdt_index: None,
            assembly_mate_id: None,
            iso286_designation,
        };

        let est_saving = explicit_binding
            .and_then(|b| b.estimated_cost_saving_pct)
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or(10.0);

        specs.push(ToleranceParameterSpec {
            name: display_name,
            category,
            unit: unit_str.clone(),
            current_tol,
            candidate_wider_tol,
            current_machining_process: format!(
                "Gebundene PMI-Masstoleranz ({current_tol:.4} {unit_str})"
            ),
            candidate_machining_process: format!(
                "Aufgeweiteter Kandidat ({candidate_wider_tol:.4} {unit_str})"
            ),
            estimated_cost_saving_pct: est_saving,
            spec_id: Some(spec_id),
            case_id,
            provenance,
            binding_target: Some(target),
        });
    }

    // 2. PMI GD&T feature control frames (`part.pmi_gdt`)
    for (g_idx, g) in part.pmi_gdt.iter().enumerate() {
        if !g.tolerance_mm.is_finite() || g.tolerance_mm <= 0.0 {
            continue;
        }
        let explicit_binding = part
            .pmi_tolerance_bindings
            .iter()
            .find(|b| b.binding_target.pmi_gdt_index == Some(g_idx));

        let face_id = g
            .target_face_id
            .or_else(|| explicit_binding.and_then(|b| b.binding_target.face_id));
        let tnp_face_key = g
            .tnp_face_key
            .clone()
            .or_else(|| explicit_binding.and_then(|b| b.binding_target.tnp_face_key.clone()));
        let feature_id = explicit_binding.and_then(|b| b.binding_target.feature_id);
        let has_geom_binding = face_id.is_some() || tnp_face_key.is_some() || feature_id.is_some();

        let category = explicit_binding
            .map(|b| b.category)
            .unwrap_or_else(|| infer_category_from_gdt_symbol(g.symbol));

        let current_tol = g.tolerance_mm;
        let candidate_wider_tol = explicit_binding
            .and_then(|b| b.candidate_wider_tol)
            .filter(|v| v.is_finite() && *v > current_tol)
            .unwrap_or_else(|| (current_tol * 2.0).max(current_tol + 0.005));

        let spec_id = explicit_binding
            .map(|b| {
                if comp_prefix.is_empty() {
                    b.spec_id.clone()
                } else {
                    format!("{comp_prefix}{}", b.spec_id)
                }
            })
            .unwrap_or_else(|| format!("{comp_prefix}pmi_gdt:{}:#{g_idx}", part.name));
        let case_id = explicit_binding.and_then(|b| b.case_id.clone());

        let provenance = if has_geom_binding {
            ToleranceSpecProvenance::BoundPmiGdt
        } else {
            ToleranceSpecProvenance::UnknownUnbound
        };

        let display_name = explicit_binding
            .map(|b| b.display_name.clone())
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| {
                if g.note.trim().is_empty() {
                    format!("GD&T {} #{g_idx}", g.symbol.label_de())
                } else {
                    g.note.clone()
                }
            });

        let target = ToleranceBindingTarget {
            spec_id: Some(spec_id.clone()),
            case_id: case_id.clone(),
            part_id: Some(part.name.clone()),
            component_id,
            feature_id,
            face_id,
            tnp_face_key,
            pmi_dimension_entity_id: None,
            pmi_gdt_index: Some(g_idx),
            assembly_mate_id: None,
            iso286_designation: explicit_binding
                .and_then(|b| b.binding_target.iso286_designation.clone()),
        };

        let est_saving = explicit_binding
            .and_then(|b| b.estimated_cost_saving_pct)
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or(10.0);

        specs.push(ToleranceParameterSpec {
            name: display_name,
            category,
            unit: "mm".into(),
            current_tol,
            candidate_wider_tol,
            current_machining_process: format!(
                "PMI-GD&T {} ({current_tol:.4} mm)",
                g.symbol.label_de()
            ),
            candidate_machining_process: format!(
                "Aufgeweiteter GD&T-Kandidat ({candidate_wider_tol:.4} mm)"
            ),
            estimated_cost_saving_pct: est_saving,
            spec_id: Some(spec_id),
            case_id,
            provenance,
            binding_target: Some(target),
        });
    }

    specs
}

/// Recursively extracts bound tolerances from embedded assembly components AND assembly-level
/// tolerance-bearing mates (`MateKind::LimitDistance`).
pub fn extract_bound_tolerances_from_assembly(
    asm: &AssemblyDocument,
) -> Vec<ToleranceParameterSpec> {
    let mut specs: Vec<ToleranceParameterSpec> = Vec::new();
    for comp in &asm.components {
        if comp.suppressed {
            continue;
        }
        match &comp.source {
            ComponentSource::EmbeddedPart(part) => {
                specs.extend(extract_bound_tolerances_from_part(part, Some(comp.id)));
            }
            ComponentSource::SubAssembly(sub) => {
                specs.extend(extract_bound_tolerances_from_assembly(sub));
            }
            ComponentSource::StepFile { .. } => {}
        }
    }

    for mate in &asm.mates {
        if mate.suppressed {
            continue;
        }
        if let MateKind::LimitDistance { min_mm, max_mm, .. } = mate.kind {
            let valid = min_mm.is_finite() && max_mm.is_finite() && max_mm > min_mm;
            let band_mm = if valid { max_mm - min_mm } else { 0.0 };
            let spec_id = format!("asm_mate:{}:#{}", asm.name, mate.id);
            let candidate_wider_tol = if valid {
                (band_mm * 2.0).max(band_mm + 0.005)
            } else {
                0.0
            };
            specs.push(ToleranceParameterSpec {
                name: format!("Mate #{} ({})", mate.id, mate.name),
                category: ToleranceCategory::PistonGuideClearance,
                unit: "mm".into(),
                current_tol: band_mm,
                candidate_wider_tol,
                current_machining_process: format!(
                    "Baugruppen-LimitDistance [{min_mm:.4}, {max_mm:.4}] mm (Band {band_mm:.4} mm)"
                ),
                candidate_machining_process: format!(
                    "Aufgeweitetes Spiel ({candidate_wider_tol:.4} mm)"
                ),
                estimated_cost_saving_pct: 12.0,
                spec_id: Some(spec_id.clone()),
                case_id: asm.active_configuration.clone(),
                provenance: if valid {
                    ToleranceSpecProvenance::BoundAssemblyConstraint
                } else {
                    ToleranceSpecProvenance::UnknownUnbound
                },
                binding_target: Some(ToleranceBindingTarget {
                    spec_id: Some(spec_id),
                    case_id: asm.active_configuration.clone(),
                    part_id: Some(asm.name.clone()),
                    component_id: Some(mate.comp_a),
                    feature_id: None,
                    face_id: None,
                    tnp_face_key: None,
                    pmi_dimension_entity_id: None,
                    pmi_gdt_index: None,
                    assembly_mate_id: Some(mate.id),
                    iso286_designation: None,
                }),
            });
        }
    }

    specs
}

/// Derives `ScanLoadCase` and bound tolerance specifications from a single [`PartDocument`].
///
/// - Real CAD-bound PMI dimensional tolerances (`doc.pmi_dimensions`), PMI GD&T (`doc.pmi_gdt`),
///   and typed `doc.pmi_tolerance_bindings` are extracted with exact values, explicit units,
///   stable target bindings, and authentic provenance (`BoundPmiDimension`, `BoundIso286Fit`,
///   `BoundPmiGdt`, or `UnknownUnbound` when face binding is missing).
/// - ONLY when the part carries zero PMI tolerances does it fall back to
///   [`default_chuck_tolerance_specs`], whose entries are explicitly tagged
///   [`ToleranceSpecProvenance::ExploratoryTemplateDefault`] (blocking release verification).
/// - Plain unthreaded `CircularHolePattern` features are NEVER silently promoted to release-grade
///   fastener preloads (`FastenerSpecProvenance::UnknownExploratory`).
pub fn infer_scan_params_from_part(
    part: &PartDocument,
) -> (ScanLoadCase, Vec<ToleranceParameterSpec>) {
    let mut lc = ScanLoadCase::default();
    let extracted = extract_bound_tolerances_from_part(part, None);
    let specs = if extracted.is_empty() {
        default_chuck_tolerance_specs()
    } else {
        extracted
    };
    if let Some(cand) = find_largest_circular_hole_pattern_in_part(part) {
        apply_inferred_hole_pattern_unverified(&mut lc, &cand);
    } else if let Some(b0) = lc.bolts.first_mut() {
        b0.bolt_size_label =
            "UNKNOWN (no bolted hole pattern found; explicit thread & strength class required)"
                .into();
        b0.preload_per_bolt_n = UNVERIFIED_EXPLORATORY_SCREENING_PRELOAD_N;
        b0.provenance = FastenerSpecProvenance::UnknownExploratory {
            nominal_hole_dia_mm: 0.0,
            candidate_interpretations: Vec::new(),
            reason: format!(
                "Part '{}' contains no verified bolted joint specification; explicit thread designation, ISO 898-1 strength class, and structural interface role are required.",
                part.name
            ),
        };
    }
    (lc, specs)
}

/// Derives `ScanLoadCase` geometry parameters and real bound tolerance specifications from an
/// [`AssemblyDocument`] and optional rebuilt output.
///
/// Extracts bound PMI dimensional/GD&T tolerances from unsuppressed embedded parts AND
/// tolerance-bearing assembly mates (`LimitDistance`), falling back to explicitly tagged
/// [`ToleranceSpecProvenance::ExploratoryTemplateDefault`] specs ONLY when zero assembly/part
/// tolerances exist.
pub fn infer_scan_params_from_assembly(
    asm: &AssemblyDocument,
    build: Option<&AssemblyBuildOutput>,
) -> (ScanLoadCase, Vec<ToleranceParameterSpec>) {
    let mut lc = ScanLoadCase::default();
    let extracted = extract_bound_tolerances_from_assembly(asm);
    let specs = if extracted.is_empty() {
        default_chuck_tolerance_specs()
    } else {
        extracted
    };

    // 1. Inspect parametric feature trees inside embedded components for bolt circles & bores
    let mut best_bolt_circle: Option<InferredHoleCircleCandidate> = None;
    for comp in &asm.components {
        if comp.suppressed {
            continue;
        }
        if let ComponentSource::EmbeddedPart(part) = &comp.source {
            if let Some(cand) = find_largest_circular_hole_pattern_in_part(part) {
                let replace = best_bolt_circle
                    .as_ref()
                    .is_none_or(|prev| cand.bolt_circle_dia_mm > prev.bolt_circle_dia_mm);
                if replace {
                    best_bolt_circle = Some(cand);
                }
            }
        }
    }

    if let Some(ref cand) = best_bolt_circle {
        apply_inferred_hole_pattern_unverified(&mut lc, cand);
    } else if let Some(b0) = lc.bolts.first_mut() {
        b0.bolt_size_label =
            "UNKNOWN (no bolted hole pattern found; explicit thread & strength class required)"
                .into();
        b0.preload_per_bolt_n = UNVERIFIED_EXPLORATORY_SCREENING_PRELOAD_N;
        b0.provenance = FastenerSpecProvenance::UnknownExploratory {
            nominal_hole_dia_mm: 0.0,
            candidate_interpretations: Vec::new(),
            reason: format!(
                "Assembly '{}' contains no identified bolted hole pattern; explicit thread designation, ISO 898-1 strength class, structural interface role, and BoltGeometryBinding are required.",
                asm.name
            ),
        };
        b0.geometry_binding = None;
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
                    b0.bolt_size_label =
                        "UNKNOWN (BCD estimated from outer radius; explicit thread & strength class required)"
                            .into();
                    b0.preload_per_bolt_n = UNVERIFIED_EXPLORATORY_SCREENING_PRELOAD_N;
                    b0.provenance = FastenerSpecProvenance::UnknownExploratory {
                        nominal_hole_dia_mm: 0.0,
                        candidate_interpretations: Vec::new(),
                        reason: format!(
                            "Bolt circle diameter {:.1} mm estimated from outer radius on assembly '{}' without explicit fastener metadata.",
                            b0.bolt_circle_dia_mm, asm.name
                        ),
                    };
                }
            }
        }
        if let Some(cl) = inferred_cone_len {
            lc.cone_contact_length_mm = cl.clamp(12.0, 120.0);
        }
    }

    (lc, specs)
}

/// Converts an explicit tolerance value with engineering `unit` into the canonical physical unit
/// consumed by the 360° analytical solver for `category`:
/// - `ConeAnglePairing` -> `arcmin` (accepts `arcmin`, `deg`, `rad`, `arcsec`, or linear `mm`/`µm` chord on `cone_contact_length_mm`)
/// - `EndstopFlatness | PistonGuideClearance | SegmentWallThickness` -> `µm` (`mm`, `µm`/`um`, `m`)
/// - `ElastomerSlotWidth | NonFunctionalPocket` -> `mm` (`mm`, `µm`/`um`, `m`)
///
/// Rejects empty, unknown, non-finite, negative, or dimensionally incompatible units fail-closed.
pub fn convert_tolerance_to_category_unit(
    category: ToleranceCategory,
    value: f64,
    unit: &str,
    cone_contact_length_mm: f64,
) -> Result<f64, String> {
    if !value.is_finite() || value < 0.0 {
        return Err(format!(
            "{TOLERANCE_SPEC_UNIT_INVALID_CODE}: Toleranzwert ({value}) ist nicht endlich oder negativ"
        ));
    }
    let u = unit.trim().to_ascii_lowercase();
    if u.is_empty() {
        return Err(format!(
            "{TOLERANCE_SPEC_UNIT_INVALID_CODE}: Explizite Einheit fehlt fuer Kategorie {category:?}"
        ));
    }
    match category {
        ToleranceCategory::ConeAnglePairing => match u.as_str() {
            "arcmin" | "'" | "min" => Ok(value),
            "deg" | "°" => Ok(value * 60.0),
            "rad" => Ok(value.to_degrees() * 60.0),
            "arcsec" | "\"" => Ok(value / 60.0),
            "mm" => {
                let len = if cone_contact_length_mm.is_finite() && cone_contact_length_mm > 1.0 {
                    cone_contact_length_mm
                } else {
                    40.0
                };
                Ok((value / len).atan().to_degrees() * 60.0)
            }
            "µm" | "um" | "micrometer" | "micrometers" => {
                let len = if cone_contact_length_mm.is_finite() && cone_contact_length_mm > 1.0 {
                    cone_contact_length_mm
                } else {
                    40.0
                };
                Ok(((value * 1.0e-3) / len).atan().to_degrees() * 60.0)
            }
            _ => Err(format!(
                "{TOLERANCE_SPEC_UNIT_INVALID_CODE}: Ungueltige Winkeleinheit '{unit}' fuer ConeAnglePairing"
            )),
        },
        ToleranceCategory::EndstopFlatness
        | ToleranceCategory::PistonGuideClearance
        | ToleranceCategory::SegmentWallThickness => match u.as_str() {
            "µm" | "um" | "micrometer" | "micrometers" => Ok(value),
            "mm" => Ok(value * 1_000.0),
            "m" => Ok(value * 1_000_000.0),
            _ => Err(format!(
                "{TOLERANCE_SPEC_UNIT_INVALID_CODE}: Ungueltige lineare Einheit '{unit}' fuer {category:?} (erwartet 'mm' oder 'µm')"
            )),
        },
        ToleranceCategory::ElastomerSlotWidth | ToleranceCategory::NonFunctionalPocket => {
            match u.as_str() {
                "mm" => Ok(value),
                "µm" | "um" | "micrometer" | "micrometers" => Ok(value * 1.0e-3),
                "m" => Ok(value * 1_000.0),
                _ => Err(format!(
                    "{TOLERANCE_SPEC_UNIT_INVALID_CODE}: Ungueltige lineare Einheit '{unit}' fuer {category:?} (erwartet 'mm' oder 'µm')"
                )),
            }
        }
    }
}

/// Validates provenance, target binding uniqueness, explicit units, and finite values across all
/// tolerance specs. Returns `(all_tolerances_bound, diagnostics)`.
///
/// Fails closed (`all_tolerances_bound = false`) on empty specs, `ExploratoryTemplateDefault`,
/// `UnknownUnbound`, `ExplicitManualOverride` without CAD binding, duplicate `spec_id`, invalid
/// units, or missing concrete CAD target references.
pub fn audit_tolerance_specs_binding(
    specs: &[ToleranceParameterSpec],
    cone_contact_length_mm: f64,
) -> (bool, Vec<String>) {
    let mut diags: Vec<String> = Vec::new();
    if specs.is_empty() {
        diags.push(format!(
            "{TOLERANCE_SPEC_EXPLORATORY_DEFAULT_CODE}: Keine Toleranzspezifikationen uebergeben — Fallback auf explorative Standard-Vorlagen (NICHT freigabefaehig)."
        ));
        return (false, diags);
    }

    let mut all_bound = true;
    let mut seen_spec_ids: HashSet<String> = HashSet::new();

    for (idx, spec) in specs.iter().enumerate() {
        if let Some(ref sid) = spec.spec_id {
            let trimmed = sid.trim();
            if !trimmed.is_empty() && !seen_spec_ids.insert(trimmed.to_string()) {
                all_bound = false;
                diags.push(format!(
                    "{TOLERANCE_SPEC_AMBIGUOUS_BINDING_CODE}: Doppelte spec_id '{trimmed}' bei Toleranz #{idx} ('{}') — mehrdeutige Bindung blockiert.",
                    spec.name
                ));
            }
        }

        if let Err(u_err) = convert_tolerance_to_category_unit(
            spec.category,
            spec.current_tol,
            &spec.unit,
            cone_contact_length_mm,
        ) {
            all_bound = false;
            diags.push(format!("Toleranz #{idx} ('{}'): {u_err}", spec.name));
        }

        match spec.provenance {
            ToleranceSpecProvenance::ExploratoryTemplateDefault => {
                all_bound = false;
                diags.push(format!(
                    "{TOLERANCE_SPEC_EXPLORATORY_DEFAULT_CODE}: Toleranz #{idx} ('{}') stammt aus explorativer Standard-Vorlage (keine echte CAD/PMI-Bindung).",
                    spec.name
                ));
            }
            ToleranceSpecProvenance::UnknownUnbound => {
                all_bound = false;
                diags.push(format!(
                    "{TOLERANCE_SPEC_UNBOUND_CODE}: Toleranz #{idx} ('{}') ist ungebunden oder mehrdeutig (UnknownUnbound — keine Fertigungsfreigabe).",
                    spec.name
                ));
            }
            ToleranceSpecProvenance::ExplicitManualOverride => {
                all_bound = false;
                diags.push(format!(
                    "{TOLERANCE_SPEC_MANUAL_OVERRIDE_CODE}: Toleranz #{idx} ('{}') ist ein manueller Override (nicht direkt an CAD-PMI/Baugruppe gebunden).",
                    spec.name
                ));
            }
            ToleranceSpecProvenance::BoundPmiDimension
            | ToleranceSpecProvenance::BoundPmiGdt
            | ToleranceSpecProvenance::BoundIso286Fit
            | ToleranceSpecProvenance::BoundAssemblyConstraint => {
                let has_target = spec
                    .binding_target
                    .as_ref()
                    .is_some_and(ToleranceBindingTarget::has_concrete_cad_target);
                if !has_target {
                    all_bound = false;
                    diags.push(format!(
                        "{TOLERANCE_SPEC_UNBOUND_CODE}: Toleranz #{idx} ('{}') deklariert {:?}, aber binding_target enthaelt keine konkrete CAD-Zielreferenz (Face/TNP/Feature/PMI/Mate).",
                        spec.name, spec.provenance
                    ));
                }
            }
        }
    }

    (all_bound, diags)
}

/// Fail-closed gate verifying that EVERY tolerance spec is authentically CAD-bound with valid
/// units and zero ambiguity.
pub fn validate_tolerance_specs_binding(
    specs: &[ToleranceParameterSpec],
) -> Result<(), Vec<String>> {
    let (all_bound, diags) = audit_tolerance_specs_binding(specs, 42.0);
    if all_bound && diags.is_empty() {
        Ok(())
    } else {
        Err(diags)
    }
}

/// Resolves and verifies every spec's [`ToleranceBindingTarget`] against the live rebuilt
/// [`PartDocument`] (`build.mesh.faces`, `build.tnp_registry`, `doc.features`, `doc.pmi_gdt`,
/// `doc.pmi_dimensions`).
///
/// Any spec claiming CAD-bound provenance (`BoundPmiDimension`, `BoundPmiGdt`, `BoundIso286Fit`,
/// `BoundAssemblyConstraint`) whose target fails live verification (e.g. `face_id = 999999` on a
/// 25-face part, deleted/stale TNP key, renumbered face mismatch, missing feature/PMI entity) is
/// downgraded fail-closed to [`ToleranceSpecProvenance::UnknownUnbound`] so it NEVER reports as
/// `bound`!
pub fn resolve_bound_tolerance_specs(
    specs: &[ToleranceParameterSpec],
    doc: &PartDocument,
    build: &crate::eval::RebuildOutput,
) -> (
    Vec<ToleranceParameterSpec>,
    Vec<ToleranceTargetBindingReport>,
) {
    let mut resolved_specs = Vec::with_capacity(specs.len());
    let mut reports = Vec::with_capacity(specs.len());

    for spec in specs {
        let mut out_spec = spec.clone();
        let mut rep = match spec.binding_target.as_ref() {
            Some(target) => validate_binding_target_against_live_model(target, doc, build, None),
            None => ToleranceTargetBindingReport {
                spec_id: spec.spec_id.clone(),
                spec_name: spec.name.clone(),
                status: ToleranceTargetValidationStatus::Unbound,
                resolved_face_id: None,
                live_face_count: build.mesh.faces.len(),
                diagnostic_code: Some(TOLERANCE_SPEC_UNBOUND_CODE.to_string()),
                detail: format!(
                    "Toleranz '{}' besitzt kein binding_target (ungebunden).",
                    spec.name
                ),
            },
        };
        if rep.spec_id.is_none() {
            rep.spec_id = spec.spec_id.clone();
        }
        rep.spec_name = spec.name.clone();

        if out_spec.provenance.is_cad_bound() && !rep.is_bound_verified() {
            out_spec.provenance = ToleranceSpecProvenance::UnknownUnbound;
        }
        resolved_specs.push(out_spec);
        reports.push(rep);
    }

    (resolved_specs, reports)
}

/// Authoritative live-model binding audit combining syntactic/unit/duplicate checks with real
/// B-Rep / TNP / feature / PMI target verification against `(doc, build)`.
pub fn audit_tolerance_specs_binding_against_live_part(
    specs: &[ToleranceParameterSpec],
    doc: &PartDocument,
    build: &crate::eval::RebuildOutput,
    cone_contact_length_mm: f64,
) -> (bool, Vec<String>, Vec<ToleranceTargetBindingReport>) {
    if specs.is_empty() {
        let (all_b, diags) = audit_tolerance_specs_binding(specs, cone_contact_length_mm);
        return (all_b, diags, Vec::new());
    }

    let (resolved_specs, reports) = resolve_bound_tolerance_specs(specs, doc, build);
    let (mut all_bound, mut diags) =
        audit_tolerance_specs_binding(&resolved_specs, cone_contact_length_mm);

    for (idx, (orig_spec, rep)) in specs.iter().zip(reports.iter()).enumerate() {
        let needs_live_diag = !rep.is_bound_verified()
            && (orig_spec.provenance.is_cad_bound() || orig_spec.binding_target.is_some());
        if needs_live_diag {
            all_bound = false;
            let code = rep
                .diagnostic_code
                .as_deref()
                .unwrap_or(TOLERANCE_SPEC_UNBOUND_CODE);
            diags.push(format!(
                "{code}: Toleranz #{idx} ('{}') Live-Modell-Pruefung fehlgeschlagen ({:?}): {}",
                orig_spec.name, rep.status, rep.detail
            ));
        }
    }

    (all_bound, diags, reports)
}

fn find_embedded_component_part(
    asm: &AssemblyDocument,
    component_id: u32,
) -> Option<&PartDocument> {
    for comp in &asm.components {
        if comp.suppressed {
            continue;
        }
        if comp.id == component_id {
            if let ComponentSource::EmbeddedPart(ref p) = comp.source {
                return Some(p);
            }
            return None;
        }
        if let ComponentSource::SubAssembly(ref sub) = comp.source {
            if let Some(found) = find_embedded_component_part(sub, component_id) {
                return Some(found);
            }
        }
    }
    None
}

fn validate_assembly_specs_against_live_assembly(
    asm: &AssemblyDocument,
    specs: &[ToleranceParameterSpec],
) -> (
    Vec<ToleranceParameterSpec>,
    Vec<String>,
    Vec<ToleranceTargetBindingReport>,
) {
    let mut resolved = Vec::with_capacity(specs.len());
    let mut extra_diags = Vec::new();
    let mut reports = Vec::with_capacity(specs.len());
    let mut part_build_cache: HashMap<u32, crate::eval::RebuildOutput> = HashMap::new();

    for (idx, spec) in specs.iter().enumerate() {
        let mut out_spec = spec.clone();
        if let Some(ref target) = spec.binding_target {
            if let Some(mid) = target.assembly_mate_id {
                let mate_ok = asm.mates.iter().any(|m| m.id == mid && !m.suppressed);
                let comp_ok = target
                    .component_id
                    .is_none_or(|cid| asm.components.iter().any(|c| c.id == cid && !c.suppressed));
                let (status, detail) = if !mate_ok {
                    (
                        ToleranceTargetValidationStatus::InvalidFeatureId,
                        format!(
                            "Assembly-Mate #{mid} existiert nicht oder ist in '{}' unterdrueckt.",
                            asm.name
                        ),
                    )
                } else if !comp_ok {
                    (
                        ToleranceTargetValidationStatus::InvalidFeatureId,
                        format!(
                            "Komponente #{:?} fuer Mate #{mid} existiert nicht oder ist in '{}' unterdrueckt.",
                            target.component_id, asm.name
                        ),
                    )
                } else {
                    (
                        ToleranceTargetValidationStatus::BoundVerified,
                        format!("Assembly-Mate #{mid} in '{}' live verifiziert.", asm.name),
                    )
                };
                let rep = ToleranceTargetBindingReport {
                    spec_id: spec.spec_id.clone(),
                    spec_name: spec.name.clone(),
                    status,
                    resolved_face_id: None,
                    live_face_count: 0,
                    diagnostic_code: status.diagnostic_code().map(str::to_string),
                    detail,
                };
                if out_spec.provenance.is_cad_bound() && !rep.is_bound_verified() {
                    out_spec.provenance = ToleranceSpecProvenance::UnknownUnbound;
                    if let Some(ref code) = rep.diagnostic_code {
                        extra_diags.push(format!(
                            "{code}: Toleranz #{idx} ('{}') Assembly-Live-Pruefung fehlgeschlagen: {}",
                            spec.name, rep.detail
                        ));
                    }
                }
                resolved.push(out_spec);
                reports.push(rep);
                continue;
            }

            if let Some(cid) = target.component_id {
                if let Some(part) = find_embedded_component_part(asm, cid) {
                    let live_build = part_build_cache
                        .entry(cid)
                        .or_insert_with(|| part.rebuild(0.3));
                    let mut rep =
                        validate_binding_target_against_live_model(target, part, live_build, None);
                    if rep.spec_id.is_none() {
                        rep.spec_id = spec.spec_id.clone();
                    }
                    rep.spec_name = spec.name.clone();
                    if out_spec.provenance.is_cad_bound() && !rep.is_bound_verified() {
                        out_spec.provenance = ToleranceSpecProvenance::UnknownUnbound;
                        let code = rep
                            .diagnostic_code
                            .as_deref()
                            .unwrap_or(TOLERANCE_SPEC_UNBOUND_CODE);
                        extra_diags.push(format!(
                            "{code}: Toleranz #{idx} ('{}') Komponenten-Live-Pruefung fehlgeschlagen ({:?}): {}",
                            spec.name, rep.status, rep.detail
                        ));
                    }
                    resolved.push(out_spec);
                    reports.push(rep);
                    continue;
                } else if out_spec.provenance.is_cad_bound() {
                    let rep = ToleranceTargetBindingReport {
                        spec_id: spec.spec_id.clone(),
                        spec_name: spec.name.clone(),
                        status: ToleranceTargetValidationStatus::InvalidFeatureId,
                        resolved_face_id: None,
                        live_face_count: 0,
                        diagnostic_code: Some(TOLERANCE_TARGET_INVALID_FEATURE_ID_CODE.to_string()),
                        detail: format!(
                            "Eingebettete Komponente #{cid} existiert nicht oder ist in '{}' unterdrueckt.",
                            asm.name
                        ),
                    };
                    out_spec.provenance = ToleranceSpecProvenance::UnknownUnbound;
                    extra_diags.push(format!(
                        "{TOLERANCE_TARGET_INVALID_FEATURE_ID_CODE}: Toleranz #{idx} ('{}'): {}",
                        spec.name, rep.detail
                    ));
                    resolved.push(out_spec);
                    reports.push(rep);
                    continue;
                }
            }
        }
        resolved.push(out_spec);
    }

    (resolved, extra_diags, reports)
}

fn canonical_sha256_of_serializable<T: Serialize>(value: &T, tag: &str) -> String {
    let mut canonical = String::with_capacity(512);
    match crate::cache::canonical_serde::to_canonical_value(value) {
        Ok(v) => crate::cache::write_canonical_json(&v, &mut canonical),
        Err(e) => {
            let _ = write!(canonical, "__serde_err:{tag}:{e}");
        }
    }
    crate::drawing::sha256_hex(canonical.as_bytes())
}

fn finalize_tolerance_scan_identity(mut id: ToleranceScanIdentity) -> ToleranceScanIdentity {
    let payload = format!(
        "tol_scan_id_v1|scope:{}|target:{}|brep:{}|specs:{}|lc:{}|n:{}|seed:{}|cfg:{:?}|rev:{}",
        id.scope,
        id.target_name,
        id.geometry_brep_sha256,
        id.tolerance_specs_sha256,
        id.load_case_sha256,
        id.sample_count,
        id.halton_seed,
        id.active_configuration,
        id.revision_sha256
    );
    id.combined_identity_sha256 = crate::drawing::sha256_hex(payload.as_bytes());
    id
}

/// Computes the deterministic content-addressed [`ToleranceScanIdentity`] for a [`PartDocument`],
/// binding geometry/B-Rep SHA, tolerance specs, load case, sample count, Halton seed, active
/// configuration, and complete document revision so any edit or reopen invalidates stale scans.
pub fn compute_tolerance_scan_identity_part(
    part: &PartDocument,
    solid: Option<&BrepSolid>,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
) -> ToleranceScanIdentity {
    let geometry_brep_sha256 = match solid {
        Some(s) => s
            .canonical_brep_sha256()
            .unwrap_or_else(|_| "BREP_SHA_ERROR".to_string()),
        None => canonical_sha256_of_serializable(
            &(
                &part.features,
                &part.parameters,
                &part.parameter_bindings,
                part.rollback_count,
                &part.active_configuration,
            ),
            "part_geom_fallback",
        ),
    };
    let active_specs: Vec<ToleranceParameterSpec> = if specs.is_empty() {
        default_chuck_tolerance_specs()
    } else {
        specs.to_vec()
    };
    let tolerance_specs_sha256 = canonical_sha256_of_serializable(&active_specs, "tol_specs");
    let load_case_sha256 = canonical_sha256_of_serializable(load_case, "load_case");
    let revision_sha256 = canonical_sha256_of_serializable(part, "part_doc");
    finalize_tolerance_scan_identity(ToleranceScanIdentity {
        scope: "part".into(),
        target_name: part.name.clone(),
        geometry_brep_sha256,
        tolerance_specs_sha256,
        load_case_sha256,
        sample_count: sample_count.clamp(16, 100_000),
        halton_seed,
        active_configuration: part.active_configuration.clone(),
        revision_sha256,
        combined_identity_sha256: String::new(),
    })
}

/// Computes the deterministic content-addressed [`ToleranceScanIdentity`] for an [`AssemblyDocument`]
/// and optional rebuilt output, invalidating immediately on any component geometry, mate,
/// tolerance, load case, configuration, seed, or reopen change.
pub fn compute_tolerance_scan_identity_assembly(
    asm: &AssemblyDocument,
    build: Option<&AssemblyBuildOutput>,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
) -> ToleranceScanIdentity {
    let geometry_brep_sha256 = if let Some(out) = build {
        let mut geom_payload = String::with_capacity(512);
        let _ = write!(
            geom_payload,
            "asm_build:{}|mass:{:.6}|comps:{}",
            asm.name,
            out.total_mass_grams,
            out.components.len()
        );
        for c in &out.components {
            let _ = write!(
                geom_payload,
                "|c{}:{}:{:.6},{:.6},{:.6}:{:.6},{:.6},{:.6}:{:.6}:f{}:v{}",
                c.id,
                c.name,
                c.translation_mm[0],
                c.translation_mm[1],
                c.translation_mm[2],
                c.rotation_deg[0],
                c.rotation_deg[1],
                c.rotation_deg[2],
                c.mass_grams,
                c.mesh.faces.len(),
                c.mesh.positions.len()
            );
        }
        crate::drawing::sha256_hex(geom_payload.as_bytes())
    } else {
        canonical_sha256_of_serializable(&(&asm.components, &asm.mates, &asm.patterns), "asm_geom")
    };
    let active_specs: Vec<ToleranceParameterSpec> = if specs.is_empty() {
        default_chuck_tolerance_specs()
    } else {
        specs.to_vec()
    };
    let tolerance_specs_sha256 = canonical_sha256_of_serializable(&active_specs, "tol_specs");
    let load_case_sha256 = canonical_sha256_of_serializable(load_case, "load_case");
    let revision_sha256 = canonical_sha256_of_serializable(asm, "asm_doc");
    finalize_tolerance_scan_identity(ToleranceScanIdentity {
        scope: "assembly".into(),
        target_name: asm.name.clone(),
        geometry_brep_sha256,
        tolerance_specs_sha256,
        load_case_sha256,
        sample_count: sample_count.clamp(16, 100_000),
        halton_seed,
        active_configuration: asm.active_configuration.clone(),
        revision_sha256,
        combined_identity_sha256: String::new(),
    })
}

/// Returns `true` ONLY when `report.scan_identity` matches `current_identity` cryptographically
/// (`combined_identity_sha256` exact match and non-empty). Any geometry, tolerance, load,
/// configuration, seed, or reopen change returns `false` (stale).
pub fn is_scan_fresh_for_identity(
    report: &ToleranceScanReport,
    current_identity: &ToleranceScanIdentity,
) -> bool {
    report.scan_identity.as_ref().is_some_and(|id| {
        !id.combined_identity_sha256.is_empty()
            && id.combined_identity_sha256 == current_identity.combined_identity_sha256
    })
}

/// Runs a release-grade 360° tolerance scan, **failing closed** if any bolt specification fails
/// [`validate_tolerance_scan_release_readiness`] (e.g. unverified / ambiguous nominal hole bore).
pub fn run_release_grade_tolerance_scan(
    assembly_name: &str,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
) -> Result<ToleranceScanReport, Vec<String>> {
    validate_tolerance_scan_release_readiness(load_case)?;
    Ok(run_assembly_tolerance_scan(
        assembly_name,
        load_case,
        specs,
        sample_count,
    ))
}

/// Strict release-grade 360° tolerance scan failing closed unless BOTH fastener/load-contract
/// validation AND CAD tolerance-binding validation ([`validate_tolerance_specs_binding`]) pass!
pub fn run_release_grade_bound_tolerance_scan(
    assembly_name: &str,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
    scan_identity: Option<ToleranceScanIdentity>,
) -> Result<ToleranceScanReport, Vec<String>> {
    let mut errs = Vec::new();
    if let Err(lc_errs) = validate_tolerance_scan_release_readiness(load_case) {
        errs.extend(lc_errs);
    }
    if let Err(tol_errs) = validate_tolerance_specs_binding(specs) {
        errs.extend(tol_errs);
    }
    if !errs.is_empty() {
        return Err(errs);
    }
    Ok(run_assembly_tolerance_scan_with_options(
        assembly_name,
        load_case,
        specs,
        sample_count,
        halton_seed,
        scan_identity,
    ))
}

/// Validates that a rebuilt [`PartDocument`] contains a real, finite, positive-volume 3D solid
/// (`solid.is_some()`, `volume_mm3 > 1e-6`, finite non-degenerate bounding box) before executing
/// any tolerance scan, 3D Monte-Carlo simulation, or clamping analysis.
///
/// Fails closed with `Err(CoreError::InvalidDocument(...))` so empty 0-feature or zero-volume
/// documents NEVER fabricate synthetic `Cpk` or clamping-force PASS reports.
pub fn validate_part_geometry_for_tolerance_scan(
    part: &PartDocument,
    build: &crate::eval::RebuildOutput,
) -> Result<(), CoreError> {
    if build.solid.is_none() {
        return Err(CoreError::InvalidDocument(format!(
            "{TOLERANCE_GEOMETRY_INVALID_CODE}: Bauteil '{}' enthält keinen gültigen 3D-Volumenkörper (solid=None, {} Features) — Toleranz-Scan abgelehnt.",
            part.name,
            part.features.len()
        )));
    }
    let mp = &build.mass_props;
    if !mp.volume_mm3.is_finite() || mp.volume_mm3 <= 1e-6 {
        return Err(CoreError::InvalidDocument(format!(
            "{TOLERANCE_GEOMETRY_INVALID_CODE}: Bauteil '{}' hat ungültiges Volumen ({:.6} mm³ <= 1e-6 mm³) — Toleranz-Scan abgelehnt.",
            part.name, mp.volume_mm3
        )));
    }
    for k in 0..3 {
        let lo = mp.bbox_min[k];
        let hi = mp.bbox_max[k];
        if !lo.is_finite() || !hi.is_finite() || (hi - lo) <= 1e-6 {
            return Err(CoreError::InvalidDocument(format!(
                "{TOLERANCE_GEOMETRY_INVALID_CODE}: Bauteil '{}' hat nicht-endliche oder degenerierte Bounding-Box (Achse {k}: [{lo}, {hi}]) — Toleranz-Scan abgelehnt.",
                part.name
            )));
        }
    }
    Ok(())
}

fn assembly_has_non_empty_active_component(asm: &AssemblyDocument) -> bool {
    asm.components.iter().any(|comp| {
        if comp.suppressed {
            return false;
        }
        match &comp.source {
            ComponentSource::EmbeddedPart(part) => part.features.iter().any(|f| !f.suppressed),
            ComponentSource::SubAssembly(sub) => assembly_has_non_empty_active_component(sub),
            ComponentSource::StepFile { path } => !path.to_string_lossy().trim().is_empty(),
        }
    })
}

/// Validates that an [`AssemblyDocument`] (and optional [`AssemblyBuildOutput`]) contains at least
/// one active component with real, finite, positive-volume 3D solid geometry.
pub fn validate_assembly_geometry_for_tolerance_scan(
    asm: &AssemblyDocument,
    build: Option<&AssemblyBuildOutput>,
) -> Result<(), CoreError> {
    let active_count = asm.components.iter().filter(|c| !c.suppressed).count();
    if active_count == 0 {
        return Err(CoreError::InvalidDocument(format!(
            "{TOLERANCE_GEOMETRY_INVALID_CODE}: Baugruppe '{}' enthält keine aktiven Komponenten — Toleranz-Scan abgelehnt.",
            asm.name
        )));
    }
    if let Some(out) = build {
        if out.components.is_empty() {
            return Err(CoreError::InvalidDocument(format!(
                "{TOLERANCE_GEOMETRY_INVALID_CODE}: Baugruppe '{}' erzeugt keine gebauten 3D-Komponenten — Toleranz-Scan abgelehnt.",
                asm.name
            )));
        }
        let total_vol: f64 = out
            .components
            .iter()
            .filter(|c| c.volume_mm3.is_finite() && c.volume_mm3 > 0.0)
            .map(|c| c.volume_mm3)
            .sum();
        if !total_vol.is_finite() || total_vol <= 1e-6 {
            return Err(CoreError::InvalidDocument(format!(
                "{TOLERANCE_GEOMETRY_INVALID_CODE}: Baugruppe '{}' hat Gesamtvolumen {:.6} mm³ <= 1e-6 mm³ — Toleranz-Scan abgelehnt.",
                asm.name, total_vol
            )));
        }
    } else if !assembly_has_non_empty_active_component(asm) {
        return Err(CoreError::InvalidDocument(format!(
            "{TOLERANCE_GEOMETRY_INVALID_CODE}: Alle aktiven Komponenten in Baugruppe '{}' sind leer (0 Features) — Toleranz-Scan abgelehnt.",
            asm.name
        )));
    }
    Ok(())
}

fn make_rejected_geometry_scan_report(
    name: &str,
    load_case: &ScanLoadCase,
    halton_seed: u64,
    scan_identity: Option<ToleranceScanIdentity>,
    reason: String,
) -> ToleranceScanReport {
    let target_max_runout_um = if load_case.target_max_runout_um.is_finite() {
        load_case.target_max_runout_um
    } else {
        0.0
    };
    ToleranceScanReport {
        assembly_name: name.to_string(),
        sample_count: 0,
        effective_radial_clamping_force_n: 0.0,
        centrifugal_loss_n: 0.0,
        rigid_worst_case_runout_um: 0.0,
        elastic_mean_runout_um: 0.0,
        elastic_p99_runout_um: 0.0,
        elastic_averaging_gain_pct: 0.0,
        cone_contact_bearing_pct: 0.0,
        cone_edge_loading_risk: true,
        cone_wear_work_mj_per_cycle: 0.0,
        bolt_lift_off_safety_factor: 0.0,
        max_joint_gap_opening_um: 0.0,
        chip_coolant_ingress_risk: false,
        overconstraint_detected: false,
        overconstraint_relief_um: 0.0,
        total_safe_cost_saving_pct: 0.0,
        items: Vec::new(),
        release_grade_fastener_verified: false,
        fastener_spec_diagnostics: vec![reason.clone()],
        load_contract: LoadContractAudit::default(),
        halton_seed,
        scan_identity,
        all_tolerances_bound: false,
        release_grade_tolerance_verified: false,
        tolerance_binding_diagnostics: vec![reason.clone()],
        using_exploratory_template_defaults: false,
        pmi_bound_spec_count: 0,
        exploratory_template_warning: None,
        target_binding_reports: Vec::new(),
        target_max_runout_um,
        target_runout_met: false,
        passed: false,
        overall_verdict: crate::verify::OverallEngineeringVerdict::Fail,
        verdict_reason: reason.clone(),
        geometry_valid: false,
        geometry_rejection_reason: Some(reason),
    }
}

/// Default 3D Monte-Carlo configuration for part/assembly tolerance checks using production
/// capability floor `min_required_cpk = 1.33`.
pub fn default_part_monte_carlo_config() -> crate::metrology::MonteCarlo3DConfig {
    crate::metrology::MonteCarlo3DConfig {
        min_required_cpk: DEFAULT_MIN_REQUIRED_CPK_PRODUCTION,
        ..crate::metrology::MonteCarlo3DConfig::default()
    }
}

fn finalize_monte_carlo_part_report(
    part_name: String,
    cfg: &crate::metrology::MonteCarlo3DConfig,
) -> MonteCarlo3dPartReport {
    let mut report = crate::metrology::run_3d_tolerance_monte_carlo(cfg);
    let target_valid = cfg.target_max_tir_um.is_finite() && cfg.target_max_tir_um > 0.0;
    let target_max_runout_um = if cfg.target_max_tir_um.is_finite() {
        cfg.target_max_tir_um
    } else {
        0.0
    };
    let min_required_cpk = if cfg.min_required_cpk.is_finite() && cfg.min_required_cpk > 0.0 {
        cfg.min_required_cpk
    } else {
        DEFAULT_MIN_REQUIRED_CPK_PRODUCTION
    };
    let target_runout_met = target_valid
        && report.sample_count > 0
        && report.p9973_tir_um.is_finite()
        && report.p9973_tir_um <= cfg.target_max_tir_um;
    let effective_cpk = if report.cpk.is_finite() && report.cpk_quantile.is_finite() {
        report.cpk.min(report.cpk_quantile)
    } else {
        f64::NAN
    };
    let cpk_target_met =
        report.sample_count > 0 && effective_cpk.is_finite() && effective_cpk >= min_required_cpk;

    let (overall_verdict, verdict_reason) = if report.status
        == crate::metrology::MetrologyStatus::NotVerified
        || report.sample_count == 0
    {
        report.passed = false;
        (
            crate::verify::OverallEngineeringVerdict::NotVerified,
            report.summary_de.clone(),
        )
    } else if !target_runout_met {
        report.passed = false;
        report.status = crate::metrology::MetrologyStatus::Fail;
        (
            crate::verify::OverallEngineeringVerdict::Fail,
            format!(
                "3D-Monte-Carlo Rundlauf P99.73 ({:.2} µm) überschreitet Zielwert ({:.2} µm)",
                report.p9973_tir_um, target_max_runout_um
            ),
        )
    } else if !cpk_target_met {
        report.passed = false;
        report.status = crate::metrology::MetrologyStatus::Fail;
        (
            crate::verify::OverallEngineeringVerdict::Fail,
            format!(
                "3D-Monte-Carlo Prozessfähigkeit Cpk ({:.2}, Quantil {:.2}) unterschreitet Mindestwert ({:.2})",
                report.cpk, report.cpk_quantile, min_required_cpk
            ),
        )
    } else {
        report.passed = true;
        report.status = crate::metrology::MetrologyStatus::Pass;
        (
            crate::verify::OverallEngineeringVerdict::Pass,
            format!(
                "3D-Monte-Carlo bestanden: P99.73 ({:.2} µm) <= Zielwert ({:.2} µm) und Cpk ({:.2}) >= {:.2}",
                report.p9973_tir_um, target_max_runout_um, effective_cpk, min_required_cpk
            ),
        )
    };

    MonteCarlo3dPartReport {
        report,
        part_name,
        geometry_valid: true,
        target_max_runout_um,
        target_runout_met,
        min_required_cpk,
        cpk_target_met,
        overall_verdict,
        verdict_reason,
    }
}

/// Runs a 3D statistical tolerance Monte-Carlo simulation bound to a live [`PartDocument`] and its
/// [`crate::eval::RebuildOutput`], failing closed (`Err`) whenever geometry is empty, zero-volume,
/// or has a non-finite/degenerate bounding box.
pub fn run_3d_monte_carlo_for_part_checked(
    part: &PartDocument,
    build: &crate::eval::RebuildOutput,
    cfg: &crate::metrology::MonteCarlo3DConfig,
) -> Result<MonteCarlo3dPartReport, CoreError> {
    validate_part_geometry_for_tolerance_scan(part, build)?;
    Ok(finalize_monte_carlo_part_report(part.name.clone(), cfg))
}

/// Runs a 3D statistical tolerance Monte-Carlo simulation bound to an [`AssemblyDocument`] and
/// optional [`AssemblyBuildOutput`], failing closed (`Err`) on empty/zero-volume assemblies.
pub fn run_3d_monte_carlo_for_assembly_checked(
    asm: &AssemblyDocument,
    build: Option<&AssemblyBuildOutput>,
    cfg: &crate::metrology::MonteCarlo3DConfig,
) -> Result<MonteCarlo3dPartReport, CoreError> {
    validate_assembly_geometry_for_tolerance_scan(asm, build)?;
    Ok(finalize_monte_carlo_part_report(asm.name.clone(), cfg))
}

/// Strict fail-closed entry point for [`run_tolerance_scan_with_context`]: returns `Err` whenever
/// the part has empty, zero-volume, or non-finite geometry instead of fabricating synthetic values.
pub fn run_tolerance_scan_with_context_checked(
    part: &PartDocument,
    build: &crate::eval::RebuildOutput,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
) -> Result<ToleranceScanReport, CoreError> {
    validate_part_geometry_for_tolerance_scan(part, build)?;
    Ok(run_tolerance_scan_with_context(
        part,
        build,
        load_case,
        specs,
        sample_count,
        halton_seed,
    ))
}

/// Strict fail-closed entry point for [`run_part_tolerance_scan`]: rebuilds `part`, validates
/// finite positive-volume geometry, and returns `Err` on empty/zero-volume parts.
pub fn run_part_tolerance_scan_checked(
    part: &PartDocument,
    solid: Option<&BrepSolid>,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
) -> Result<ToleranceScanReport, CoreError> {
    let live_build = part.rebuild(0.3);
    validate_part_geometry_for_tolerance_scan(part, &live_build)?;
    let solid_for_id = solid.or(live_build.solid.as_ref());
    Ok(run_tolerance_scan_with_context_and_solid(
        part,
        &live_build,
        solid_for_id,
        load_case,
        specs,
        sample_count,
        halton_seed,
    ))
}

/// Strict fail-closed entry point for [`run_assembly_tolerance_scan_bound`]: validates active
/// assembly geometry and returns `Err` on empty/zero-volume assemblies.
pub fn run_assembly_tolerance_scan_bound_checked(
    asm: &AssemblyDocument,
    build: Option<&AssemblyBuildOutput>,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
) -> Result<ToleranceScanReport, CoreError> {
    validate_assembly_geometry_for_tolerance_scan(asm, build)?;
    Ok(run_assembly_tolerance_scan_bound(
        asm,
        build,
        load_case,
        specs,
        sample_count,
        halton_seed,
    ))
}

/// Runs a tolerance scan bound directly to a [`PartDocument`] AND its live rebuilt
/// [`crate::eval::RebuildOutput`], verifying every claimed face/TNP/feature/PMI binding target
/// against the live B-Rep solid before classifying specs or marking `all_tolerances_bound`.
///
/// Fails closed (returns a rejected `geometry_valid = false`, `passed = false`,
/// `overall_verdict = Fail`, zeroed-metrics report — NEVER fabricating synthetic clamping force or
/// runout) when the part has empty/zero-volume/non-finite geometry. Prefer
/// [`run_tolerance_scan_with_context_checked`] when an explicit `Result` is desired.
pub fn run_tolerance_scan_with_context(
    part: &PartDocument,
    build: &crate::eval::RebuildOutput,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
) -> ToleranceScanReport {
    run_tolerance_scan_with_context_and_solid(
        part,
        build,
        build.solid.as_ref(),
        load_case,
        specs,
        sample_count,
        halton_seed,
    )
}

fn run_tolerance_scan_with_context_and_solid(
    part: &PartDocument,
    build: &crate::eval::RebuildOutput,
    solid_for_identity: Option<&BrepSolid>,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
) -> ToleranceScanReport {
    let cone_len_safe =
        if load_case.cone_contact_length_mm.is_finite() && load_case.cone_contact_length_mm > 1.0 {
            load_case.cone_contact_length_mm
        } else {
            42.0
        };
    let id = compute_tolerance_scan_identity_part(
        part,
        solid_for_identity,
        load_case,
        specs,
        sample_count,
        halton_seed,
    );
    if let Err(geom_err) = validate_part_geometry_for_tolerance_scan(part, build) {
        return make_rejected_geometry_scan_report(
            &part.name,
            load_case,
            halton_seed,
            Some(id),
            geom_err.to_string(),
        );
    }
    if specs.is_empty() {
        return run_assembly_tolerance_scan_with_options(
            &part.name,
            load_case,
            specs,
            sample_count,
            halton_seed,
            Some(id),
        );
    }

    let (resolved_specs, binding_reports) = resolve_bound_tolerance_specs(specs, part, build);
    let (live_all_bound, live_diags, _) =
        audit_tolerance_specs_binding_against_live_part(specs, part, build, cone_len_safe);

    let mut report = run_assembly_tolerance_scan_with_options(
        &part.name,
        load_case,
        &resolved_specs,
        sample_count,
        halton_seed,
        Some(id),
    );
    if !live_all_bound {
        report.all_tolerances_bound = false;
        report.release_grade_tolerance_verified = false;
    }
    for d in live_diags {
        if !report.tolerance_binding_diagnostics.contains(&d) {
            report.tolerance_binding_diagnostics.push(d);
        }
    }
    if !report.tolerance_binding_diagnostics.is_empty() {
        report.release_grade_tolerance_verified = false;
    }
    if !report.release_grade_tolerance_verified
        && report.overall_verdict == crate::verify::OverallEngineeringVerdict::Pass
    {
        report.verdict_reason = format!(
            "Rundlauf P99 ({:.2} µm) <= Zielwert ({:.2} µm) (Hinweis: explorative Lastannahme/ungebundene PMI — keine Produktionsfreigabe)",
            report.elastic_p99_runout_um, report.target_max_runout_um
        );
    }
    report.target_binding_reports = binding_reports;
    report
}

/// Strict release-grade 360° tolerance scan bound to a live rebuilt [`PartDocument`], failing
/// closed unless BOTH fastener/load-contract validation AND live B-Rep/TNP/feature/PMI target
/// verification pass cleanly.
pub fn run_release_grade_bound_tolerance_scan_with_context(
    part: &PartDocument,
    build: &crate::eval::RebuildOutput,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
) -> Result<ToleranceScanReport, Vec<String>> {
    let mut errs = Vec::new();
    if let Err(geom_err) = validate_part_geometry_for_tolerance_scan(part, build) {
        errs.push(geom_err.to_string());
    }
    if let Err(lc_errs) = validate_tolerance_scan_release_readiness(load_case) {
        errs.extend(lc_errs);
    }
    let cone_len_safe =
        if load_case.cone_contact_length_mm.is_finite() && load_case.cone_contact_length_mm > 1.0 {
            load_case.cone_contact_length_mm
        } else {
            42.0
        };
    let (all_bound, tol_diags, _) =
        audit_tolerance_specs_binding_against_live_part(specs, part, build, cone_len_safe);
    if !all_bound || !tol_diags.is_empty() {
        errs.extend(tol_diags);
    }
    if !errs.is_empty() {
        return Err(errs);
    }
    Ok(run_tolerance_scan_with_context(
        part,
        build,
        load_case,
        specs,
        sample_count,
        halton_seed,
    ))
}

/// Runs a tolerance scan bound directly to a [`PartDocument`] (rebuilding the live model to verify
/// every claimed face/TNP/feature/PMI target binding and attaching [`ToleranceScanIdentity`]).
pub fn run_part_tolerance_scan(
    part: &PartDocument,
    solid: Option<&BrepSolid>,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
) -> ToleranceScanReport {
    let live_build = part.rebuild(0.3);
    let solid_for_id = solid.or(live_build.solid.as_ref());
    run_tolerance_scan_with_context_and_solid(
        part,
        &live_build,
        solid_for_id,
        load_case,
        specs,
        sample_count,
        halton_seed,
    )
}

/// Runs a tolerance scan bound directly to an [`AssemblyDocument`] (verifying embedded component
/// B-Rep/TNP/PMI targets & assembly mates and attaching [`ToleranceScanIdentity`] automatically).
pub fn run_assembly_tolerance_scan_bound(
    asm: &AssemblyDocument,
    build: Option<&AssemblyBuildOutput>,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
) -> ToleranceScanReport {
    let id = compute_tolerance_scan_identity_assembly(
        asm,
        build,
        load_case,
        specs,
        sample_count,
        halton_seed,
    );
    if let Err(geom_err) = validate_assembly_geometry_for_tolerance_scan(asm, build) {
        return make_rejected_geometry_scan_report(
            &asm.name,
            load_case,
            halton_seed,
            Some(id),
            geom_err.to_string(),
        );
    }
    if specs.is_empty() {
        return run_assembly_tolerance_scan_with_options(
            &asm.name,
            load_case,
            specs,
            sample_count,
            halton_seed,
            Some(id),
        );
    }
    let (resolved_specs, extra_diags, binding_reports) =
        validate_assembly_specs_against_live_assembly(asm, specs);
    let mut report = run_assembly_tolerance_scan_with_options(
        &asm.name,
        load_case,
        &resolved_specs,
        sample_count,
        halton_seed,
        Some(id),
    );
    if !extra_diags.is_empty() {
        report.all_tolerances_bound = false;
        report.release_grade_tolerance_verified = false;
        for d in extra_diags {
            if !report.tolerance_binding_diagnostics.contains(&d) {
                report.tolerance_binding_diagnostics.push(d);
            }
        }
        if report.overall_verdict == crate::verify::OverallEngineeringVerdict::Pass {
            report.verdict_reason = format!(
                "Rundlauf P99 ({:.2} µm) <= Zielwert ({:.2} µm) (Hinweis: explorative Lastannahme/ungebundene PMI — keine Produktionsfreigabe)",
                report.elastic_p99_runout_um, report.target_max_runout_um
            );
        }
    }
    report.target_binding_reports = binding_reports;
    report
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
    run_assembly_tolerance_scan_with_options(assembly_name, load_case, specs, sample_count, 0, None)
}

/// Full-control deterministic 360° tolerance sensitivity scan with explicit `halton_seed` and
/// optional [`ToleranceScanIdentity`].
pub fn run_assembly_tolerance_scan_with_options(
    assembly_name: &str,
    load_case: &ScanLoadCase,
    specs: &[ToleranceParameterSpec],
    sample_count: usize,
    halton_seed: u64,
    scan_identity: Option<ToleranceScanIdentity>,
) -> ToleranceScanReport {
    let n_samples = sample_count.clamp(16, 100_000);
    let fell_back_to_defaults = specs.is_empty();
    let active_specs: Vec<ToleranceParameterSpec> = if fell_back_to_defaults {
        default_chuck_tolerance_specs()
    } else {
        specs.to_vec()
    };

    // 1. Wedge clamping force & centrifugal loss (guard NaN/Inf inputs cleanly)
    let cone_angle_deg = if load_case.cone_half_angle_deg.is_finite() {
        load_case.cone_half_angle_deg.clamp(1.0, 45.0)
    } else {
        6.8428
    };
    let alpha_rad = cone_angle_deg.to_radians();
    let cone_mu = if load_case.cone_friction_mu.is_finite() {
        load_case.cone_friction_mu.clamp(0.0, 0.6)
    } else {
        0.12
    };
    let rho_f_rad = cone_mu.atan();
    let draw_force = if load_case.axial_draw_force_n.is_finite() {
        load_case.axial_draw_force_n.max(0.0)
    } else {
        0.0
    };
    let rpm_clean = if load_case.spindle_rpm.is_finite() {
        load_case.spindle_rpm.max(0.0)
    } else {
        0.0
    };
    let seg_mass = if load_case.segment_mass_kg.is_finite() {
        load_case.segment_mass_kg.max(0.0)
    } else {
        0.0
    };
    let seg_cg_r = if load_case.segment_cg_radius_mm.is_finite() {
        load_case.segment_cg_radius_mm.max(0.0)
    } else {
        0.0
    };
    let cone_len_safe =
        if load_case.cone_contact_length_mm.is_finite() && load_case.cone_contact_length_mm > 1.0 {
            load_case.cone_contact_length_mm
        } else {
            42.0
        };
    let f_rad_nom = draw_force / (alpha_rad + rho_f_rad).tan();
    let omega = 2.0 * PI * rpm_clean / 60.0;
    let n_seg = load_case.segment_count.clamp(3, 6);
    let centrifugal_loss_n = (n_seg as f64) * seg_mass * (seg_cg_r * 1e-3) * omega * omega;
    let effective_radial_clamping_force_n = (f_rad_nom - centrifugal_loss_n).max(0.0);

    // 1b. Evaluate shared typed 1D load contract & tolerance binding provenance BEFORE recommendations
    let load_contract = audit_1d_load_contract(load_case);
    let release_grade_fastener_verified = load_contract.is_release_grade_ready();
    let fastener_spec_diagnostics = load_contract.blocking_messages();

    let (all_tolerances_bound, mut tolerance_binding_diagnostics) =
        audit_tolerance_specs_binding(&active_specs, cone_len_safe);
    if fell_back_to_defaults {
        tolerance_binding_diagnostics.insert(
            0,
            format!(
                "{TOLERANCE_SPEC_EXPLORATORY_DEFAULT_CODE}: Leere Toleranzliste uebergeben — 6 explorative Standard-Vorlagen verwendet."
            ),
        );
    }
    let release_grade_tolerance_verified = all_tolerances_bound
        && tolerance_binding_diagnostics.is_empty()
        && release_grade_fastener_verified;

    // 2. Bolted joint 1D VDI 2230 pre-tension & gap opening ("Klaffen")
    let (bolt_lift_off_safety_factor, max_joint_gap_opening_um) =
        evaluate_bolted_joint_gap(load_case);
    let chip_coolant_ingress_risk =
        max_joint_gap_opening_um > load_case.max_allowed_gap_um.max(0.0);

    // 3. Baseline rigid worst-case & 360° elastic quasi-Monte-Carlo simulation
    let base_params = extract_tol_params(&active_specs, cone_len_safe);
    let rigid_worst_case_runout_um = compute_rigid_worst_case_runout_um(load_case, &base_params);
    let base_sim = simulate_360_elastic_ensemble(
        load_case,
        &base_params,
        effective_radial_clamping_force_n,
        n_samples,
        halton_seed,
    );

    let elastic_averaging_gain_pct = if rigid_worst_case_runout_um.is_finite()
        && rigid_worst_case_runout_um > 1e-6
        && base_sim.p99_runout_um.is_finite()
    {
        ((rigid_worst_case_runout_um - base_sim.p99_runout_um) / rigid_worst_case_runout_um * 100.0)
            .clamp(0.0, 99.9)
    } else {
        0.0
    };

    // 4. One-at-a-time tolerance widening sensitivity audit across all specs
    let mut items: Vec<ToleranceSensitivityItem> = Vec::with_capacity(active_specs.len());
    let mut overconstraint_detected = false;
    let mut max_overconstraint_relief_um = 0.0_f64;

    for spec in &active_specs {
        let clean_cost_saving = if spec.estimated_cost_saving_pct.is_finite()
            && spec.estimated_cost_saving_pct >= 0.0
        {
            spec.estimated_cost_saving_pct
        } else {
            0.0
        };
        let max_valid_cand = if spec.category == ToleranceCategory::ConeAnglePairing {
            2700.0
        } else {
            1.0e5
        };
        let converted_current = convert_tolerance_to_category_unit(
            spec.category,
            spec.current_tol,
            &spec.unit,
            cone_len_safe,
        );
        let converted_cand = convert_tolerance_to_category_unit(
            spec.category,
            spec.candidate_wider_tol,
            &spec.unit,
            cone_len_safe,
        );
        let candidate_valid = matches!(
            (&converted_current, &converted_cand),
            (Ok(cur), Ok(cand)) if cur.is_finite() && *cur >= 0.0 && *cur <= max_valid_cand && cand.is_finite() && *cand >= 0.0 && *cand <= max_valid_cand
        );

        if !candidate_valid {
            let reason_detail = match (converted_current, converted_cand) {
                (Err(e), _) | (_, Err(e)) => e,
                _ => format!(
                    "Kandidaten-Toleranzwert ({}) ist nicht endlich oder außerhalb des gültigen physikalischen Bereichs [0, {:.0}] {} — Fail-Closed auf ROT gesetzt.",
                    spec.candidate_wider_tol, max_valid_cand, spec.unit
                ),
            };
            items.push(ToleranceSensitivityItem {
                name: spec.name.clone(),
                category: spec.category,
                unit: spec.unit.clone(),
                current_tol: spec.current_tol,
                candidate_wider_tol: spec.candidate_wider_tol,
                traffic_light: TrafficLight::RedKeepTight,
                baseline_elastic_p99_runout_um: base_sim.p99_runout_um,
                widened_elastic_p99_runout_um: base_sim.p99_runout_um,
                delta_runout_um: 0.0,
                widened_cone_bearing_pct: base_sim.mean_bearing_pct,
                widened_wear_work_mj: base_sim.mean_wear_work_mj,
                overconstrained_relief_um: 0.0,
                estimated_cost_saving_pct: 0.0,
                recommendation_de: "ROT (Ungültiger Toleranzkandidat — Aufweitung blockiert)"
                    .into(),
                engineering_reason_de: reason_detail,
                spec_id: spec.spec_id.clone(),
                case_id: spec.case_id.clone(),
                provenance: spec.provenance,
                binding_target: spec.binding_target.clone(),
            });
            continue;
        }

        let cur_phys = converted_current.unwrap_or(0.0);
        let cand_phys = converted_cand.unwrap_or(0.0);

        // Evaluate spec-local baseline and widened ensemble using unit-converted physical values
        // so multiple specs in the same category never silently overwrite each other.
        let mut spec_base_params = base_params;
        apply_tol_param(&mut spec_base_params, spec.category, cur_phys);
        let spec_base_sim = simulate_360_elastic_ensemble(
            load_case,
            &spec_base_params,
            effective_radial_clamping_force_n,
            n_samples,
            halton_seed,
        );
        let mut widened_params = spec_base_params;
        apply_tol_param(&mut widened_params, spec.category, cand_phys);
        let wide_sim = simulate_360_elastic_ensemble(
            load_case,
            &widened_params,
            effective_radial_clamping_force_n,
            n_samples,
            halton_seed,
        );

        let delta_runout_um = wide_sim.p99_runout_um - spec_base_sim.p99_runout_um;
        let overconstrained_relief_um =
            (spec_base_sim.p99_runout_um - wide_sim.p99_runout_um).max(0.0);
        let delta_bearing_pct = wide_sim.mean_bearing_pct - spec_base_sim.mean_bearing_pct;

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

        let (raw_recommendation_de, engineering_reason_de) = build_german_guidance(
            spec,
            traffic_light,
            spec_base_sim.p99_runout_um,
            wide_sim.p99_runout_um,
            delta_runout_um,
            overconstrained_relief_um,
            wide_sim.mean_bearing_pct,
            wide_sim.mean_wear_work_mj,
            effective_radial_clamping_force_n,
        );
        let recommendation_de = if !release_grade_fastener_verified {
            format!(
                "[EXPLORATORY / NICHT FREIGABEFÄHIG — unbestätigte oder synthetische Lastannahme] {raw_recommendation_de}"
            )
        } else if !spec.provenance.is_cad_bound() {
            format!(
                "[VORLAGE / NICHT CAD-GEBUNDEN — {}] {raw_recommendation_de}",
                spec.provenance.label_de()
            )
        } else {
            raw_recommendation_de
        };

        items.push(ToleranceSensitivityItem {
            name: spec.name.clone(),
            category: spec.category,
            unit: spec.unit.clone(),
            current_tol: spec.current_tol,
            candidate_wider_tol: spec.candidate_wider_tol,
            traffic_light,
            baseline_elastic_p99_runout_um: spec_base_sim.p99_runout_um,
            widened_elastic_p99_runout_um: wide_sim.p99_runout_um,
            delta_runout_um,
            widened_cone_bearing_pct: wide_sim.mean_bearing_pct,
            widened_wear_work_mj: wide_sim.mean_wear_work_mj,
            overconstrained_relief_um,
            estimated_cost_saving_pct: clean_cost_saving,
            recommendation_de,
            engineering_reason_de,
            spec_id: spec.spec_id.clone(),
            case_id: spec.case_id.clone(),
            provenance: spec.provenance,
            binding_target: spec.binding_target.clone(),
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
            .then_with(|| a.spec_id.cmp(&b.spec_id))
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

    let pmi_bound_spec_count = active_specs
        .iter()
        .filter(|s| s.provenance.is_cad_bound())
        .count();
    let using_exploratory_template_defaults = fell_back_to_defaults
        || active_specs
            .iter()
            .any(|s| s.provenance == ToleranceSpecProvenance::ExploratoryTemplateDefault);
    let exploratory_template_warning = if using_exploratory_template_defaults {
        Some(format!(
            "{TOLERANCE_SPEC_EXPLORATORY_DEFAULT_CODE}: Keine CAD-gebundenen PMI-Toleranzen vorhanden (pmi_bound_spec_count={pmi_bound_spec_count}) — explorative Spannfutter-Standardvorlagen aktiv (nur Orientierung, nicht freigabefaehig)."
        ))
    } else {
        None
    };

    let target_valid =
        load_case.target_max_runout_um.is_finite() && load_case.target_max_runout_um > 0.0;
    let target_max_runout_um = if load_case.target_max_runout_um.is_finite() {
        load_case.target_max_runout_um
    } else {
        0.0
    };
    let metrics_finite = base_sim.p99_runout_um.is_finite()
        && base_sim.mean_runout_um.is_finite()
        && effective_radial_clamping_force_n.is_finite()
        && bolt_lift_off_safety_factor.is_finite()
        && max_joint_gap_opening_um.is_finite();
    let target_runout_met =
        target_valid && metrics_finite && base_sim.p99_runout_um <= load_case.target_max_runout_um;
    let passed = target_runout_met && metrics_finite && !chip_coolant_ingress_risk;
    let (overall_verdict, verdict_reason) = if !target_valid {
        (
            crate::verify::OverallEngineeringVerdict::Fail,
            format!(
                "Ungültiger Ziel-Rundlauf (target_max_runout_um={} µm muss endlich und > 0 µm sein)",
                load_case.target_max_runout_um
            ),
        )
    } else if !metrics_finite {
        (
            crate::verify::OverallEngineeringVerdict::Fail,
            "Nicht-endliches Simulationsergebnis (NaN/Inf) — Toleranz-Scan fehlgeschlagen"
                .to_string(),
        )
    } else if !target_runout_met {
        (
            crate::verify::OverallEngineeringVerdict::Fail,
            format!(
                "Rundlauf P99 ({:.2} µm) überschreitet Zielwert ({:.2} µm)",
                base_sim.p99_runout_um, target_max_runout_um
            ),
        )
    } else if chip_coolant_ingress_risk {
        (
            crate::verify::OverallEngineeringVerdict::Fail,
            format!(
                "Flansch-Klaffen ({:.2} µm) überschreitet zulässigen Spalt ({:.2} µm) — Späne-/KSS-Eintrittsrisiko",
                max_joint_gap_opening_um,
                load_case.max_allowed_gap_um.max(0.0)
            ),
        )
    } else if using_exploratory_template_defaults {
        (
            crate::verify::OverallEngineeringVerdict::NotVerified,
            format!(
                "Exploratives Screening: Rundlauf P99 ({:.2} µm) <= Zielwert ({:.2} µm), jedoch Standard-Vorlagen aktiv — keine Freigabeverifikation (NOT_VERIFIED)",
                base_sim.p99_runout_um, target_max_runout_um
            ),
        )
    } else if release_grade_tolerance_verified {
        (
            crate::verify::OverallEngineeringVerdict::Pass,
            format!(
                "Freigabe-Toleranz-Scan bestanden: Rundlauf P99 ({:.2} µm) <= Zielwert ({:.2} µm)",
                base_sim.p99_runout_um, target_max_runout_um
            ),
        )
    } else {
        (
            crate::verify::OverallEngineeringVerdict::Pass,
            format!(
                "Rundlauf P99 ({:.2} µm) <= Zielwert ({:.2} µm) (Hinweis: explorative Lastannahme/ungebundene PMI — keine Produktionsfreigabe)",
                base_sim.p99_runout_um, target_max_runout_um
            ),
        )
    };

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
        release_grade_fastener_verified,
        fastener_spec_diagnostics,
        load_contract,
        halton_seed,
        scan_identity,
        all_tolerances_bound,
        release_grade_tolerance_verified,
        tolerance_binding_diagnostics,
        using_exploratory_template_defaults,
        pmi_bound_spec_count,
        exploratory_template_warning,
        target_binding_reports: Vec::new(),
        target_max_runout_um,
        target_runout_met,
        passed,
        overall_verdict,
        verdict_reason,
        geometry_valid: true,
        geometry_rejection_reason: None,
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

fn apply_tol_param(b: &mut TolParamBundle, category: ToleranceCategory, value: f64) {
    let v = value.abs();
    match category {
        ToleranceCategory::ConeAnglePairing => b.cone_angle_arcmin = v.min(2700.0),
        ToleranceCategory::EndstopFlatness => b.endstop_flatness_um = v,
        ToleranceCategory::PistonGuideClearance => b.piston_guide_clearance_um = v,
        ToleranceCategory::SegmentWallThickness => b.segment_wall_um = v,
        ToleranceCategory::ElastomerSlotWidth => b.elastomer_slot_mm = v,
        ToleranceCategory::NonFunctionalPocket => b.non_func_pocket_mm = v,
    }
}

fn extract_tol_params(
    specs: &[ToleranceParameterSpec],
    cone_contact_length_mm: f64,
) -> TolParamBundle {
    let mut b = TolParamBundle {
        cone_angle_arcmin: 1.0,
        endstop_flatness_um: 5.0,
        piston_guide_clearance_um: 30.0,
        segment_wall_um: 5.0,
        elastomer_slot_mm: 0.05,
        non_func_pocket_mm: 0.05,
    };
    for s in specs {
        let Ok(phys_val) = convert_tolerance_to_category_unit(
            s.category,
            s.current_tol,
            &s.unit,
            cone_contact_length_mm,
        ) else {
            continue;
        };
        if !phys_val.is_finite() || phys_val.abs() > 1.0e5 {
            continue;
        }
        apply_tol_param(&mut b, s.category, phys_val);
    }
    b
}

fn compute_rigid_worst_case_runout_um(lc: &ScanLoadCase, p: &TolParamBundle) -> f64 {
    let wp_dia = if lc.workpiece_dia_mm.is_finite() {
        lc.workpiece_dia_mm.max(5.0)
    } else {
        40.0
    };
    let overhang = if lc.cutting_overhang_mm.is_finite() {
        lc.cutting_overhang_mm.max(0.0)
    } else {
        65.0
    };
    let cone_len = if lc.cone_contact_length_mm.is_finite() {
        lc.cone_contact_length_mm.max(5.0)
    } else {
        45.0
    };

    // Classic rigid-body worst-case TIR stack-up (no 360° elastic averaging)
    let tir_wall = 2.0 * p.segment_wall_um;
    let tir_endstop = 2.0 * (p.endstop_flatness_um / wp_dia) * overhang * 0.55;
    let d_alpha_rad = (p.cone_angle_arcmin.clamp(0.0, 2700.0) / 60.0).to_radians();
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
    halton_seed: u64,
) -> ElasticEnsembleResult {
    const PRIMES: [u32; 18] = [
        2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61,
    ];

    let n_seg = lc.segment_count.clamp(3, 6);
    let k_seg = if lc.segment_radial_stiffness_n_per_mm.is_finite() {
        lc.segment_radial_stiffness_n_per_mm.max(1_000.0)
    } else {
        1_000.0
    };
    let k_el_nom = if lc.elastomer_stiffness_n_per_mm.is_finite() {
        lc.elastomer_stiffness_n_per_mm.max(10.0)
    } else {
        10.0
    };
    let wp_dia = if lc.workpiece_dia_mm.is_finite() {
        lc.workpiece_dia_mm.max(5.0)
    } else {
        40.0
    };
    let overhang = if lc.cutting_overhang_mm.is_finite() {
        lc.cutting_overhang_mm.max(0.0)
    } else {
        65.0
    };
    let cone_len = if lc.cone_contact_length_mm.is_finite() {
        lc.cone_contact_length_mm.max(5.0)
    } else {
        45.0
    };
    let alpha_rad = if lc.cone_half_angle_deg.is_finite() {
        lc.cone_half_angle_deg.clamp(1.0, 45.0).to_radians()
    } else {
        6.8428_f64.to_radians()
    };
    let mu = if lc.cone_friction_mu.is_finite() {
        lc.cone_friction_mu.clamp(0.0, 0.6)
    } else {
        0.12
    };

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
        let h_idx = (s_idx as u64).saturating_add(halton_seed);
        // Halton low-discrepancy standard-normal draws (clipped to [-3, 3], normalized by 3)
        let z = |dim: usize| -> f64 {
            let u = halton_value(h_idx, PRIMES[dim]);
            (inv_norm_cdf(u) / 3.0).clamp(-1.0, 1.0)
        };
        let angle = |dim: usize| -> f64 { 2.0 * PI * halton_value(h_idx, PRIMES[dim]) };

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
        let d_alpha_arcmin = (z(12) * p.cone_angle_arcmin).clamp(-2700.0, 2700.0);
        let d_alpha_rad = (d_alpha_arcmin / 60.0).to_radians();
        let g_cone_um = cone_len * d_alpha_rad.abs().tan() * 1000.0;
        let bearing_frac = (delta_flat_um / (delta_flat_um + 0.45 * g_cone_um)).clamp(0.12, 1.0);
        let bearing_pct = bearing_frac * 100.0;
        bearing_sum += bearing_pct;

        let radial_cut_n = if lc.radial_cutting_force_n.is_finite() {
            lc.radial_cutting_force_n.max(0.0)
        } else {
            0.0
        };
        let rpm_clean = if lc.spindle_rpm.is_finite() && lc.spindle_rpm >= 0.0 {
            lc.spindle_rpm
        } else {
            0.0
        };

        // Edge-loading loss of bearing length amplifies workpiece tilt under cutting load & misalignment
        let edge_tilt_um = if bearing_frac < 0.999 {
            let loss = 1.0 - bearing_frac;
            let cone_dir = angle(13);
            let amp = loss * loss * g_cone_um * 0.35 + loss * (radial_cut_n / 2500.0) * 1.4;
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
        let pocket_unbal_n = p.non_func_pocket_mm * 0.8 * (rpm_clean / 6_000.0).powi(2);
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
        return (0.0, f64::INFINITY);
    }
    if !lc.radial_cutting_force_n.is_finite()
        || lc.radial_cutting_force_n < 0.0
        || !lc.cutting_overhang_mm.is_finite()
        || lc.cutting_overhang_mm < 0.0
        || !lc.axial_cutting_force_n.is_finite()
        || lc.axial_cutting_force_n < 0.0
    {
        return (0.0, f64::INFINITY);
    }
    let m_cut_n_mm = lc.radial_cutting_force_n * lc.cutting_overhang_mm;
    let f_ax_ext_n = lc.axial_cutting_force_n;

    let mut min_sf = f64::INFINITY;
    let mut max_gap_um = 0.0_f64;

    for bolt in &lc.bolts {
        if bolt.bolt_count == 0
            || !bolt.bolt_circle_dia_mm.is_finite()
            || bolt.bolt_circle_dia_mm <= 0.0
            || !bolt.bolt_stiffness_n_per_mm.is_finite()
            || bolt.bolt_stiffness_n_per_mm <= 0.0
            || !bolt.flange_stiffness_n_per_mm.is_finite()
            || bolt.flange_stiffness_n_per_mm <= 0.0
            || !bolt.preload_per_bolt_n.is_finite()
            || bolt.preload_per_bolt_n <= 0.0
        {
            return (0.0, f64::INFINITY);
        }
        let n_bolts = bolt.bolt_count as f64;
        let r_b = bolt.bolt_circle_dia_mm * 0.5;
        let k_s = bolt.bolt_stiffness_n_per_mm;
        let k_p = bolt.flange_stiffness_n_per_mm;
        let phi = k_s / (k_s + k_p);

        // Peak tension-side bolt force under tipping moment M + axial pull F_ax
        let f_moment_bolt = 2.0 * m_cut_n_mm / (n_bolts * r_b);
        let f_axial_bolt = f_ax_ext_n / n_bolts;
        let f_ext_bolt = f_moment_bolt + f_axial_bolt;

        let unload = (1.0 - phi) * f_ext_bolt;
        let f_preload = bolt.preload_per_bolt_n;
        if !unload.is_finite() || !f_preload.is_finite() {
            return (0.0, f64::INFINITY);
        }
        let sf = if unload > 1e-6 {
            (f_preload / unload).min(999.0)
        } else {
            999.0
        };
        if sf < min_sf {
            min_sf = sf;
        }

        // Post-separation (f_ext_bolt > f_preload / (1 - phi)): flange contact drops to zero so
        // 100% of excess tension (f_ext_bolt - F_sep) = -f_res / (1 - phi) stretches the bolt (k_s).
        let f_res = f_preload - unload;
        let gap_um = if f_res < 0.0 {
            let one_minus_phi = (1.0 - phi).max(1e-6);
            (-f_res / (one_minus_phi * k_s)) * 1000.0
        } else {
            0.0
        };
        if !gap_um.is_finite() {
            return (0.0, f64::INFINITY);
        }
        if gap_um > max_gap_um {
            max_gap_um = gap_um;
        }
    }

    if !min_sf.is_finite() {
        min_sf = 0.0;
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
    // Fail-closed on any non-finite simulation metric
    if !widened_p99_um.is_finite()
        || !delta_runout_um.is_finite()
        || !overconstrained_relief_um.is_finite()
        || !widened_bearing_pct.is_finite()
        || !delta_bearing_pct.is_finite()
    {
        return TrafficLight::RedKeepTight;
    }
    // Fail-closed if target_max_runout_um is non-finite or non-positive so NaN never disables the limit
    let safe_target = if target_max_runout_um.is_finite() && target_max_runout_um > 0.0 {
        target_max_runout_um
    } else {
        0.0
    };

    // 1. Static overconstraint: widening actively REDUCES runout!
    if overconstrained_relief_um > 0.5 {
        return TrafficLight::RedOverconstrained;
    }

    // 2. Severe functional degradation: bearing collapse or substantial TIR blow-up
    let bearing_collapsed = widened_bearing_pct < 65.0 && delta_bearing_pct < -2.0;
    let severe_tir_jump =
        delta_runout_um > 1.8 || (widened_p99_um > safe_target && delta_runout_um > 0.6);

    if bearing_collapsed || severe_tir_jump {
        if category == ToleranceCategory::ConeAnglePairing
            && widened_bearing_pct >= 58.0
            && widened_p99_um <= safe_target * 1.15
        {
            return TrafficLight::YellowControlDirection;
        }
        if category == ToleranceCategory::EndstopFlatness
            && widened_p99_um <= safe_target * 1.15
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
fn halton_value(mut index: u64, base: u32) -> f64 {
    let mut f = 1.0_f64;
    let mut r = 0.0_f64;
    let b_u64 = u64::from(base);
    let b = f64::from(base);
    while index > 0 {
        f /= b;
        r += f * ((index % b_u64) as f64);
        index /= b_u64;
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
    /// Assembly component names omitted from the multi-body mesh due to body cap (never silently dropped).
    #[serde(default)]
    pub omitted_components: Vec<String>,
    /// Explicit simplification/export warnings documented alongside the generated `.inp` deck.
    #[serde(default)]
    pub export_warnings: Vec<String>,
    /// Number of strictly verified opposing-normal `*CONTACT PAIR` interfaces emitted.
    #[serde(default)]
    pub contact_pairs_count: usize,
    /// Total verified 2D projected polygon overlap area across emitted `*CONTACT PAIR` interfaces in `mm²`.
    #[serde(default)]
    pub contact_overlap_area_mm2: f64,
    /// Explicit kinematic boundary-condition classification for each meshed body (`Fixed`, `ContactCoupled`, `StabilizedFallback`).
    #[serde(default)]
    pub body_bc_summary: Vec<String>,
    /// Shared typed requested-vs-effective load contract audit combining 1D, CCX B31 placement,
    /// and independently parsed `.inp` deck verification.
    #[serde(default)]
    pub load_contract: LoadContractAudit,
    /// Independent parse result of the ACTUALLY GENERATED CalculiX `.inp` `B31` pretension deck.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parsed_b31_deck: Option<ParsedCcxB31Deck>,
}

/// Exterior triangular boundary face of a CalculiX `C3D4` tetrahedral element.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Tet4SurfaceFace {
    /// 1-based CalculiX element ID.
    pub elem_id: usize,
    /// Exact CalculiX `C3D4` face label (`"S1"`, `"S2"`, `"S3"`, or `"S4"`).
    pub face_label: &'static str,
    /// Geometric centroid of the triangular boundary face in mm.
    pub centroid: [f64; 3],
    /// Unit outward-pointing normal vector.
    pub outward_normal: [f64; 3],
    /// Triangle surface area in mm².
    pub area_mm2: f64,
    /// 0-based vertex indices into the mesh `nodes` slice.
    pub node_indices: [usize; 3],
}

/// Extracts every exterior boundary triangular face (shared by exactly 1 tetrahedron) from a
/// positive-Jacobian `C3D4` tetrahedral mesh and computes its exact CalculiX face label (`S1..S4`),
/// centroid, area, and outward unit normal.
///
/// CalculiX `C3D4` face numbering for local 1-based nodes `(1, 2, 3, 4)`:
/// - `S1`: nodes `(1, 2, 3)` (opposite local node 4)
/// - `S2`: nodes `(1, 4, 2)` (opposite local node 3)
/// - `S3`: nodes `(2, 4, 3)` (opposite local node 1)
/// - `S4`: nodes `(3, 4, 1)` (opposite local node 2)
pub fn extract_tet4_exterior_element_faces(
    nodes: &[[f64; 3]],
    tets: &[[usize; 4]],
) -> Vec<Tet4SurfaceFace> {
    type FaceRecord = (usize, &'static str, [usize; 3], usize);
    let mut face_map: HashMap<[usize; 3], (usize, FaceRecord)> =
        HashMap::with_capacity(tets.len() * 2);

    for (eidx, tet) in tets.iter().enumerate() {
        let elem_id = eidx + 1;
        let local_faces: [([usize; 3], usize, &'static str); 4] = [
            ([tet[0], tet[1], tet[2]], tet[3], "S1"),
            ([tet[0], tet[3], tet[1]], tet[2], "S2"),
            ([tet[1], tet[3], tet[2]], tet[0], "S3"),
            ([tet[2], tet[3], tet[0]], tet[1], "S4"),
        ];
        for (tri, opp, label) in local_faces {
            let mut key = tri;
            key.sort_unstable();
            face_map
                .entry(key)
                .and_modify(|(cnt, _)| *cnt += 1)
                .or_insert((1, (elem_id, label, tri, opp)));
        }
    }

    let mut out: Vec<Tet4SurfaceFace> = Vec::new();
    for (cnt, (elem_id, face_label, tri, opp)) in face_map.into_values() {
        if cnt != 1 {
            continue;
        }
        let Some(&pa) = nodes.get(tri[0]) else {
            continue;
        };
        let Some(&pb) = nodes.get(tri[1]) else {
            continue;
        };
        let Some(&pc) = nodes.get(tri[2]) else {
            continue;
        };
        let Some(&p_opp) = nodes.get(opp) else {
            continue;
        };
        let centroid = [
            (pa[0] + pb[0] + pc[0]) / 3.0,
            (pa[1] + pb[1] + pc[1]) / 3.0,
            (pa[2] + pb[2] + pc[2]) / 3.0,
        ];
        let u = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
        let v = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
        let mut cross = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let norm = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        let area_mm2 = 0.5 * norm;
        if norm > 1e-12 {
            cross[0] /= norm;
            cross[1] /= norm;
            cross[2] /= norm;
        } else {
            cross = [0.0, 1.0, 0.0];
        }
        let to_opp = [
            p_opp[0] - centroid[0],
            p_opp[1] - centroid[1],
            p_opp[2] - centroid[2],
        ];
        let dot_opp = cross[0] * to_opp[0] + cross[1] * to_opp[1] + cross[2] * to_opp[2];
        if dot_opp > 0.0 {
            cross[0] = -cross[0];
            cross[1] = -cross[1];
            cross[2] = -cross[2];
        }
        out.push(Tet4SurfaceFace {
            elem_id,
            face_label,
            centroid,
            outward_normal: cross,
            area_mm2,
            node_indices: tri,
        });
    }

    out.sort_by(|a, b| {
        a.elem_id
            .cmp(&b.elem_id)
            .then_with(|| a.face_label.cmp(b.face_label))
    });
    out
}

fn ensure_positive_tet4_jacobians(nodes: &[[f64; 3]], tets: &mut [[usize; 4]]) {
    for tet in tets.iter_mut() {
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
}

fn try_parse_bolt_diameter_mm(label: &str) -> Option<f64> {
    if label.to_ascii_uppercase().contains("UNKNOWN") {
        return None;
    }
    let bytes = label.as_bytes();
    for i in 0..bytes.len() {
        if bytes[i] == b'M' || bytes[i] == b'm' {
            if let Some(&next) = bytes.get(i + 1) {
                if next.is_ascii_digit() {
                    let digits: String = label[i + 1..]
                        .chars()
                        .take_while(|c| c.is_ascii_digit() || *c == '.')
                        .collect();
                    if let Ok(d) = digits.parse::<f64>() {
                        if d.is_finite() && (3.0..=36.0).contains(&d) {
                            return Some(d);
                        }
                    }
                }
            }
        }
    }
    None
}

fn try_resolve_explicit_shank_diameter_mm(spec: &BoltPreloadSpec) -> Option<f64> {
    if let Some(d) = try_parse_bolt_diameter_mm(&spec.bolt_size_label) {
        return Some(d);
    }
    if let FastenerSpecProvenance::ExplicitVerified {
        thread_designation, ..
    } = &spec.provenance
    {
        if let Some(iso) = crate::threads::lookup_thread_spec(thread_designation) {
            return Some(iso.nominal_dia_mm);
        }
        return try_parse_bolt_diameter_mm(thread_designation);
    }
    None
}

fn resolve_b31_bolt_shank_diameter_mm(spec: &BoltPreloadSpec) -> f64 {
    if let Some(d) = try_resolve_explicit_shank_diameter_mm(spec) {
        return d;
    }
    match &spec.provenance {
        FastenerSpecProvenance::ExplicitVerified { .. } => 10.0,
        FastenerSpecProvenance::UnknownExploratory {
            nominal_hole_dia_mm,
            ..
        } => {
            if nominal_hole_dia_mm.is_finite() && *nominal_hole_dia_mm >= 3.0 {
                nominal_hole_dia_mm.clamp(3.0, 36.0)
            } else {
                10.0
            }
        }
    }
}

struct GeneratedBolt1D {
    bot_node_id: usize,
    mid_node_id: usize,
    top_node_id: usize,
    ctrl_node_id: usize,
    solid_flange_node_id: usize,
    b31_lower_elem_id: usize,
    b31_upper_elem_id: usize,
    bot_pos: [f64; 3],
    mid_pos: [f64; 3],
    top_pos: [f64; 3],
    ctrl_pos: [f64; 3],
    bolt_dia_mm: f64,
    preload_n: f64,
    bolt_youngs_modulus_mpa: Option<f64>,
    ring_label: String,
}

struct B31BoltBuildResult {
    bolts: Vec<GeneratedBolt1D>,
    effective_rings: Vec<EffectiveBoltRing>,
    placement_audits: Vec<PlacementToleranceAudit>,
    discrepancies: Vec<LoadContractDiscrepancy>,
    proxy_caveats: Vec<String>,
}

/// Validates that all numeric fields in a [`ScanLoadCase`] (and its [`BoltPreloadSpec`] rings)
/// are finite and physically bounded so CalculiX `.inp` exporters NEVER emit literal `NaN`/`inf`
/// or silently fabricate bolts from zero/negative inputs.
fn validate_calculix_load_case(lc: &ScanLoadCase) -> Result<(), CoreError> {
    let check_finite = |name: &str, v: f64| -> Result<(), CoreError> {
        if !v.is_finite() {
            return Err(CoreError::InvalidDocument(format!(
                "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Ungueltiger nicht-endlicher Lastfall-Parameter '{name}' ({v}) fuer CalculiX .inp Export"
            )));
        }
        Ok(())
    };
    check_finite("axial_draw_force_n", lc.axial_draw_force_n)?;
    if lc.axial_draw_force_n < 0.0 {
        return Err(CoreError::InvalidDocument(format!(
            "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Negative axiale Zugkraft axial_draw_force_n ({}) fuer CalculiX .inp Export unzulaessig",
            lc.axial_draw_force_n
        )));
    }
    check_finite("spindle_rpm", lc.spindle_rpm)?;
    if lc.spindle_rpm < 0.0 || lc.spindle_rpm > 1.0e6 {
        return Err(CoreError::InvalidDocument(format!(
            "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Ungueltige Spindeldrehzahl ({}) fuer CalculiX .inp Export (erwartet 0..=1e6 rpm)",
            lc.spindle_rpm
        )));
    }
    let omega = 2.0 * PI * lc.spindle_rpm / 60.0;
    if !(omega * omega).is_finite() {
        return Err(CoreError::InvalidDocument(format!(
            "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Uebergelaufene Zentrifugalbeschleunigung (omega^2) fuer CalculiX .inp Export"
        )));
    }
    check_finite("radial_cutting_force_n", lc.radial_cutting_force_n)?;
    if lc.radial_cutting_force_n < 0.0 {
        return Err(CoreError::InvalidDocument(format!(
            "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Negative radiale Schnittkraft radial_cutting_force_n ({}) unzulaessig",
            lc.radial_cutting_force_n
        )));
    }
    check_finite("axial_cutting_force_n", lc.axial_cutting_force_n)?;
    if lc.axial_cutting_force_n < 0.0 {
        return Err(CoreError::InvalidDocument(format!(
            "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Negative axiale Schnittkraft axial_cutting_force_n ({}) unzulaessig",
            lc.axial_cutting_force_n
        )));
    }
    check_finite("cone_half_angle_deg", lc.cone_half_angle_deg)?;
    if lc.cone_half_angle_deg <= 0.0 || lc.cone_half_angle_deg >= 90.0 {
        return Err(CoreError::InvalidDocument(format!(
            "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Ungueltiger Kegelhalbwinkel cone_half_angle_deg ({}) fuer CalculiX .inp Export (erwartet (0, 90) deg)",
            lc.cone_half_angle_deg
        )));
    }
    check_finite("cone_friction_mu", lc.cone_friction_mu)?;
    if lc.cone_friction_mu < 0.0 {
        return Err(CoreError::InvalidDocument(format!(
            "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Negativer Reibwert cone_friction_mu ({}) fuer CalculiX .inp Export unzulaessig",
            lc.cone_friction_mu
        )));
    }
    check_finite("workpiece_dia_mm", lc.workpiece_dia_mm)?;
    if lc.workpiece_dia_mm <= 0.0 {
        return Err(CoreError::InvalidDocument(format!(
            "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Ungueltiger Werkstueckdurchmesser workpiece_dia_mm ({})",
            lc.workpiece_dia_mm
        )));
    }
    check_finite("cutting_overhang_mm", lc.cutting_overhang_mm)?;
    if lc.cutting_overhang_mm < 0.0 {
        return Err(CoreError::InvalidDocument(format!(
            "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Negativer Auskragabstand cutting_overhang_mm ({})",
            lc.cutting_overhang_mm
        )));
    }
    check_finite("cone_contact_length_mm", lc.cone_contact_length_mm)?;
    if lc.cone_contact_length_mm <= 0.0 {
        return Err(CoreError::InvalidDocument(format!(
            "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Ungueltige Kegelkontaktlaenge cone_contact_length_mm ({})",
            lc.cone_contact_length_mm
        )));
    }
    check_finite("max_allowed_gap_um", lc.max_allowed_gap_um)?;
    check_finite("target_max_runout_um", lc.target_max_runout_um)?;
    for (idx, bolt) in lc.bolts.iter().enumerate() {
        if bolt.bolt_count == 0 {
            return Err(CoreError::InvalidDocument(format!(
                "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Ungueltige Schraubenanzahl bolt_count=0 in Schraubenring #{idx} ('{}') — kein stilles Clamping auf 1",
                bolt.name
            )));
        }
        if !bolt.bolt_circle_dia_mm.is_finite() || bolt.bolt_circle_dia_mm <= 0.0 {
            return Err(CoreError::InvalidDocument(format!(
                "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Ungueltiger Schraubenteilkreis bolt_circle_dia_mm ({}) in Schraubenring #{idx}",
                bolt.bolt_circle_dia_mm
            )));
        }
        if !bolt.preload_per_bolt_n.is_finite() || bolt.preload_per_bolt_n <= 0.0 {
            return Err(CoreError::InvalidDocument(format!(
                "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Ungueltige Schraubenvorspannkraft preload_per_bolt_n ({}) in Schraubenring #{idx}",
                bolt.preload_per_bolt_n
            )));
        }
        check_finite("bolt_stiffness_n_per_mm", bolt.bolt_stiffness_n_per_mm)?;
        if bolt.bolt_stiffness_n_per_mm <= 0.0 {
            return Err(CoreError::InvalidDocument(format!(
                "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Ungueltige Schraubensteifigkeit bolt_stiffness_n_per_mm ({}) in Schraubenring #{idx}",
                bolt.bolt_stiffness_n_per_mm
            )));
        }
        check_finite("flange_stiffness_n_per_mm", bolt.flange_stiffness_n_per_mm)?;
        if bolt.flange_stiffness_n_per_mm <= 0.0 {
            return Err(CoreError::InvalidDocument(format!(
                "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Ungueltige Flanschsteifigkeit flange_stiffness_n_per_mm ({}) in Schraubenring #{idx}",
                bolt.flange_stiffness_n_per_mm
            )));
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn build_b31_pretension_bolts(
    bolt_specs: &[BoltPreloadSpec],
    solid_nodes: &[[f64; 3]],
    solid_node_offset: usize,
    fixed_nodes: &HashSet<usize>,
    exterior_solid_nodes: &HashSet<usize>,
    ring_start_angles_deg: &[f64],
    cx: f64,
    cz: f64,
    bmin_y: f64,
    bmax_y: f64,
    dy: f64,
    r_max: f64,
    next_node_id: &mut usize,
    next_elem_id: &mut usize,
) -> B31BoltBuildResult {
    let mut bolts: Vec<GeneratedBolt1D> = Vec::new();
    let mut effective_rings: Vec<EffectiveBoltRing> = Vec::with_capacity(bolt_specs.len());
    let mut placement_audits: Vec<PlacementToleranceAudit> = Vec::with_capacity(bolt_specs.len());
    let mut discrepancies: Vec<LoadContractDiscrepancy> = Vec::new();
    let mut proxy_caveats: Vec<String> = Vec::new();

    let solid_r_min = solid_nodes
        .iter()
        .map(|p| (p[0] - cx).hypot(p[2] - cz))
        .fold(f64::INFINITY, f64::min);
    let solid_r_min = if solid_r_min.is_finite() {
        solid_r_min
    } else {
        0.0
    };

    let free_candidates: Vec<(usize, [f64; 3], bool)> = solid_nodes
        .iter()
        .enumerate()
        .filter_map(|(i, &p)| {
            let gid = solid_node_offset + i + 1;
            if !fixed_nodes.contains(&gid) {
                Some((gid, p, exterior_solid_nodes.contains(&gid)))
            } else {
                None
            }
        })
        .collect();

    if !bolt_specs.is_empty() {
        proxy_caveats.push(
            "CalculiX B31 beams use equivalent-area SECTION=RECT (s = d * sqrt(pi)/2 preserving axial EA/L; bending I_rect differs from circular I_circ by +4.7%) and single-node *EQUATION head attachment (zero washer footprint proxy)."
                .into(),
        );
    }

    let mut used_flange_nodes: HashSet<usize> = HashSet::new();

    for (bi, spec) in bolt_specs.iter().enumerate() {
        let req_count = spec.bolt_count;
        let req_shank = try_resolve_explicit_shank_diameter_mm(spec);
        let d_bolt = resolve_b31_bolt_shank_diameter_mm(spec);
        let used_proxy_shank = req_shank.is_none();

        if used_proxy_shank {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_SHANK_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "shank_diameter_mm".into(),
                requested: spec.bolt_size_label.clone(),
                effective: format!("{d_bolt:.2} mm (proxy fallback)"),
                blocks_release: true,
                unsupported: false,
                message: format!(
                    "{LOAD_CONTRACT_SHANK_MISMATCH_CODE}: Bolt ring #{bi} ('{}') has no explicit metric shank diameter; exploratory B31 beam used proxy Ø{d_bolt:.2} mm.",
                    spec.name
                ),
            });
        }

        // Exact requested preload — NEVER silently clamped to 100..=1e7 N!
        if !spec.preload_per_bolt_n.is_finite() || spec.preload_per_bolt_n <= 0.0 {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_INVALID_INPUT_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "preload_per_bolt_n".into(),
                requested: format!("{} N", spec.preload_per_bolt_n),
                effective: "0 bolts emitted".into(),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Bolt ring #{bi} ('{}') has non-finite or non-positive preload_per_bolt_n={} N.",
                    spec.name, spec.preload_per_bolt_n
                ),
            });
            effective_rings.push(EffectiveBoltRing {
                ring_index: bi,
                name: spec.name.clone(),
                effective_bolt_count: 0,
                effective_radius_mean_mm: 0.0,
                effective_radius_min_mm: 0.0,
                effective_radius_max_mm: 0.0,
                max_radial_error_mm: f64::INFINITY,
                max_axial_error_mm: f64::INFINITY,
                effective_shank_diameter_mm: d_bolt,
                effective_preload_per_bolt_n: 0.0,
                effective_bolt_length_mm: None,
                effective_flange_plane_y_mm: None,
                used_proxy_bolt_length: spec.geometry_binding.is_none(),
                used_proxy_flange_plane: spec.geometry_binding.is_none(),
                used_proxy_part_material: spec.geometry_binding.is_none(),
                used_proxy_shank_diameter: used_proxy_shank,
            });
            placement_audits.push(PlacementToleranceAudit {
                ring_index: bi,
                ring_name: spec.name.clone(),
                placement_kind: PlacementMatchKind::UnverifiedOrOutOfTolerance,
                requested_radius_mm: if spec.bolt_circle_dia_mm.is_finite()
                    && spec.bolt_circle_dia_mm > 0.0
                {
                    0.5 * spec.bolt_circle_dia_mm
                } else {
                    0.0
                },
                mean_actual_radius_mm: 0.0,
                max_radial_snap_error_mm: f64::INFINITY,
                max_axial_snap_error_mm: f64::INFINITY,
                allowed_radial_snap_tolerance_mm: spec
                    .geometry_binding
                    .as_ref()
                    .map(|b| b.max_radial_snap_tolerance_mm)
                    .unwrap_or(0.0),
                allowed_axial_snap_tolerance_mm: spec
                    .geometry_binding
                    .as_ref()
                    .map(|b| b.max_axial_snap_tolerance_mm)
                    .unwrap_or(0.0),
                relative_bending_lever_arm_bound: f64::INFINITY,
                max_release_lever_arm_bound: MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND,
                mean_radius_relative_bias: f64::INFINITY,
                max_release_mean_lever_arm_bias: MAX_RELEASE_MEAN_LEVER_ARM_BIAS,
                cad_hole_radius_mm: spec
                    .geometry_binding
                    .as_ref()
                    .filter(|b| b.verified_hole_dia_mm.is_finite() && b.verified_hole_dia_mm > 0.0)
                    .map(|b| 0.5 * b.verified_hole_dia_mm),
                max_hole_center_distance_mm: None,
                cad_hole_rim_verified: false,
            });
            continue;
        }
        let preload_n = spec.preload_per_bolt_n;
        if !(100.0..=1.0e7).contains(&preload_n) {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_PRELOAD_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "preload_per_bolt_n".into(),
                requested: format!("{preload_n:.3} N"),
                effective: format!("{preload_n:.3} N (emitted verbatim, outside structural [100, 1e7] N)"),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_PRELOAD_MISMATCH_CODE}: Bolt ring #{bi} ('{}') preload={preload_n:.3} N emitted verbatim (no silent clamp), but lies outside structural fastener range [100, 1e7] N.",
                    spec.name
                ),
            });
        }

        // Exact requested bolt circle radius — NEVER silently clamped to 0.25..=0.95 * r_max!
        if !spec.bolt_circle_dia_mm.is_finite() || spec.bolt_circle_dia_mm <= 0.0 {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_INVALID_INPUT_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "bolt_circle_dia_mm".into(),
                requested: format!("{}", spec.bolt_circle_dia_mm),
                effective: "0 bolts emitted".into(),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_INVALID_INPUT_CODE}: Bolt ring #{bi} ('{}') has invalid bolt_circle_dia_mm={}.",
                    spec.name, spec.bolt_circle_dia_mm
                ),
            });
            effective_rings.push(EffectiveBoltRing {
                ring_index: bi,
                name: spec.name.clone(),
                effective_bolt_count: 0,
                effective_radius_mean_mm: 0.0,
                effective_radius_min_mm: 0.0,
                effective_radius_max_mm: 0.0,
                max_radial_error_mm: f64::INFINITY,
                max_axial_error_mm: f64::INFINITY,
                effective_shank_diameter_mm: d_bolt,
                effective_preload_per_bolt_n: preload_n,
                effective_bolt_length_mm: None,
                effective_flange_plane_y_mm: None,
                used_proxy_bolt_length: spec.geometry_binding.is_none(),
                used_proxy_flange_plane: spec.geometry_binding.is_none(),
                used_proxy_part_material: spec.geometry_binding.is_none(),
                used_proxy_shank_diameter: used_proxy_shank,
            });
            placement_audits.push(PlacementToleranceAudit {
                ring_index: bi,
                ring_name: spec.name.clone(),
                placement_kind: PlacementMatchKind::UnverifiedOrOutOfTolerance,
                requested_radius_mm: 0.0,
                mean_actual_radius_mm: 0.0,
                max_radial_snap_error_mm: f64::INFINITY,
                max_axial_snap_error_mm: f64::INFINITY,
                allowed_radial_snap_tolerance_mm: 0.0,
                allowed_axial_snap_tolerance_mm: 0.0,
                relative_bending_lever_arm_bound: f64::INFINITY,
                max_release_lever_arm_bound: MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND,
                mean_radius_relative_bias: f64::INFINITY,
                max_release_mean_lever_arm_bias: MAX_RELEASE_MEAN_LEVER_ARM_BIAS,
                cad_hole_radius_mm: None,
                max_hole_center_distance_mm: None,
                cad_hole_rim_verified: false,
            });
            continue;
        }
        let r_requested = 0.5 * spec.bolt_circle_dia_mm;

        // Exact bolt count — NEVER silently clamped to 1..=12!
        let attempt_count = if req_count == 0 {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "bolt_count".into(),
                requested: "0".into(),
                effective: "0".into(),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE}: Bolt ring #{bi} ('{}') requested 0 bolts.",
                    spec.name
                ),
            });
            0
        } else if req_count > MAX_SUPPORTED_BOLTS_PER_RING {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "bolt_count".into(),
                requested: req_count.to_string(),
                effective: format!("capped at {MAX_SUPPORTED_BOLTS_PER_RING} (BlockedUnsupported)"),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE}: Bolt ring #{bi} ('{}') requested {req_count} bolts (> MAX_SUPPORTED_BOLTS_PER_RING={MAX_SUPPORTED_BOLTS_PER_RING}).",
                    spec.name
                ),
            });
            MAX_SUPPORTED_BOLTS_PER_RING
        } else {
            req_count
        };

        // Clamped length, flange plane Y, material & radial/axial tolerances from verified binding vs proxy
        let mut binding_geom_valid = spec.geometry_binding.is_some();
        let mut radial_tol_valid = true;
        let mut axial_tol_valid = true;
        let (
            bolt_len,
            flange_target_y,
            bolt_youngs_opt,
            radial_tol_mm,
            axial_tol_mm,
            used_proxy_len,
            used_proxy_plane,
            used_proxy_mat,
        ) = if let Some(ref b) = spec.geometry_binding {
            let env_tol = (0.05 * r_max).max(2.0);
            if (b.flange_outer_radius_mm - r_max).abs() > env_tol {
                binding_geom_valid = false;
                discrepancies.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE.into(),
                    scope: LoadContractScope::CalculixB31Deck,
                    ring_index: Some(bi),
                    field: "flange_outer_radius_mm".into(),
                    requested: format!("{:.2} mm (binding)", b.flange_outer_radius_mm),
                    effective: format!("{r_max:.2} mm (meshed solid)"),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: Bolt ring #{bi} ('{}') binding flange_outer_radius_mm={:.2} mm disagrees with meshed solid r_max={r_max:.2} mm.",
                        spec.name, b.flange_outer_radius_mm
                    ),
                });
            }
            if b.flange_plane_y_mm < bmin_y - 0.5 || b.flange_plane_y_mm > bmax_y + 0.5 {
                binding_geom_valid = false;
                discrepancies.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE.into(),
                    scope: LoadContractScope::CalculixB31Deck,
                    ring_index: Some(bi),
                    field: "flange_plane_y_mm".into(),
                    requested: format!("{:.2} mm", b.flange_plane_y_mm),
                    effective: format!("solid Y [{bmin_y:.2}, {bmax_y:.2}] mm"),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE}: Bolt ring #{bi} ('{}') binding flange_plane_y_mm={:.2} mm lies outside meshed solid Y envelope [{bmin_y:.2}, {bmax_y:.2}] mm.",
                        spec.name, b.flange_plane_y_mm
                    ),
                });
            }
            let r_hole = 0.5 * b.verified_hole_dia_mm.max(0.0);
            if !b.verified_hole_dia_mm.is_finite() || b.verified_hole_dia_mm <= 0.0 {
                binding_geom_valid = false;
            }
            if r_requested + r_hole > r_max + 0.5 || r_requested - r_hole < solid_r_min - 0.5 {
                binding_geom_valid = false;
                discrepancies.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE.into(),
                    scope: LoadContractScope::CalculixB31Deck,
                    ring_index: Some(bi),
                    field: "bolt_circle_radius_mm".into(),
                    requested: format!("{r_requested:.3} mm (hole Ø{:.2} mm)", b.verified_hole_dia_mm),
                    effective: format!("meshed solid radial span [{solid_r_min:.2}, {r_max:.2}] mm"),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE}: Bolt ring #{bi} ('{}') requested r={r_requested:.3} mm (hole Ø{:.2} mm) exceeds meshed solid radial span [{solid_r_min:.2}, {r_max:.2}] mm.",
                        spec.name, b.verified_hole_dia_mm
                    ),
                });
            }
            let max_rad_cap = max_permissible_radial_snap_tolerance_mm(r_requested);
            if !b.max_radial_snap_tolerance_mm.is_finite()
                || b.max_radial_snap_tolerance_mm < 0.0
                || b.max_radial_snap_tolerance_mm > max_rad_cap
            {
                radial_tol_valid = false;
                binding_geom_valid = false;
                discrepancies.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                    scope: LoadContractScope::CalculixB31Deck,
                    ring_index: Some(bi),
                    field: "max_radial_snap_tolerance_mm".into(),
                    requested: format!("{:.3} mm", b.max_radial_snap_tolerance_mm),
                    effective: format!(
                        "[0.000, {max_rad_cap:.3}] mm (<= {:.1}% of r={r_requested:.2} mm)",
                        MAX_PERMISSIBLE_RADIAL_SNAP_TOLERANCE_RATIO * 100.0
                    ),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Bolt ring #{bi} ('{}') requested max_radial_snap_tolerance_mm={:.3} mm is invalid or overly permissive (ceiling {max_rad_cap:.3} mm = {:.1}% of r={r_requested:.2} mm).",
                        spec.name,
                        b.max_radial_snap_tolerance_mm,
                        MAX_PERMISSIBLE_RADIAL_SNAP_TOLERANCE_RATIO * 100.0
                    ),
                });
            }
            let max_ax_cap = max_permissible_axial_snap_tolerance_mm(b.clamped_length_mm);
            if !b.max_axial_snap_tolerance_mm.is_finite()
                || b.max_axial_snap_tolerance_mm < 0.0
                || b.max_axial_snap_tolerance_mm > max_ax_cap
            {
                axial_tol_valid = false;
                binding_geom_valid = false;
                discrepancies.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                    scope: LoadContractScope::CalculixB31Deck,
                    ring_index: Some(bi),
                    field: "max_axial_snap_tolerance_mm".into(),
                    requested: format!("{:.3} mm", b.max_axial_snap_tolerance_mm),
                    effective: format!("[0.000, {max_ax_cap:.3}] mm"),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Bolt ring #{bi} ('{}') requested max_axial_snap_tolerance_mm={:.3} mm is invalid or overly permissive (ceiling {max_ax_cap:.3} mm).",
                        spec.name, b.max_axial_snap_tolerance_mm
                    ),
                });
            }
            (
                b.clamped_length_mm.max(1.0),
                b.flange_plane_y_mm,
                Some(b.bolt_youngs_modulus_mpa),
                b.max_radial_snap_tolerance_mm,
                b.max_axial_snap_tolerance_mm,
                false,
                false,
                false,
            )
        } else {
            let proxy_len = (dy * 0.25).clamp(12.0, 35.0);
            let proxy_y = bmin_y + (dy * 0.25).clamp(4.0, 28.0);
            proxy_caveats.push(format!(
                "Bolt ring #{bi} ('{}'): unbound proxy geometry used (bolt_len={proxy_len:.2} mm = clamp(0.25*dy,12,35), flange_plane_y={proxy_y:.2} mm = bmin_y+clamp(0.25*dy,4,28), host part material).",
                spec.name
            ));
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_PROXY_GEOMETRY_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "geometry_binding".into(),
                requested: "unbounded_bolt_ring".into(),
                effective: format!(
                    "proxy bolt_len={proxy_len:.2} mm, proxy flange_plane_y={proxy_y:.2} mm, host material"
                ),
                blocks_release: true,
                unsupported: false,
                message: format!(
                    "{LOAD_CONTRACT_PROXY_GEOMETRY_CODE}: Bolt ring #{bi} ('{}') lacks BoltGeometryBinding; exploratory B31 deck used synthetic proxy bolt_len={proxy_len:.2} mm and flange_plane_y={proxy_y:.2} mm.",
                    spec.name
                ),
            });
            if r_requested < solid_r_min - 1e-3
                || r_requested > r_max + 1e-3
                || r_requested < 0.25 * r_max
                || r_requested > 0.95 * r_max
            {
                discrepancies.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE.into(),
                    scope: LoadContractScope::CalculixB31Deck,
                    ring_index: Some(bi),
                    field: "bolt_circle_radius_mm".into(),
                    requested: format!("{r_requested:.3} mm"),
                    effective: format!(
                        "solid radial envelope [{solid_r_min:.2}, {r_max:.2}] mm (flange zone [{:.2}, {:.2}] mm)",
                        0.25 * r_max,
                        0.95 * r_max
                    ),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE}: Bolt ring #{bi} ('{}') requested r={r_requested:.3} mm lies outside admissible flange radial zone [{:.2}, {:.2}] mm of solid [{solid_r_min:.2}, {r_max:.2}] mm (NO silent radius clamping applied).",
                        spec.name,
                        0.25 * r_max,
                        0.95 * r_max
                    ),
                });
            }
            (
                proxy_len,
                proxy_y,
                None,
                max_permissible_radial_snap_tolerance_mm(r_requested).clamp(0.5, 3.5),
                (0.10 * dy).clamp(1.5, 5.0),
                true,
                true,
                true,
            )
        };

        let mut emitted = 0usize;
        let mut r_sum = 0.0_f64;
        let mut r_min_eff = f64::INFINITY;
        let mut r_max_eff = 0.0_f64;
        let mut max_rad_err = 0.0_f64;
        let mut max_ax_err = 0.0_f64;
        let mut min_hole_center_dist = f64::INFINITY;
        let mut max_hole_center_dist = 0.0_f64;
        let mut all_on_exterior_surface = true;
        let mut all_in_hole_rim_radial_env = true;
        let mut all_adjacent_to_cut_hole_rim = true;

        let start_deg = ring_start_angles_deg.get(bi).copied().unwrap_or(0.0);
        let cad_hole_radius = spec
            .geometry_binding
            .as_ref()
            .filter(|b| b.verified_hole_dia_mm.is_finite() && b.verified_hole_dia_mm > 0.0)
            .map(|b| 0.5 * b.verified_hole_dia_mm);
        let mesh_snap_margin = if radial_tol_mm.is_finite() && radial_tol_mm >= 0.0 {
            radial_tol_mm
        } else {
            0.0
        };

        for k in 0..attempt_count {
            let theta = (start_deg + 360.0 * (k as f64) / (attempt_count as f64)).to_radians();
            let tx = cx + r_requested * theta.cos();
            let tz = cz - r_requested * theta.sin();

            // Strictly pick a UNIQUE unused free exterior-surface flange node first (falling back
            // to interior free solid nodes only if all exterior free nodes are exhausted),
            // weighted to preserve exact requested bolt-circle radius and flange plane Y so on
            // flanges with cut CAD holes, tangential hole-rim nodes at r ≈ sqrt(r_b^2 + r_h^2) win.
            let score_cmp = |(ga, a, _): &&(usize, [f64; 3], bool),
                             (gb, b, _): &&(usize, [f64; 3], bool)| {
                let ra = (a[0] - cx).hypot(a[2] - cz);
                let rb = (b[0] - cx).hypot(b[2] - cz);
                let da = (a[0] - tx).powi(2)
                    + (a[1] - flange_target_y).powi(2)
                    + (a[2] - tz).powi(2)
                    + 4.0 * (ra - r_requested).powi(2)
                    + 2.0 * (a[1] - flange_target_y).powi(2);
                let db = (b[0] - tx).powi(2)
                    + (b[1] - flange_target_y).powi(2)
                    + (b[2] - tz).powi(2)
                    + 4.0 * (rb - r_requested).powi(2)
                    + 2.0 * (b[1] - flange_target_y).powi(2);
                da.total_cmp(&db).then_with(|| ga.cmp(gb))
            };
            let best_free = free_candidates
                .iter()
                .filter(|(gid, _, is_ext)| *is_ext && !used_flange_nodes.contains(gid))
                .min_by(score_cmp)
                .or_else(|| {
                    free_candidates
                        .iter()
                        .filter(|(gid, _, _)| !used_flange_nodes.contains(gid))
                        .min_by(score_cmp)
                });

            let Some(&(flange_nid, flange_pos, is_exterior)) = best_free else {
                discrepancies.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_INSUFFICIENT_FLANGE_NODES_CODE.into(),
                    scope: LoadContractScope::CalculixB31Deck,
                    ring_index: Some(bi),
                    field: "unique_free_flange_nodes".into(),
                    requested: format!("{req_count} bolts"),
                    effective: format!(
                        "{emitted} bolts emitted (only {} total free solid nodes available)",
                        free_candidates.len()
                    ),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_INSUFFICIENT_FLANGE_NODES_CODE}: Bolt ring #{bi} ('{}') exhausted unique free flange nodes after {emitted}/{req_count} bolts (total free solid nodes={}).",
                        spec.name,
                        free_candidates.len()
                    ),
                });
                break;
            };
            used_flange_nodes.insert(flange_nid);

            let actual_r = (flange_pos[0] - cx).hypot(flange_pos[2] - cz);
            let d_hole_center = (flange_pos[0] - tx).hypot(flange_pos[2] - tz);
            r_sum += actual_r;
            r_min_eff = r_min_eff.min(actual_r);
            r_max_eff = r_max_eff.max(actual_r);
            max_rad_err = max_rad_err.max((actual_r - r_requested).abs());
            max_ax_err = max_ax_err.max((flange_pos[1] - flange_target_y).abs());
            min_hole_center_dist = min_hole_center_dist.min(d_hole_center);
            max_hole_center_dist = max_hole_center_dist.max(d_hole_center);
            if !is_exterior {
                all_on_exterior_surface = false;
            }
            if let (Some(ref b), Some(r_hole)) = (&spec.geometry_binding, cad_hole_radius) {
                let radial_rim_env = r_hole + mesh_snap_margin;
                if (actual_r - r_requested).abs() > radial_rim_env + 1e-6
                    || actual_r < b.flange_inner_radius_mm - 0.5
                    || actual_r > b.flange_outer_radius_mm + 0.5
                {
                    all_in_hole_rim_radial_env = false;
                }
                let rim_2d_upper = r_hole + mesh_snap_margin.max(0.25) + 1e-6;
                let rim_2d_lower = 0.65 * r_hole;
                if d_hole_center > rim_2d_upper || d_hole_center < rim_2d_lower {
                    all_adjacent_to_cut_hole_rim = false;
                }
            }

            let bot_node_id = *next_node_id;
            *next_node_id += 1;
            let mid_node_id = *next_node_id;
            *next_node_id += 1;
            let top_node_id = *next_node_id;
            *next_node_id += 1;
            let ctrl_node_id = *next_node_id;
            *next_node_id += 1;

            let b31_lower_elem_id = *next_elem_id;
            *next_elem_id += 1;
            let b31_upper_elem_id = *next_elem_id;
            *next_elem_id += 1;

            let top_pos = flange_pos;
            let mid_pos = [flange_pos[0], flange_pos[1] - 0.5 * bolt_len, flange_pos[2]];
            let bot_pos = [flange_pos[0], flange_pos[1] - bolt_len, flange_pos[2]];
            let ctrl_pos = [
                flange_pos[0],
                flange_pos[1] - bolt_len - 5.0 * ((bi + 1) as f64),
                flange_pos[2],
            ];

            bolts.push(GeneratedBolt1D {
                bot_node_id,
                mid_node_id,
                top_node_id,
                ctrl_node_id,
                solid_flange_node_id: flange_nid,
                b31_lower_elem_id,
                b31_upper_elem_id,
                bot_pos,
                mid_pos,
                top_pos,
                ctrl_pos,
                bolt_dia_mm: d_bolt,
                preload_n,
                bolt_youngs_modulus_mpa: bolt_youngs_opt,
                ring_label: format!("{} #{}/{}", spec.name, k + 1, req_count),
            });
            emitted += 1;
        }

        if emitted < req_count
            && !discrepancies.iter().any(|d| {
                d.ring_index == Some(bi)
                    && (d.code == LOAD_CONTRACT_INSUFFICIENT_FLANGE_NODES_CODE
                        || d.code == LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE)
            })
        {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "bolt_count".into(),
                requested: req_count.to_string(),
                effective: emitted.to_string(),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE}: Bolt ring #{bi} ('{}') emitted {emitted} bolts vs {req_count} requested.",
                    spec.name
                ),
            });
        }

        let r_mean_eff = if emitted > 0 {
            r_sum / (emitted as f64)
        } else {
            0.0
        };
        let lever_arm_bound = if emitted > 0 && r_requested > 0.0 {
            max_rad_err / r_requested
        } else {
            f64::INFINITY
        };
        let mean_rad_bias = if emitted > 0 && r_requested > 0.0 {
            (r_mean_eff - r_requested).abs() / r_requested
        } else {
            f64::INFINITY
        };
        let radial_tol_ok = emitted > 0 && radial_tol_valid && max_rad_err <= radial_tol_mm + 1e-9;
        let axial_tol_ok = emitted > 0 && axial_tol_valid && max_ax_err <= axial_tol_mm + 1e-9;
        let lever_arm_ok = emitted > 0
            && lever_arm_bound.is_finite()
            && lever_arm_bound <= MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND + 1e-9;
        let mean_bias_ok = emitted > 0
            && mean_rad_bias.is_finite()
            && mean_rad_bias <= MAX_RELEASE_MEAN_LEVER_ARM_BIAS + 1e-9;
        let cad_hole_rim_verified = spec.geometry_binding.is_some()
            && binding_geom_valid
            && cad_hole_radius.is_some()
            && emitted == req_count
            && emitted > 0
            && all_on_exterior_surface
            && all_in_hole_rim_radial_env
            && all_adjacent_to_cut_hole_rim;

        if emitted > 0 && radial_tol_valid && max_rad_err > radial_tol_mm + 1e-9 {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "mesh_node_radial_placement_mm".into(),
                requested: format!("r={r_requested:.3} mm (tol ±{radial_tol_mm:.3} mm)"),
                effective: format!(
                    "mean={r_mean_eff:.3} mm, span=[{r_min_eff:.3}, {r_max_eff:.3}] mm, max_err={max_rad_err:.3} mm"
                ),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Bolt ring #{bi} ('{}') mesh attachment drifted up to {max_rad_err:.3} mm radially from requested r={r_requested:.3} mm (exceeds declared tolerance {radial_tol_mm:.3} mm).",
                    spec.name
                ),
            });
        }
        if emitted > 0 && axial_tol_valid && max_ax_err > axial_tol_mm + 1e-9 {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "mesh_node_axial_placement_mm".into(),
                requested: format!("y={flange_target_y:.3} mm (tol ±{axial_tol_mm:.3} mm)"),
                effective: format!("max_axial_err={max_ax_err:.3} mm"),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Bolt ring #{bi} ('{}') mesh attachment drifted up to {max_ax_err:.3} mm axially from flange_plane_y={flange_target_y:.3} mm (exceeds declared tolerance {axial_tol_mm:.3} mm).",
                    spec.name
                ),
            });
        }
        if emitted > 0 && !lever_arm_ok {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "relative_bending_lever_arm_bound".into(),
                requested: format!(
                    "<= {:.2}% of r={r_requested:.3} mm",
                    MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND * 100.0
                ),
                effective: format!(
                    "{:.3}% (max_rad_err={max_rad_err:.3} mm)",
                    lever_arm_bound * 100.0
                ),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Bolt ring #{bi} ('{}') relative overturning lever-arm error {:.3}% (max_rad_err={max_rad_err:.3} mm / r={r_requested:.3} mm) exceeds release cap {:.2}%.",
                    spec.name,
                    lever_arm_bound * 100.0,
                    MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND * 100.0
                ),
            });
        }
        if emitted > 0 && !mean_bias_ok {
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "mean_radius_relative_bias".into(),
                requested: format!(
                    "<= {:.2}% of r={r_requested:.3} mm",
                    MAX_RELEASE_MEAN_LEVER_ARM_BIAS * 100.0
                ),
                effective: format!(
                    "{:.3}% (mean_r={r_mean_eff:.3} mm vs req {r_requested:.3} mm)",
                    mean_rad_bias * 100.0
                ),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Bolt ring #{bi} ('{}') ring-averaged radial lever-arm bias {:.3}% (mean_r={r_mean_eff:.3} mm vs req {r_requested:.3} mm) exceeds release cap {:.2}%.",
                    spec.name,
                    mean_rad_bias * 100.0,
                    MAX_RELEASE_MEAN_LEVER_ARM_BIAS * 100.0
                ),
            });
        }
        if spec.geometry_binding.is_some()
            && binding_geom_valid
            && emitted == req_count
            && emitted > 0
            && !cad_hole_rim_verified
        {
            let r_h = cad_hole_radius.unwrap_or(0.0);
            discrepancies.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(bi),
                field: "cad_hole_rim_verified".into(),
                requested: format!(
                    "exterior CAD hole-rim nodes around r_hole={r_h:.2} mm (d_center in [{:.2}, {:.2}] mm)",
                    0.65 * r_h,
                    r_h + mesh_snap_margin.max(0.25)
                ),
                effective: format!(
                    "exterior={all_on_exterior_surface}, radial_env={all_in_hole_rim_radial_env}, d_center=[{min_hole_center_dist:.2}, {max_hole_center_dist:.2}] mm"
                ),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Bolt ring #{bi} ('{}') failed CAD hole-rim verification (exterior={all_on_exterior_surface}, radial_env={all_in_hole_rim_radial_env}, 2d_hole_center_dist=[{min_hole_center_dist:.2}, {max_hole_center_dist:.2}] mm vs hole radius {r_h:.2} mm).",
                    spec.name
                ),
            });
        }

        let placement_kind = if spec.geometry_binding.is_some()
            && binding_geom_valid
            && emitted == req_count
            && emitted > 0
            && radial_tol_ok
            && axial_tol_ok
            && lever_arm_ok
            && mean_bias_ok
            && cad_hole_rim_verified
        {
            if max_rad_err <= EXACT_PLACEMENT_EPSILON_MM && max_ax_err <= EXACT_PLACEMENT_EPSILON_MM
            {
                PlacementMatchKind::ExactCoincident
            } else {
                PlacementMatchKind::BoundedHoleRimSnap
            }
        } else {
            PlacementMatchKind::UnverifiedOrOutOfTolerance
        };

        placement_audits.push(PlacementToleranceAudit {
            ring_index: bi,
            ring_name: spec.name.clone(),
            placement_kind,
            requested_radius_mm: r_requested,
            mean_actual_radius_mm: r_mean_eff,
            max_radial_snap_error_mm: if emitted > 0 {
                max_rad_err
            } else {
                f64::INFINITY
            },
            max_axial_snap_error_mm: if emitted > 0 {
                max_ax_err
            } else {
                f64::INFINITY
            },
            allowed_radial_snap_tolerance_mm: radial_tol_mm,
            allowed_axial_snap_tolerance_mm: axial_tol_mm,
            relative_bending_lever_arm_bound: lever_arm_bound,
            max_release_lever_arm_bound: MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND,
            mean_radius_relative_bias: mean_rad_bias,
            max_release_mean_lever_arm_bias: MAX_RELEASE_MEAN_LEVER_ARM_BIAS,
            cad_hole_radius_mm: cad_hole_radius,
            max_hole_center_distance_mm: if emitted > 0 {
                Some(max_hole_center_dist)
            } else {
                None
            },
            cad_hole_rim_verified,
        });

        effective_rings.push(EffectiveBoltRing {
            ring_index: bi,
            name: spec.name.clone(),
            effective_bolt_count: emitted,
            effective_radius_mean_mm: r_mean_eff,
            effective_radius_min_mm: if emitted > 0 { r_min_eff } else { 0.0 },
            effective_radius_max_mm: if emitted > 0 { r_max_eff } else { 0.0 },
            max_radial_error_mm: if emitted > 0 {
                max_rad_err
            } else {
                f64::INFINITY
            },
            max_axial_error_mm: if emitted > 0 {
                max_ax_err
            } else {
                f64::INFINITY
            },
            effective_shank_diameter_mm: d_bolt,
            effective_preload_per_bolt_n: preload_n,
            effective_bolt_length_mm: Some(bolt_len),
            effective_flange_plane_y_mm: Some(flange_target_y),
            used_proxy_bolt_length: used_proxy_len,
            used_proxy_flange_plane: used_proxy_plane,
            used_proxy_part_material: used_proxy_mat,
            used_proxy_shank_diameter: used_proxy_shank,
        });
    }

    B31BoltBuildResult {
        bolts,
        effective_rings,
        placement_audits,
        discrepancies,
        proxy_caveats,
    }
}

fn write_b31_bolts_section(inp: &mut String, bolts: &[GeneratedBolt1D], default_mat_id: &str) {
    if bolts.is_empty() {
        return;
    }
    let _ = writeln!(inp, "** 1D Pre-Tensioned Flange Bolts (2-segment B31)");
    let _ = writeln!(inp, "*NODE, NSET=N_BOLT_BASE");
    for b in bolts {
        let _ = writeln!(
            inp,
            "{}, {:.6}, {:.6}, {:.6}",
            b.bot_node_id, b.bot_pos[0], b.bot_pos[1], b.bot_pos[2]
        );
    }
    let _ = writeln!(inp, "*NODE, NSET=N_BOLT_MID");
    for b in bolts {
        let _ = writeln!(
            inp,
            "{}, {:.6}, {:.6}, {:.6}",
            b.mid_node_id, b.mid_pos[0], b.mid_pos[1], b.mid_pos[2]
        );
    }
    let _ = writeln!(inp, "*NODE, NSET=N_BOLT_HEAD");
    for b in bolts {
        let _ = writeln!(
            inp,
            "{}, {:.6}, {:.6}, {:.6}",
            b.top_node_id, b.top_pos[0], b.top_pos[1], b.top_pos[2]
        );
    }
    let _ = writeln!(inp, "*NODE, NSET=N_PRETENSION_CTRL");
    for b in bolts {
        let _ = writeln!(
            inp,
            "{}, {:.6}, {:.6}, {:.6}",
            b.ctrl_node_id, b.ctrl_pos[0], b.ctrl_pos[1], b.ctrl_pos[2]
        );
    }
    // Emit dedicated verified bolt-steel *MATERIAL definitions for bound bolts so fastener
    // stiffness does not silently inherit a non-steel host part material.
    let mut emitted_bolt_mats: std::collections::BTreeMap<u32, String> =
        std::collections::BTreeMap::new();
    for b in bolts {
        if let Some(e_mpa) = b.bolt_youngs_modulus_mpa {
            let e_key = e_mpa.round() as u32;
            emitted_bolt_mats.entry(e_key).or_insert_with(|| {
                let mat_name = if e_key == DEFAULT_BOLT_STEEL_YOUNGS_MODULUS_MPA as u32 {
                    "MAT_BOLT_STEEL".to_string()
                } else {
                    format!("MAT_BOLT_E{e_key}")
                };
                let _ = writeln!(inp, "*MATERIAL, NAME={mat_name}");
                let _ = writeln!(inp, "*ELASTIC");
                let _ = writeln!(inp, "{e_mpa:.3}, 0.3000");
                let _ = writeln!(inp, "*DENSITY");
                let _ = writeln!(inp, "7.850000e-9");
                mat_name
            });
        }
    }

    // Group bolts by distinct (shank diameter, material) so multi-ring assemblies get exact
    // per-ring stiffness. B31 linear beams in CalculiX require SECTION=RECT; side
    // s = d * sqrt(pi)/2 preserves exact circular shank cross-sectional area (s^2 = pi * d^2 / 4).
    let mut dia_groups: std::collections::BTreeMap<(u32, String), Vec<&GeneratedBolt1D>> =
        std::collections::BTreeMap::new();
    for b in bolts {
        let d_key = (b.bolt_dia_mm.max(0.5) * 100.0).round() as u32;
        let mat_name = b
            .bolt_youngs_modulus_mpa
            .and_then(|e| emitted_bolt_mats.get(&(e.round() as u32)).cloned())
            .unwrap_or_else(|| default_mat_id.to_string());
        dia_groups.entry((d_key, mat_name)).or_default().push(b);
    }
    let mut group_elsets: Vec<String> = Vec::with_capacity(dia_groups.len());
    for (g_idx, ((d_key, mat_name), group)) in dia_groups.into_iter().enumerate() {
        let elset_name = format!("E_BOLTS_G{}", g_idx + 1);
        let _ = writeln!(inp, "*ELEMENT, TYPE=B31, ELSET={elset_name}");
        for b in &group {
            let _ = writeln!(
                inp,
                "{}, {}, {}",
                b.b31_lower_elem_id, b.bot_node_id, b.mid_node_id
            );
            let _ = writeln!(
                inp,
                "{}, {}, {}",
                b.b31_upper_elem_id, b.mid_node_id, b.top_node_id
            );
        }
        let d_bolt = (d_key as f64) / 100.0;
        let eq_side = d_bolt * (PI.sqrt() * 0.5);
        let _ = writeln!(
            inp,
            "*BEAM SECTION, ELSET={elset_name}, MATERIAL={mat_name}, SECTION=RECT"
        );
        let _ = writeln!(inp, "{eq_side:.4}, {eq_side:.4}");
        let _ = writeln!(inp, "1.0, 0.0, 0.0");
        group_elsets.push(elset_name);
    }
    let _ = writeln!(inp, "*ELSET, ELSET=E_BOLTS");
    let _ = writeln!(inp, "{}", group_elsets.join(", "));

    // Tie each free C3D4 solid flange node (dependent) to its B31 bolt head node (independent)
    // so B31 internal expansion MPCs never conflict with user *EQUATION dependent DOFs.
    let _ = writeln!(inp, "*EQUATION");
    for b in bolts {
        for dof in 1..=3 {
            let _ = writeln!(inp, "2");
            let _ = writeln!(
                inp,
                "{}, {}, 1.0, {}, {}, -1.0",
                b.solid_flange_node_id, dof, b.top_node_id, dof
            );
        }
    }

    // Valid CalculiX 1D beam *PRE-TENSION SECTION on upper B31 segment (free mid_node has no SPC)
    for b in bolts {
        let _ = writeln!(inp, "** Bolt: {}", b.ring_label);
        let _ = writeln!(
            inp,
            "*PRE-TENSION SECTION, ELEMENT={}, NODE={}",
            b.b31_upper_elem_id, b.ctrl_node_id
        );
        let _ = writeln!(inp, "0.0, 1.0, 0.0");
    }
}

/// Deterministically parses the ACTUALLY GENERATED CalculiX `.inp` deck text (independent of
/// in-memory export structs), reconstructing solid radial bounds, `*ELEMENT, TYPE=B31` elements,
/// `*BEAM SECTION` areas/diameters, `*PRE-TENSION SECTION` cards, Step-1 `*CLOAD` forces,
/// Step-2 `*BOUNDARY, FIXED` lock status, individual bolt radii from `*NODE` coordinates, and
/// clustered bolt rings.
pub fn parse_generated_ccx_b31_deck(deck: &str) -> ParsedCcxB31Deck {
    #[derive(Debug, Clone, PartialEq, Eq)]
    enum ParseCard {
        None,
        Node {
            nset: Option<String>,
        },
        Element {
            elem_type: String,
            elset: Option<String>,
        },
        BeamSection {
            elset: String,
            material: String,
            section_type: String,
            got_dims: bool,
        },
        Equation {
            expected_terms: usize,
            collected: usize,
            dep: Option<(usize, usize)>,
        },
        PreTension {
            elem_id: usize,
            ctrl_node_id: usize,
        },
        Cload,
        Boundary {
            is_fixed: bool,
        },
    }

    let parse_kv = |header: &str, key: &str| -> Option<String> {
        let key_u = key.to_ascii_uppercase();
        for part in header.split(',').skip(1) {
            if let Some((k, v)) = part.split_once('=') {
                if k.trim().eq_ignore_ascii_case(&key_u) {
                    return Some(v.trim().to_ascii_uppercase());
                }
            }
        }
        None
    };

    let mut parsed = ParsedCcxB31Deck::default();
    let mut all_nodes: HashMap<usize, [f64; 3]> = HashMap::new();
    let mut nset_nodes: HashMap<String, Vec<usize>> = HashMap::new();
    let mut solid_elem_nodes: HashSet<usize> = HashSet::new();
    let mut b31_elems: HashMap<usize, (usize, usize, String)> = HashMap::new();
    let mut beam_section_by_elset: HashMap<String, ParsedB31BeamSection> = HashMap::new();
    let mut eq_tie_by_indep: HashMap<usize, usize> = HashMap::new();
    let mut pretensions: Vec<(usize, usize, [f64; 3])> = Vec::new();
    let mut step1_cload_dof1: HashMap<usize, f64> = HashMap::new();

    let mut active = ParseCard::None;
    let mut step_num = 0usize;

    for (line_idx, raw) in deck.lines().enumerate() {
        let line_no = line_idx + 1;
        let trimmed = raw.trim();
        if trimmed.is_empty() || trimmed.starts_with("**") {
            continue;
        }
        if trimmed.starts_with('*') {
            let upper = trimmed.to_ascii_uppercase();
            let kw = upper.split(',').next().unwrap_or("").trim();
            match kw {
                "*NODE" => {
                    let nset = parse_kv(trimmed, "NSET");
                    active = ParseCard::Node { nset };
                }
                "*ELEMENT" => {
                    let elem_type = parse_kv(trimmed, "TYPE").unwrap_or_default();
                    let elset = parse_kv(trimmed, "ELSET");
                    active = ParseCard::Element { elem_type, elset };
                }
                "*BEAM SECTION" => {
                    let elset = parse_kv(trimmed, "ELSET").unwrap_or_default();
                    let material = parse_kv(trimmed, "MATERIAL").unwrap_or_default();
                    let section_type =
                        parse_kv(trimmed, "SECTION").unwrap_or_else(|| "RECT".to_string());
                    active = ParseCard::BeamSection {
                        elset,
                        material,
                        section_type,
                        got_dims: false,
                    };
                }
                "*EQUATION" => {
                    active = ParseCard::Equation {
                        expected_terms: 0,
                        collected: 0,
                        dep: None,
                    };
                }
                "*PRE-TENSION SECTION" => {
                    let elem_id = parse_kv(trimmed, "ELEMENT")
                        .and_then(|s| s.parse::<usize>().ok())
                        .unwrap_or(0);
                    let ctrl_node_id = parse_kv(trimmed, "NODE")
                        .and_then(|s| s.parse::<usize>().ok())
                        .unwrap_or(0);
                    if elem_id == 0 || ctrl_node_id == 0 {
                        parsed.parse_errors.push(format!(
                            "Line {line_no}: *PRE-TENSION SECTION missing valid ELEMENT/NODE"
                        ));
                        active = ParseCard::None;
                    } else {
                        active = ParseCard::PreTension {
                            elem_id,
                            ctrl_node_id,
                        };
                    }
                }
                "*STEP" => {
                    step_num += 1;
                    active = ParseCard::None;
                }
                "*CLOAD" => {
                    active = ParseCard::Cload;
                }
                "*BOUNDARY" => {
                    let is_fixed = upper.split(',').skip(1).any(|p| p.trim() == "FIXED");
                    active = ParseCard::Boundary { is_fixed };
                }
                _ => {
                    active = ParseCard::None;
                }
            }
            continue;
        }

        match &mut active {
            ParseCard::Node { nset } => {
                let p: Vec<&str> = trimmed.split(',').map(str::trim).collect();
                if p.len() >= 4 {
                    if let (Ok(nid), Ok(x), Ok(y), Ok(z)) = (
                        p[0].parse::<usize>(),
                        p[1].parse::<f64>(),
                        p[2].parse::<f64>(),
                        p[3].parse::<f64>(),
                    ) {
                        if x.is_finite() && y.is_finite() && z.is_finite() {
                            all_nodes.insert(nid, [x, y, z]);
                            if let Some(ref ns) = nset {
                                nset_nodes.entry(ns.clone()).or_default().push(nid);
                            }
                        } else {
                            parsed.parse_errors.push(format!(
                                "Line {line_no}: non-finite coordinate on node {nid}"
                            ));
                        }
                    }
                }
            }
            ParseCard::Element { elem_type, elset } => {
                let p: Vec<&str> = trimmed
                    .split(',')
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .collect();
                if elem_type == "B31" {
                    if p.len() >= 3 {
                        if let (Ok(eid), Ok(n1), Ok(n2)) = (
                            p[0].parse::<usize>(),
                            p[1].parse::<usize>(),
                            p[2].parse::<usize>(),
                        ) {
                            parsed.b31_element_count += 1;
                            b31_elems.insert(eid, (n1, n2, elset.clone().unwrap_or_default()));
                        }
                    }
                } else if elem_type != "SPRING1" && elem_type != "T3D2" && elem_type != "B32" {
                    for tok in p.iter().skip(1) {
                        if let Ok(nid) = tok.parse::<usize>() {
                            solid_elem_nodes.insert(nid);
                        }
                    }
                }
            }
            ParseCard::BeamSection {
                elset,
                material,
                section_type,
                got_dims,
            } => {
                if !*got_dims {
                    let p: Vec<&str> = trimmed.split(',').map(str::trim).collect();
                    if p.len() >= 2 {
                        if let (Ok(a), Ok(b)) = (p[0].parse::<f64>(), p[1].parse::<f64>()) {
                            if a.is_finite() && b.is_finite() && a > 0.0 && b > 0.0 {
                                let area = if section_type == "CIRC" {
                                    PI * a * b
                                } else {
                                    a * b
                                };
                                let eq_dia = 2.0 * (area / PI).sqrt();
                                let sec = ParsedB31BeamSection {
                                    elset: elset.clone(),
                                    material: material.clone(),
                                    section_type: section_type.clone(),
                                    side_a_mm: a,
                                    side_b_mm: b,
                                    area_mm2: area,
                                    equivalent_shank_dia_mm: eq_dia,
                                };
                                beam_section_by_elset.insert(elset.clone(), sec.clone());
                                parsed.beam_sections.push(sec);
                            }
                        }
                    }
                    *got_dims = true;
                }
            }
            ParseCard::Equation {
                expected_terms,
                collected,
                dep,
            } => {
                if *expected_terms == 0 {
                    if let Ok(n) = trimmed.parse::<usize>() {
                        if n >= 2 {
                            *expected_terms = n;
                            *collected = 0;
                            *dep = None;
                        }
                    }
                } else {
                    let p: Vec<&str> = trimmed
                        .split(',')
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                        .collect();
                    if p.len().is_multiple_of(3) {
                        for chunk in p.chunks(3) {
                            if let (Ok(nid), Ok(dof)) =
                                (chunk[0].parse::<usize>(), chunk[1].parse::<usize>())
                            {
                                if *collected == 0 {
                                    *dep = Some((nid, dof));
                                } else if *collected == 1 {
                                    if let Some((dep_nid, _)) = *dep {
                                        eq_tie_by_indep.entry(nid).or_insert(dep_nid);
                                    }
                                }
                                *collected += 1;
                            }
                        }
                        if *collected >= *expected_terms {
                            *expected_terms = 0;
                            *collected = 0;
                            *dep = None;
                        }
                    }
                }
            }
            ParseCard::PreTension {
                elem_id,
                ctrl_node_id,
            } => {
                let vals: Vec<f64> = trimmed
                    .split(',')
                    .filter_map(|s| s.trim().parse::<f64>().ok())
                    .collect();
                let normal = if vals.len() >= 3 {
                    [vals[0], vals[1], vals[2]]
                } else {
                    [0.0, 0.0, 0.0]
                };
                pretensions.push((*elem_id, *ctrl_node_id, normal));
                active = ParseCard::None;
            }
            ParseCard::Cload => {
                if step_num == 1 {
                    let p: Vec<&str> = trimmed.split(',').map(str::trim).collect();
                    if p.len() >= 3 {
                        if let (Ok(nid), Ok(dof), Ok(val)) = (
                            p[0].parse::<usize>(),
                            p[1].parse::<usize>(),
                            p[2].parse::<f64>(),
                        ) {
                            if dof == 1 && val.is_finite() {
                                step1_cload_dof1.insert(nid, val);
                            }
                        }
                    }
                }
            }
            ParseCard::Boundary { is_fixed } => {
                if step_num >= 2 && *is_fixed {
                    let up = trimmed.to_ascii_uppercase();
                    if up.starts_with("N_PRETENSION_CTRL") {
                        parsed.step2_pretension_locked = true;
                    }
                }
            }
            ParseCard::None => {}
        }
    }

    // Reconstruct solid axis center (cx, cz) and mounting-body radial envelope purely from solid *NODEs
    let mut center_nids: Vec<usize> = Vec::new();
    let mut body1_nids: Vec<usize> = Vec::new();
    if let Some(b1) = nset_nodes.get("N_BODY_1") {
        body1_nids.extend(b1.iter().copied());
        for (ns, ids) in &nset_nodes {
            if ns.starts_with("N_BODY_") {
                center_nids.extend(ids.iter().copied());
            }
        }
    } else if let Some(nall) = nset_nodes.get("NALL") {
        center_nids.extend(nall.iter().copied());
        body1_nids.extend(nall.iter().copied());
    } else {
        center_nids.extend(solid_elem_nodes.iter().copied());
        body1_nids.extend(solid_elem_nodes.iter().copied());
    }

    let mut bmin_x = f64::INFINITY;
    let mut bmax_x = f64::NEG_INFINITY;
    let mut bmin_z = f64::INFINITY;
    let mut bmax_z = f64::NEG_INFINITY;
    for &nid in &center_nids {
        if let Some(&p) = all_nodes.get(&nid) {
            bmin_x = bmin_x.min(p[0]);
            bmax_x = bmax_x.max(p[0]);
            bmin_z = bmin_z.min(p[2]);
            bmax_z = bmax_z.max(p[2]);
        }
    }
    let (cx, cz) =
        if bmin_x.is_finite() && bmax_x.is_finite() && bmin_z.is_finite() && bmax_z.is_finite() {
            (0.5 * (bmin_x + bmax_x), 0.5 * (bmin_z + bmax_z))
        } else {
            (0.0, 0.0)
        };
    let mut r_min = f64::INFINITY;
    let mut r_max = 0.0_f64;
    for &nid in &body1_nids {
        if let Some(&p) = all_nodes.get(&nid) {
            let r = (p[0] - cx).hypot(p[2] - cz);
            r_min = r_min.min(r);
            r_max = r_max.max(r);
        }
    }
    parsed.solid_node_count = center_nids.len();
    parsed.solid_axis_center_xz = [cx, cz];
    parsed.solid_r_min_mm = if r_min.is_finite() { r_min } else { 0.0 };
    parsed.solid_r_max_mm = r_max;
    parsed.pretension_section_count = pretensions.len();

    // Map mid_node -> lower B31 element (n1 -> n2 == mid_node)
    let mut lower_by_mid: HashMap<usize, Vec<(usize, usize)>> = HashMap::new();
    for (&eid, &(n1, n2, _)) in &b31_elems {
        lower_by_mid.entry(n2).or_default().push((eid, n1));
    }

    for (upper_eid, ctrl_nid, normal) in pretensions {
        let Some(&(mid_nid, top_nid, ref elset)) = b31_elems.get(&upper_eid) else {
            parsed.parse_errors.push(format!(
                "*PRE-TENSION SECTION references unknown B31 element {upper_eid}"
            ));
            continue;
        };
        let lower_match = lower_by_mid
            .get(&mid_nid)
            .and_then(|v| v.iter().find(|&&(eid, _)| eid != upper_eid).copied());
        let (lower_elem_id, bot_node_id) = match lower_match {
            Some((leid, bnid)) => (Some(leid), Some(bnid)),
            None => (None, None),
        };
        let head_pos_mm = all_nodes.get(&top_nid).copied().unwrap_or([0.0, 0.0, 0.0]);
        let base_pos_mm = bot_node_id.and_then(|id| all_nodes.get(&id).copied());
        let radius_mm = (head_pos_mm[0] - cx).hypot(head_pos_mm[2] - cz);
        let bolt_length_mm = base_pos_mm
            .map(|bp| {
                ((head_pos_mm[0] - bp[0]).powi(2)
                    + (head_pos_mm[1] - bp[1]).powi(2)
                    + (head_pos_mm[2] - bp[2]).powi(2))
                .sqrt()
            })
            .unwrap_or(0.0);
        let (eq_dia, beam_mat) = beam_section_by_elset
            .get(elset)
            .map(|s| (s.equivalent_shank_dia_mm, s.material.clone()))
            .unwrap_or((0.0, String::new()));
        let cload_preload_n = step1_cload_dof1.get(&ctrl_nid).copied();
        if cload_preload_n.is_some() {
            parsed.step1_pretension_cload_count += 1;
        }
        let coupled_solid_node_id = eq_tie_by_indep.get(&top_nid).copied();

        parsed.bolts.push(ParsedB31Bolt {
            upper_elem_id: upper_eid,
            lower_elem_id,
            bot_node_id,
            mid_node_id: mid_nid,
            top_node_id: top_nid,
            ctrl_node_id: ctrl_nid,
            coupled_solid_node_id,
            head_pos_mm,
            base_pos_mm,
            radius_mm,
            bolt_length_mm,
            equivalent_shank_dia_mm: eq_dia,
            beam_material: beam_mat,
            cload_preload_n,
            pretension_normal: normal,
        });
    }

    // Reconstruct bolt rings purely from parsed bolt geometry, *BEAM SECTION dia, and *CLOAD
    struct RingCluster {
        bolts: Vec<usize>,
        r_sum: f64,
        y_sum: f64,
        len_sum: f64,
        dia_sum: f64,
        cload_sum: f64,
        cload_min: f64,
        cload_max: f64,
        r_min: f64,
        r_max: f64,
    }
    let mut order: Vec<usize> = (0..parsed.bolts.len()).collect();
    order.sort_by(|&a, &b| {
        let ba = &parsed.bolts[a];
        let bb = &parsed.bolts[b];
        ba.radius_mm
            .total_cmp(&bb.radius_mm)
            .then_with(|| {
                ba.cload_preload_n
                    .unwrap_or(0.0)
                    .total_cmp(&bb.cload_preload_n.unwrap_or(0.0))
            })
            .then_with(|| {
                ba.equivalent_shank_dia_mm
                    .total_cmp(&bb.equivalent_shank_dia_mm)
            })
            .then_with(|| ba.upper_elem_id.cmp(&bb.upper_elem_id))
    });
    let mut clusters: Vec<RingCluster> = Vec::new();
    for bi in order {
        let b = &parsed.bolts[bi];
        let f = b.cload_preload_n.unwrap_or(0.0);
        let mut best_ci: Option<usize> = None;
        let mut best_dist = f64::INFINITY;
        for (ci, c) in clusters.iter().enumerate() {
            let n = c.bolts.len() as f64;
            let c_r = c.r_sum / n;
            let c_y = c.y_sum / n;
            let c_dia = c.dia_sum / n;
            let c_f = c.cload_sum / n;
            let r_tol = (0.12 * c_r).clamp(4.0, 12.0);
            let f_tol = (0.01 * c_f.abs()).max(1.0);
            if (b.equivalent_shank_dia_mm - c_dia).abs() <= 0.20
                && (f - c_f).abs() <= f_tol
                && (b.head_pos_mm[1] - c_y).abs() <= 4.0
                && (b.radius_mm - c_r).abs() <= r_tol
            {
                let d = (b.radius_mm - c_r).abs();
                if d < best_dist {
                    best_dist = d;
                    best_ci = Some(ci);
                }
            }
        }
        if let Some(ci) = best_ci {
            let c = &mut clusters[ci];
            c.bolts.push(bi);
            c.r_sum += b.radius_mm;
            c.y_sum += b.head_pos_mm[1];
            c.len_sum += b.bolt_length_mm;
            c.dia_sum += b.equivalent_shank_dia_mm;
            c.cload_sum += f;
            c.cload_min = c.cload_min.min(f);
            c.cload_max = c.cload_max.max(f);
            c.r_min = c.r_min.min(b.radius_mm);
            c.r_max = c.r_max.max(b.radius_mm);
        } else {
            clusters.push(RingCluster {
                bolts: vec![bi],
                r_sum: b.radius_mm,
                y_sum: b.head_pos_mm[1],
                len_sum: b.bolt_length_mm,
                dia_sum: b.equivalent_shank_dia_mm,
                cload_sum: f,
                cload_min: f,
                cload_max: f,
                r_min: b.radius_mm,
                r_max: b.radius_mm,
            });
        }
    }
    for (ri, c) in clusters.into_iter().enumerate() {
        let n = c.bolts.len() as f64;
        parsed.rings.push(ParsedB31Ring {
            ring_index: ri,
            bolt_count: c.bolts.len(),
            mean_radius_mm: c.r_sum / n,
            min_radius_mm: c.r_min,
            max_radius_mm: c.r_max,
            mean_head_y_mm: c.y_sum / n,
            mean_bolt_length_mm: c.len_sum / n,
            mean_equivalent_shank_dia_mm: c.dia_sum / n,
            mean_cload_preload_n: c.cload_sum / n,
            min_cload_preload_n: c.cload_min,
            max_cload_preload_n: c.cload_max,
        });
    }

    parsed
}

/// Independently compares a parsed generated CalculiX `.inp` deck (`ParsedCcxB31Deck`) against the
/// requested `ScanLoadCase`, verifying exact B31 element count (2 per bolt), `*PRE-TENSION SECTION`
/// count, Step-1 `*CLOAD` force magnitudes, unique `*EQUATION` solid attachment nodes, shank
/// cross-section diameter, bolt length, and reconstructed radial/axial coordinates.
pub fn verify_parsed_ccx_b31_deck_against_load_case(
    parsed: &ParsedCcxB31Deck,
    load_case: &ScanLoadCase,
) -> Vec<LoadContractDiscrepancy> {
    let mut diffs: Vec<LoadContractDiscrepancy> = Vec::new();
    for err in &parsed.parse_errors {
        diffs.push(LoadContractDiscrepancy {
            code: LOAD_CONTRACT_DECK_MISMATCH_CODE.into(),
            scope: LoadContractScope::CalculixB31Deck,
            ring_index: None,
            field: "inp_deck_parse".into(),
            requested: "valid B31 deck".into(),
            effective: err.clone(),
            blocks_release: true,
            unsupported: true,
            message: format!("{LOAD_CONTRACT_DECK_MISMATCH_CODE}: {err}"),
        });
    }

    let total_req_bolts: usize = load_case.bolts.iter().map(|b| b.bolt_count).sum();
    let expected_b31 = total_req_bolts.saturating_mul(2);
    if parsed.b31_element_count != expected_b31 {
        diffs.push(LoadContractDiscrepancy {
            code: LOAD_CONTRACT_DECK_MISMATCH_CODE.into(),
            scope: LoadContractScope::CalculixB31Deck,
            ring_index: None,
            field: "b31_element_count".into(),
            requested: format!("{expected_b31} (2 x {total_req_bolts} bolts)"),
            effective: parsed.b31_element_count.to_string(),
            blocks_release: true,
            unsupported: true,
            message: format!(
                "{LOAD_CONTRACT_DECK_MISMATCH_CODE}: Parsed .inp deck has {} B31 elements, expected {expected_b31} (2 per requested bolt across {total_req_bolts} bolts).",
                parsed.b31_element_count
            ),
        });
    }
    if parsed.pretension_section_count != total_req_bolts {
        diffs.push(LoadContractDiscrepancy {
            code: LOAD_CONTRACT_DECK_MISMATCH_CODE.into(),
            scope: LoadContractScope::CalculixB31Deck,
            ring_index: None,
            field: "pretension_section_count".into(),
            requested: total_req_bolts.to_string(),
            effective: parsed.pretension_section_count.to_string(),
            blocks_release: true,
            unsupported: true,
            message: format!(
                "{LOAD_CONTRACT_DECK_MISMATCH_CODE}: Parsed .inp deck has {} *PRE-TENSION SECTION cards, expected {total_req_bolts}.",
                parsed.pretension_section_count
            ),
        });
    }
    if parsed.step1_pretension_cload_count != total_req_bolts {
        diffs.push(LoadContractDiscrepancy {
            code: LOAD_CONTRACT_DECK_MISMATCH_CODE.into(),
            scope: LoadContractScope::CalculixB31Deck,
            ring_index: None,
            field: "step1_pretension_cload_count".into(),
            requested: total_req_bolts.to_string(),
            effective: parsed.step1_pretension_cload_count.to_string(),
            blocks_release: true,
            unsupported: true,
            message: format!(
                "{LOAD_CONTRACT_DECK_MISMATCH_CODE}: Parsed .inp deck has {} Step-1 pretension *CLOAD entries, expected {total_req_bolts}.",
                parsed.step1_pretension_cload_count
            ),
        });
    }
    if total_req_bolts > 0 && !parsed.step2_pretension_locked {
        diffs.push(LoadContractDiscrepancy {
            code: LOAD_CONTRACT_DECK_MISMATCH_CODE.into(),
            scope: LoadContractScope::CalculixB31Deck,
            ring_index: None,
            field: "step2_pretension_locked".into(),
            requested: "true (*BOUNDARY, FIXED on N_PRETENSION_CTRL)".into(),
            effective: "false".into(),
            blocks_release: true,
            unsupported: true,
            message: format!(
                "{LOAD_CONTRACT_DECK_MISMATCH_CODE}: Parsed .inp deck missing Step-2 *BOUNDARY, FIXED lock on N_PRETENSION_CTRL."
            ),
        });
    }

    // Verify every parsed bolt has a lower segment and unique coupled solid node
    let mut seen_solid: HashSet<usize> = HashSet::new();
    for b in &parsed.bolts {
        if b.lower_elem_id.is_none() {
            diffs.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_DECK_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: None,
                field: "b31_lower_segment".into(),
                requested: "2-segment B31 per bolt".into(),
                effective: format!("upper elem {} missing lower segment", b.upper_elem_id),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_DECK_MISMATCH_CODE}: Parsed B31 bolt (upper elem {}) is missing its lower B31 segment.",
                    b.upper_elem_id
                ),
            });
        }
        match b.coupled_solid_node_id {
            None => diffs.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_DECK_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: None,
                field: "equation_solid_tie".into(),
                requested: "unique *EQUATION tie to solid flange node".into(),
                effective: format!("bolt head node {} untied", b.top_node_id),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_DECK_MISMATCH_CODE}: Parsed B31 bolt head node {} has no *EQUATION tie to solid flange.",
                    b.top_node_id
                ),
            }),
            Some(snid) => {
                if !seen_solid.insert(snid) {
                    diffs.push(LoadContractDiscrepancy {
                        code: LOAD_CONTRACT_DECK_MISMATCH_CODE.into(),
                        scope: LoadContractScope::CalculixB31Deck,
                        ring_index: None,
                        field: "equation_solid_tie".into(),
                        requested: "unique solid flange node per bolt".into(),
                        effective: format!("duplicate solid node {snid}"),
                        blocks_release: true,
                        unsupported: true,
                        message: format!(
                            "{LOAD_CONTRACT_DECK_MISMATCH_CODE}: Parsed .inp deck shares solid flange node {snid} across multiple B31 bolts."
                        ),
                    });
                }
            }
        }
    }

    // Deterministic 1-to-1 matching of parsed bolts against each requested ring
    let mut used_parsed: Vec<bool> = vec![false; parsed.bolts.len()];
    for (ri, spec) in load_case.bolts.iter().enumerate() {
        let r_req = 0.5 * spec.bolt_circle_dia_mm;
        let d_req = resolve_b31_bolt_shank_diameter_mm(spec);
        let f_req = spec.preload_per_bolt_n;
        let f_tol = (1e-5 * f_req.abs()).max(0.01);
        let (rad_tol, rad_tol_valid, ax_tol_opt, ax_tol_valid, y_req_opt, len_req_opt) = match &spec
            .geometry_binding
        {
            Some(b) => {
                let max_rad_cap = max_permissible_radial_snap_tolerance_mm(r_req);
                let r_ok = b.max_radial_snap_tolerance_mm.is_finite()
                    && b.max_radial_snap_tolerance_mm >= 0.0
                    && b.max_radial_snap_tolerance_mm <= max_rad_cap;
                if !r_ok {
                    diffs.push(LoadContractDiscrepancy {
                            code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                            scope: LoadContractScope::CalculixB31Deck,
                            ring_index: Some(ri),
                            field: "max_radial_snap_tolerance_mm".into(),
                            requested: format!("{:.3} mm", b.max_radial_snap_tolerance_mm),
                            effective: format!(
                                "[0.000, {max_rad_cap:.3}] mm (<= {:.1}% of r={r_req:.2} mm)",
                                MAX_PERMISSIBLE_RADIAL_SNAP_TOLERANCE_RATIO * 100.0
                            ),
                            blocks_release: true,
                            unsupported: true,
                            message: format!(
                                "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Ring #{ri} ('{}') declared max_radial_snap_tolerance_mm={:.3} mm is invalid or overly permissive (ceiling {max_rad_cap:.3} mm).",
                                spec.name, b.max_radial_snap_tolerance_mm
                            ),
                        });
                }
                let max_ax_cap = max_permissible_axial_snap_tolerance_mm(b.clamped_length_mm);
                let a_ok = b.max_axial_snap_tolerance_mm.is_finite()
                    && b.max_axial_snap_tolerance_mm >= 0.0
                    && b.max_axial_snap_tolerance_mm <= max_ax_cap;
                if !a_ok {
                    diffs.push(LoadContractDiscrepancy {
                            code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                            scope: LoadContractScope::CalculixB31Deck,
                            ring_index: Some(ri),
                            field: "max_axial_snap_tolerance_mm".into(),
                            requested: format!("{:.3} mm", b.max_axial_snap_tolerance_mm),
                            effective: format!("[0.000, {max_ax_cap:.3}] mm"),
                            blocks_release: true,
                            unsupported: true,
                            message: format!(
                                "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Ring #{ri} ('{}') declared max_axial_snap_tolerance_mm={:.3} mm is invalid or overly permissive (ceiling {max_ax_cap:.3} mm).",
                                spec.name, b.max_axial_snap_tolerance_mm
                            ),
                        });
                }
                (
                    b.max_radial_snap_tolerance_mm,
                    r_ok,
                    Some(b.max_axial_snap_tolerance_mm),
                    a_ok,
                    Some(b.flange_plane_y_mm),
                    Some(b.clamped_length_mm),
                )
            }
            None => (
                max_permissible_radial_snap_tolerance_mm(r_req).clamp(0.5, 3.5),
                true,
                None,
                true,
                None,
                None,
            ),
        };

        let mut matched_indices: Vec<usize> = Vec::with_capacity(spec.bolt_count);
        for _ in 0..spec.bolt_count {
            let best = parsed
                .bolts
                .iter()
                .enumerate()
                .filter(|&(pi, _)| !used_parsed[pi])
                .min_by(|(ia, a), (ib, b)| {
                    let score = |x: &ParsedB31Bolt| -> f64 {
                        let df = (x.cload_preload_n.unwrap_or(-1e12) - f_req).abs()
                            / f_req.abs().max(1.0);
                        let dd = (x.equivalent_shank_dia_mm - d_req).abs();
                        let dr = (x.radius_mm - r_req).abs();
                        let dy_err = y_req_opt
                            .map(|yr| (x.head_pos_mm[1] - yr).abs())
                            .unwrap_or(0.0);
                        df * 1000.0 + dd * 50.0 + dr * 5.0 + dy_err * 2.0
                    };
                    score(a).total_cmp(&score(b)).then_with(|| ia.cmp(ib))
                });
            let Some((pi, _)) = best else {
                break;
            };
            used_parsed[pi] = true;
            matched_indices.push(pi);
        }

        if matched_indices.len() != spec.bolt_count {
            diffs.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_DECK_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(ri),
                field: "parsed_ring_bolt_count".into(),
                requested: spec.bolt_count.to_string(),
                effective: matched_indices.len().to_string(),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_DECK_MISMATCH_CODE}: Parsed .inp deck matched only {}/{} bolts for ring #{ri} ('{}').",
                    matched_indices.len(),
                    spec.bolt_count,
                    spec.name
                ),
            });
        }

        let mut max_f_err = 0.0_f64;
        let mut worst_f_seen = 0.0_f64;
        let mut max_d_err = 0.0_f64;
        let mut worst_d_seen = 0.0_f64;
        let mut max_r_err = 0.0_f64;
        let mut worst_r_seen = 0.0_f64;
        let mut max_y_err = 0.0_f64;
        let mut max_len_err = 0.0_f64;

        for &pi in &matched_indices {
            let pb = &parsed.bolts[pi];
            let pf = pb.cload_preload_n.unwrap_or(0.0);
            let f_err = (pf - f_req).abs();
            if f_err > max_f_err {
                max_f_err = f_err;
                worst_f_seen = pf;
            }
            let d_err = (pb.equivalent_shank_dia_mm - d_req).abs();
            if d_err > max_d_err {
                max_d_err = d_err;
                worst_d_seen = pb.equivalent_shank_dia_mm;
            }
            let r_err = (pb.radius_mm - r_req).abs();
            if r_err > max_r_err {
                max_r_err = r_err;
                worst_r_seen = pb.radius_mm;
            }
            if let Some(yr) = y_req_opt {
                max_y_err = max_y_err.max((pb.head_pos_mm[1] - yr).abs());
            }
            if let Some(lr) = len_req_opt {
                max_len_err = max_len_err.max((pb.bolt_length_mm - lr).abs());
            }
        }

        if !matched_indices.is_empty() && max_f_err > f_tol {
            diffs.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_PRELOAD_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(ri),
                field: "parsed_cload_preload_n".into(),
                requested: format!("{f_req:.3} N"),
                effective: format!("{worst_f_seen:.3} N (max_err={max_f_err:.3} N)"),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_PRELOAD_MISMATCH_CODE}: Parsed .inp *CLOAD force ({worst_f_seen:.3} N) disagrees with requested preload ({f_req:.3} N) on ring #{ri} ('{}').",
                    spec.name
                ),
            });
        }
        if !matched_indices.is_empty() && max_d_err > 0.15 {
            diffs.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_SHANK_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(ri),
                field: "parsed_shank_diameter_mm".into(),
                requested: format!("{d_req:.3} mm"),
                effective: format!("{worst_d_seen:.3} mm"),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_SHANK_MISMATCH_CODE}: Parsed *BEAM SECTION equivalent diameter ({worst_d_seen:.3} mm) disagrees with requested ({d_req:.3} mm) on ring #{ri} ('{}').",
                    spec.name
                ),
            });
        }
        if !matched_indices.is_empty() && rad_tol_valid && max_r_err > rad_tol + 1e-9 {
            diffs.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(ri),
                field: "parsed_bolt_radius_mm".into(),
                requested: format!("{r_req:.3} mm (tol ±{rad_tol:.3} mm)"),
                effective: format!("{worst_r_seen:.3} mm (max_err={max_r_err:.3} mm)"),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Parsed *NODE bolt radius ({worst_r_seen:.3} mm) deviates by {max_r_err:.3} mm from requested r={r_req:.3} mm (tol {rad_tol:.3} mm) on ring #{ri} ('{}').",
                    spec.name
                ),
            });
        }
        if !matched_indices.is_empty() && r_req.is_finite() && r_req > 0.0 {
            let parsed_lever_bound = max_r_err / r_req;
            if parsed_lever_bound > MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND + 1e-9 {
                diffs.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                    scope: LoadContractScope::CalculixB31Deck,
                    ring_index: Some(ri),
                    field: "parsed_relative_bending_lever_arm_bound".into(),
                    requested: format!(
                        "<= {:.2}% of r={r_req:.3} mm",
                        MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND * 100.0
                    ),
                    effective: format!(
                        "{:.3}% (worst_r={worst_r_seen:.3} mm, max_err={max_r_err:.3} mm)",
                        parsed_lever_bound * 100.0
                    ),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Parsed *NODE bolt lever-arm error {:.3}% exceeds release cap {:.2}% on ring #{ri} ('{}').",
                        parsed_lever_bound * 100.0,
                        MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND * 100.0,
                        spec.name
                    ),
                });
            }
            let parsed_mean_r = matched_indices
                .iter()
                .map(|&pi| parsed.bolts[pi].radius_mm)
                .sum::<f64>()
                / (matched_indices.len() as f64);
            let parsed_mean_bias = (parsed_mean_r - r_req).abs() / r_req;
            if parsed_mean_bias > MAX_RELEASE_MEAN_LEVER_ARM_BIAS + 1e-9 {
                diffs.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                    scope: LoadContractScope::CalculixB31Deck,
                    ring_index: Some(ri),
                    field: "parsed_mean_radius_relative_bias".into(),
                    requested: format!(
                        "<= {:.2}% of r={r_req:.3} mm",
                        MAX_RELEASE_MEAN_LEVER_ARM_BIAS * 100.0
                    ),
                    effective: format!(
                        "{:.3}% (mean_r={parsed_mean_r:.3} mm vs req {r_req:.3} mm)",
                        parsed_mean_bias * 100.0
                    ),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Parsed *NODE ring-averaged radial bias {:.3}% exceeds release cap {:.2}% on ring #{ri} ('{}').",
                        parsed_mean_bias * 100.0,
                        MAX_RELEASE_MEAN_LEVER_ARM_BIAS * 100.0,
                        spec.name
                    ),
                });
            }
        }
        if let Some(ref b) = spec.geometry_binding {
            if !matched_indices.is_empty()
                && b.verified_hole_dia_mm.is_finite()
                && b.verified_hole_dia_mm > 0.0
                && rad_tol_valid
            {
                let r_hole = 0.5 * b.verified_hole_dia_mm;
                let rim_rad_env = r_hole + rad_tol;
                if max_r_err > rim_rad_env + 1e-6
                    || matched_indices.iter().any(|&pi| {
                        let pr = parsed.bolts[pi].radius_mm;
                        pr < b.flange_inner_radius_mm - 0.5 || pr > b.flange_outer_radius_mm + 0.5
                    })
                {
                    diffs.push(LoadContractDiscrepancy {
                        code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                        scope: LoadContractScope::CalculixB31Deck,
                        ring_index: Some(ri),
                        field: "parsed_cad_hole_rim_envelope".into(),
                        requested: format!(
                            "r={r_req:.3} ± {rim_rad_env:.3} mm within [{:.2}, {:.2}] mm",
                            b.flange_inner_radius_mm, b.flange_outer_radius_mm
                        ),
                        effective: format!("worst_r={worst_r_seen:.3} mm (max_err={max_r_err:.3} mm)"),
                        blocks_release: true,
                        unsupported: true,
                        message: format!(
                            "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Parsed *NODE bolt radius ({worst_r_seen:.3} mm) lies outside CAD hole-rim envelope on ring #{ri} ('{}').",
                            spec.name
                        ),
                    });
                }
            }
        }
        if let Some(ax_tol) = ax_tol_opt {
            if !matched_indices.is_empty() && ax_tol_valid && max_y_err > ax_tol + 1e-9 {
                diffs.push(LoadContractDiscrepancy {
                    code: LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE.into(),
                    scope: LoadContractScope::CalculixB31Deck,
                    ring_index: Some(ri),
                    field: "parsed_flange_plane_y_mm".into(),
                    requested: format!("tol ±{ax_tol:.3} mm"),
                    effective: format!("max_err={max_y_err:.3} mm"),
                    blocks_release: true,
                    unsupported: true,
                    message: format!(
                        "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Parsed bolt head axial Y deviates by {max_y_err:.3} mm (> tol {ax_tol:.3} mm) on ring #{ri} ('{}').",
                        spec.name
                    ),
                });
            }
        }
        if !matched_indices.is_empty() && len_req_opt.is_some() && max_len_err > 0.25 {
            diffs.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_DECK_MISMATCH_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: Some(ri),
                field: "parsed_bolt_length_mm".into(),
                requested: format!("{:.3} mm", len_req_opt.unwrap_or(0.0)),
                effective: format!("max_err={max_len_err:.3} mm"),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_DECK_MISMATCH_CODE}: Parsed B31 bolt length deviates by {max_len_err:.3} mm from bound clamped_length_mm on ring #{ri} ('{}').",
                    spec.name
                ),
            });
        }
    }

    diffs
}

/// Cross-checks effective 1D analytical bolt rings against effective CalculiX B31 bolt rings,
/// catching any silent solver-to-solver divergence in count, radius, shank diameter, or preload.
pub fn audit_cross_solver_load_contract(
    audit_1d: &LoadContractAudit,
    audit_ccx: &LoadContractAudit,
) -> Vec<LoadContractDiscrepancy> {
    let mut diffs = Vec::new();
    if audit_1d.effective_rings.len() != audit_ccx.effective_rings.len() {
        diffs.push(LoadContractDiscrepancy {
            code: LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE.into(),
            scope: LoadContractScope::CrossSolver1DVsCcx,
            ring_index: None,
            field: "ring_count".into(),
            requested: format!("1D={}", audit_1d.effective_rings.len()),
            effective: format!("CCX={}", audit_ccx.effective_rings.len()),
            blocks_release: true,
            unsupported: true,
            message: format!(
                "{LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE}: 1D analytical solver has {} bolt ring(s) vs CalculiX B31 deck {}.",
                audit_1d.effective_rings.len(),
                audit_ccx.effective_rings.len()
            ),
        });
        return diffs;
    }
    for (r1d, rccx) in audit_1d
        .effective_rings
        .iter()
        .zip(audit_ccx.effective_rings.iter())
    {
        if r1d.effective_bolt_count != rccx.effective_bolt_count {
            diffs.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE.into(),
                scope: LoadContractScope::CrossSolver1DVsCcx,
                ring_index: Some(r1d.ring_index),
                field: "effective_bolt_count".into(),
                requested: format!("1D={}", r1d.effective_bolt_count),
                effective: format!("CCX={}", rccx.effective_bolt_count),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE}: Ring #{} ('{}') bolt count diverges between 1D ({}) and CalculiX B31 ({}).",
                    r1d.ring_index, r1d.name, r1d.effective_bolt_count, rccx.effective_bolt_count
                ),
            });
        }
        let f_tol = (1e-5 * r1d.effective_preload_per_bolt_n.abs()).max(0.01);
        if (r1d.effective_preload_per_bolt_n - rccx.effective_preload_per_bolt_n).abs() > f_tol {
            diffs.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE.into(),
                scope: LoadContractScope::CrossSolver1DVsCcx,
                ring_index: Some(r1d.ring_index),
                field: "effective_preload_per_bolt_n".into(),
                requested: format!("1D={:.3} N", r1d.effective_preload_per_bolt_n),
                effective: format!("CCX={:.3} N", rccx.effective_preload_per_bolt_n),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE}: Ring #{} ('{}') preload diverges between 1D ({:.3} N) and CalculiX B31 ({:.3} N).",
                    r1d.ring_index,
                    r1d.name,
                    r1d.effective_preload_per_bolt_n,
                    rccx.effective_preload_per_bolt_n
                ),
            });
        }
        if (r1d.effective_shank_diameter_mm - rccx.effective_shank_diameter_mm).abs() > 0.15 {
            diffs.push(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE.into(),
                scope: LoadContractScope::CrossSolver1DVsCcx,
                ring_index: Some(r1d.ring_index),
                field: "effective_shank_diameter_mm".into(),
                requested: format!("1D={:.3} mm", r1d.effective_shank_diameter_mm),
                effective: format!("CCX={:.3} mm", rccx.effective_shank_diameter_mm),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE}: Ring #{} ('{}') shank diameter diverges between 1D ({:.3} mm) and CalculiX B31 ({:.3} mm).",
                    r1d.ring_index,
                    r1d.name,
                    r1d.effective_shank_diameter_mm,
                    rccx.effective_shank_diameter_mm
                ),
            });
        }
    }
    diffs
}

/// Fail-closed release-readiness validator for an exported CalculiX `.inp` deck: verifies load
/// contract, optional CAD part/assembly feature binding, strict CalculiX deck syntax, and exact
/// agreement between the independently parsed `.inp` `B31` deck and the requested load contract.
pub fn validate_calculix_export_release_readiness(
    doc: Option<&PartDocument>,
    asm: Option<&AssemblyDocument>,
    load_case: &ScanLoadCase,
    report: &CalculixExportReport,
    deck_text: &str,
) -> Result<(), Vec<String>> {
    let mut errs: Vec<String> = Vec::new();
    if let Some(d) = doc {
        if let Err(e) = validate_load_case_against_part(d, load_case) {
            errs.extend(e);
        }
    } else if let Some(a) = asm {
        if let Err(e) = validate_load_case_against_assembly(a, load_case) {
            errs.extend(e);
        }
    } else if let Err(e) = validate_tolerance_scan_release_readiness(load_case) {
        errs.extend(e);
    }

    for syntax_err in validate_calculix_inp(deck_text) {
        errs.push(format!("{LOAD_CONTRACT_DECK_MISMATCH_CODE}: {syntax_err}"));
    }

    let parsed = parse_generated_ccx_b31_deck(deck_text);
    for d in verify_parsed_ccx_b31_deck_against_load_case(&parsed, load_case) {
        if !errs.contains(&d.message) {
            errs.push(d.message);
        }
    }

    if !report.load_contract.is_release_grade_ready() {
        let blocking = report.load_contract.blocking_messages();
        if blocking.is_empty() {
            errs.push(format!(
                "{LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE}: Load contract status {:?} is not release-grade ready (exact_load_spec_match={}, placement_match={:?}).",
                report.load_contract.status,
                report.load_contract.exact_load_spec_match,
                report.load_contract.placement_match
            ));
        } else {
            for msg in blocking {
                if !errs.contains(&msg) {
                    errs.push(msg);
                }
            }
        }
    }
    if !report.omitted_components.is_empty() {
        errs.push(format!(
            "{LOAD_CONTRACT_PROXY_GEOMETRY_CODE}: Assembly export omitted {} component(s): {}",
            report.omitted_components.len(),
            report.omitted_components.join(", ")
        ));
    }

    if errs.is_empty() {
        Ok(())
    } else {
        Err(errs)
    }
}

/// Release-grade single-part CalculiX `.inp` export: fails closed (writing NO `.inp` file to
/// `out_path`) whenever the load case, CAD geometry binding, B31 mesh placement, deck syntax,
/// or independently parsed `.inp` deck disagrees with the requested load contract.
pub fn export_release_grade_calculix_inp(
    doc: &PartDocument,
    load_case: &ScanLoadCase,
    cfg: &CalculixExportConfig,
    out_path: &Path,
) -> Result<CalculixExportReport, CoreError> {
    if !cfg.include_bolt_pretension {
        return Err(CoreError::InvalidDocument(format!(
            "{FASTENER_SPEC_MISSING_CODE}: Release-grade CalculiX export requires include_bolt_pretension=true."
        )));
    }
    if let Err(errs) = validate_load_case_against_part(doc, load_case) {
        return Err(CoreError::InvalidDocument(errs.join(" | ")));
    }
    let stage_path = out_path.with_extension("inp.release_staging");
    let res = export_calculix_inp(doc, load_case, cfg, &stage_path);
    match res {
        Ok(mut report) => {
            let deck_text = std::fs::read_to_string(&stage_path)?;
            if let Err(errs) = validate_calculix_export_release_readiness(
                Some(doc),
                None,
                load_case,
                &report,
                &deck_text,
            ) {
                let _ = std::fs::remove_file(&stage_path);
                return Err(CoreError::InvalidDocument(errs.join(" | ")));
            }
            if let Some(parent) = out_path.parent() {
                if !parent.as_os_str().is_empty() {
                    std::fs::create_dir_all(parent)?;
                }
            }
            std::fs::rename(&stage_path, out_path)?;
            report.output_path = out_path.to_string_lossy().to_string();
            Ok(report)
        }
        Err(e) => {
            let _ = std::fs::remove_file(&stage_path);
            Err(e)
        }
    }
}

/// Release-grade multi-body assembly CalculiX `.inp` export: fails closed (writing NO `.inp` file
/// to `out_path`) whenever the load case, CAD geometry binding, B31 mesh placement, omitted
/// bodies, deck syntax, or independently parsed `.inp` deck disagrees with the requested contract.
pub fn export_release_grade_assembly_calculix_inp(
    asm: &AssemblyDocument,
    load_case: &ScanLoadCase,
    cfg: &CalculixExportConfig,
    out_path: &Path,
) -> Result<CalculixExportReport, CoreError> {
    if !cfg.include_bolt_pretension {
        return Err(CoreError::InvalidDocument(format!(
            "{FASTENER_SPEC_MISSING_CODE}: Release-grade assembly CalculiX export requires include_bolt_pretension=true."
        )));
    }
    if let Err(errs) = validate_load_case_against_assembly(asm, load_case) {
        return Err(CoreError::InvalidDocument(errs.join(" | ")));
    }
    let stage_path = out_path.with_extension("inp.release_staging");
    let res = export_assembly_calculix_inp(asm, load_case, cfg, &stage_path);
    match res {
        Ok(mut report) => {
            let deck_text = std::fs::read_to_string(&stage_path)?;
            if let Err(errs) = validate_calculix_export_release_readiness(
                None,
                Some(asm),
                load_case,
                &report,
                &deck_text,
            ) {
                let _ = std::fs::remove_file(&stage_path);
                return Err(CoreError::InvalidDocument(errs.join(" | ")));
            }
            if let Some(parent) = out_path.parent() {
                if !parent.as_os_str().is_empty() {
                    std::fs::create_dir_all(parent)?;
                }
            }
            std::fs::rename(&stage_path, out_path)?;
            report.output_path = out_path.to_string_lossy().to_string();
            Ok(report)
        }
        Err(e) => {
            let _ = std::fs::remove_file(&stage_path);
            Err(e)
        }
    }
}

/// Exports a single `PartDocument` and `ScanLoadCase` as a solver-valid nonlinear CalculiX `.inp`
/// deck with `C3D4` tetrahedral elements, exact `TYPE=ELEMENT` exterior boundary surfaces (`S1..S4`),
/// genuine 1D `B31` pre-tensioned bolt elements (`*PRE-TENSION SECTION, ELEMENT=..., NODE=...`),
/// consistent `mm/N/MPa/tonne` units, and 2 `*STEP, NLGEOM` load steps (Step 1: Bolt Pre-Tension +
/// Axial Draw / Cone Pressure; Step 2: `CENTRIF` + Cutting Load).
///
/// Single-part exports intentionally omit fake self-contact `*CONTACT PAIR` cards; for genuine
/// multi-body surface-to-surface contact between distinct solids use [`export_assembly_calculix_inp`].
pub fn export_calculix_inp(
    doc: &PartDocument,
    load_case: &ScanLoadCase,
    cfg: &CalculixExportConfig,
    out_path: &Path,
) -> Result<CalculixExportReport, CoreError> {
    validate_calculix_load_case(load_case)?;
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

    ensure_positive_tet4_jacobians(&nodes, &mut tets);
    let ext_faces = extract_tet4_exterior_element_faces(&nodes, &tets);

    // 2. Classify boundary node sets & real exterior element-face surfaces (spindle axis = Y)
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
    let mut n_draw_load: Vec<usize> = Vec::new();

    for (idx, p) in nodes.iter().enumerate() {
        let nid = idx + 1;
        let y_rel = (p[1] - bmin[1]) / dy;
        let r = (p[0] - cx).hypot(p[2] - cz);

        if p[1] <= bmin[1] + tol_y {
            n_spindle_fix.push(nid);
        }
        if (0.18..=0.55).contains(&y_rel) && r <= 0.68 * r_max {
            n_draw_load.push(nid);
        }
    }

    if n_spindle_fix.is_empty() {
        let min_node = nodes
            .iter()
            .enumerate()
            .min_by(|a, b| a.1[1].total_cmp(&b.1[1]))
            .map(|(i, _)| i + 1)
            .unwrap_or(1);
        n_spindle_fix.push(min_node);
    }
    let fixed_set: HashSet<usize> = n_spindle_fix.iter().copied().collect();
    n_draw_load.retain(|nid| !fixed_set.contains(nid));
    if n_draw_load.is_empty() {
        for (idx, p) in nodes.iter().enumerate() {
            let nid = idx + 1;
            let y_rel = (p[1] - bmin[1]) / dy;
            if !fixed_set.contains(&nid) && (0.20..=0.65).contains(&y_rel) {
                n_draw_load.push(nid);
            }
        }
        if n_draw_load.is_empty() {
            if let Some(nid) = (1..=nodes.len()).find(|id| !fixed_set.contains(id)) {
                n_draw_load.push(nid);
            } else {
                n_draw_load.push(nodes.len().max(1));
            }
        }
    }

    // Select real exterior element faces for clamping cone / top load surface (`SURF_CONE`)
    let mut surf_cone_faces: Vec<&Tet4SurfaceFace> = ext_faces
        .iter()
        .filter(|f| {
            let y_rel = (f.centroid[1] - bmin[1]) / dy;
            let r = (f.centroid[0] - cx).hypot(f.centroid[2] - cz);
            y_rel >= 0.45 && r <= 0.78 * r_max
        })
        .collect();
    if surf_cone_faces.is_empty() {
        surf_cone_faces = ext_faces
            .iter()
            .filter(|f| (f.centroid[1] - bmin[1]) / dy >= 0.65)
            .collect();
    }
    if surf_cone_faces.is_empty() && !ext_faces.is_empty() {
        surf_cone_faces.push(&ext_faces[ext_faces.len() - 1]);
    }

    let mut n_cone_contact_set: HashSet<usize> = HashSet::new();
    for f in &surf_cone_faces {
        for &ni in &f.node_indices {
            let nid = ni + 1;
            if !fixed_set.contains(&nid) {
                n_cone_contact_set.insert(nid);
            }
        }
    }
    let mut n_cone_contact: Vec<usize> = n_cone_contact_set.into_iter().collect();
    n_cone_contact.sort_unstable();
    if n_cone_contact.is_empty() {
        for (idx, p) in nodes.iter().enumerate() {
            let nid = idx + 1;
            if !fixed_set.contains(&nid) && p[1] >= bmax[1] - tol_y * 2.5 {
                n_cone_contact.push(nid);
            }
        }
        if n_cone_contact.is_empty() {
            if let Some(nid) = (1..=nodes.len()).rev().find(|id| !fixed_set.contains(id)) {
                n_cone_contact.push(nid);
            } else {
                n_cone_contact.push(nodes.len().max(1));
            }
        }
    }

    // 3. Build 1D B31 pre-tensioned bolts when enabled (ZERO silent default bolt fabrication!)
    let bolt_specs: Vec<BoltPreloadSpec> = if cfg.include_bolt_pretension {
        load_case.bolts.clone()
    } else {
        Vec::new()
    };
    let exterior_solid_nodes: HashSet<usize> = ext_faces
        .iter()
        .flat_map(|f| f.node_indices.iter().map(|&ni| ni + 1))
        .collect();
    let ring_start_angles_deg: Vec<f64> = bolt_specs
        .iter()
        .map(|spec| {
            spec.geometry_binding
                .as_ref()
                .and_then(|b| b.cad_feature_id)
                .and_then(|fid| {
                    work_doc
                        .features
                        .iter()
                        .find(|f| f.id == fid && !f.suppressed)
                })
                .and_then(|feat| match feat.kind {
                    FeatureKind::CircularHolePattern {
                        start_angle_deg, ..
                    } => Some(start_angle_deg),
                    _ => None,
                })
                .unwrap_or(0.0)
        })
        .collect();

    let mut next_node_id = nodes.len() + 1;
    let mut next_elem_id = tets.len() + 1;
    let b31_build = build_b31_pretension_bolts(
        &bolt_specs,
        &nodes,
        0,
        &fixed_set,
        &exterior_solid_nodes,
        &ring_start_angles_deg,
        cx,
        cz,
        bmin[1],
        bmax[1],
        dy,
        r_max,
        &mut next_node_id,
        &mut next_elem_id,
    );
    let bolts = b31_build.bolts;

    // 4. Assemble solver-valid CalculiX .inp deck
    let mut inp = String::with_capacity(nodes.len() * 48 + tets.len() * 40 + 6144);
    let mat_id = sanitize_ccx_ident(work_doc.material.name());
    let e_mpa = work_doc.material.youngs_modulus_mpa();
    let nu = work_doc.material.poissons_ratio();
    // Consistent mm / N / MPa / tonne units: 1 g/cm³ = 1e-9 tonne/mm³
    let rho_tonne_mm3 = work_doc.material.density_g_cm3() * 1e-9;

    let _ = writeln!(inp, "*HEADING");
    let _ = writeln!(
        inp,
        "Hainbuch CAD v{} CalculiX Deck - {} (Units: mm, N, MPa, tonne, s)",
        env!("CARGO_PKG_VERSION"),
        work_doc.name
    );
    let _ = writeln!(
        inp,
        "** Mesher: {} | Solid Nodes: {} | C3D4 Elements: {} | B31 Bolts: {} | RPM: {:.0} | F_ax: {:.0} N",
        mesher_used,
        nodes.len(),
        tets.len(),
        bolts.len(),
        load_case.spindle_rpm,
        load_case.axial_draw_force_n
    );
    for pa in &b31_build.placement_audits {
        let _ = writeln!(
            inp,
            "** B31_PLACEMENT: ring #{} ('{}') kind={:?} req_r={:.3}mm mean_r={:.3}mm max_dr={:.4}mm (lever_arm_bound={:.3}% <= {:.2}%) max_dy={:.4}mm cad_hole_rim_verified={}",
            pa.ring_index,
            pa.ring_name,
            pa.placement_kind,
            pa.requested_radius_mm,
            pa.mean_actual_radius_mm,
            pa.max_radial_snap_error_mm,
            pa.relative_bending_lever_arm_bound * 100.0,
            pa.max_release_lever_arm_bound * 100.0,
            pa.max_axial_snap_error_mm,
            pa.cad_hole_rim_verified
        );
    }
    for d in &b31_build.discrepancies {
        let _ = writeln!(inp, "** LOAD_CONTRACT: {}", d.message);
    }

    // *NODE (solid)
    let _ = writeln!(inp, "*NODE, NSET=NALL");
    for (idx, p) in nodes.iter().enumerate() {
        let _ = writeln!(inp, "{}, {:.6}, {:.6}, {:.6}", idx + 1, p[0], p[1], p[2]);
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

    // Real exterior element-face *SURFACE, TYPE=ELEMENT for cone pressure/clamping load
    if !surf_cone_faces.is_empty() {
        let _ = writeln!(inp, "*SURFACE, TYPE=ELEMENT, NAME=SURF_CONE");
        for f in &surf_cone_faces {
            let _ = writeln!(inp, "{}, {}", f.elem_id, f.face_label);
        }
    }

    // 1D B31 Pre-Tensioned Bolts (nodes, B31 elements, beam section, equations, pre-tension sections)
    write_b31_bolts_section(&mut inp, &bolts, &mat_id);

    // Global boundary conditions (spindle base + anchored bolt thread bases)
    let _ = writeln!(inp, "*BOUNDARY");
    let _ = writeln!(inp, "N_SPINDLE_FIX, 1, 3, 0.0");
    if !bolts.is_empty() {
        let _ = writeln!(inp, "N_BOLT_BASE, 1, 6, 0.0");
    }

    // Cone clamping pressure derived from wedge draw force (no silent 0.5..=180 MPa clamp!)
    let surf_cone_area_mm2: f64 = surf_cone_faces.iter().map(|f| f.area_mm2).sum();
    let alpha_rad = load_case.cone_half_angle_deg.clamp(1.0, 45.0).to_radians();
    let rho_f_rad = load_case.cone_friction_mu.clamp(0.0, 0.6).atan();
    let f_rad_nom = load_case.axial_draw_force_n.max(0.0) / (alpha_rad + rho_f_rad).tan();
    let mut cone_pressure_clamped_disc: Option<LoadContractDiscrepancy> = None;
    let cone_pressure_mpa = if surf_cone_area_mm2 > 1e-3 && f_rad_nom > 1.0 {
        let raw_p = f_rad_nom / surf_cone_area_mm2;
        if raw_p > 2_500.0 {
            cone_pressure_clamped_disc = Some(LoadContractDiscrepancy {
                code: LOAD_CONTRACT_OPERATING_LOAD_CLAMPED_CODE.into(),
                scope: LoadContractScope::CalculixB31Deck,
                ring_index: None,
                field: "cone_pressure_mpa".into(),
                requested: format!("{raw_p:.3} MPa"),
                effective: "2500.000 MPa".into(),
                blocks_release: true,
                unsupported: true,
                message: format!(
                    "{LOAD_CONTRACT_OPERATING_LOAD_CLAMPED_CODE}: Derived single-part cone pressure {raw_p:.3} MPa exceeded 2500.0 MPa ceiling (surf_cone_area={surf_cone_area_mm2:.2} mm^2)."
                ),
            });
            2_500.0
        } else {
            raw_p
        }
    } else {
        0.0
    };

    // Step 1: Bolt Pre-Tension + Axial Draw Force + Clamping Surface Pressure
    let _ = writeln!(inp, "*STEP, NLGEOM");
    let _ = writeln!(inp, "*STATIC");
    let _ = writeln!(inp, "0.25, 1.0, 1.0E-5, 0.5");
    let _ = writeln!(inp, "*CLOAD");
    for b in &bolts {
        let _ = writeln!(inp, "{}, 1, {:.3}", b.ctrl_node_id, b.preload_n);
    }
    let f_draw_per_node = -load_case.axial_draw_force_n / (n_draw_load.len().max(1) as f64);
    for &nid in &n_draw_load {
        let _ = writeln!(inp, "{nid}, 2, {f_draw_per_node:.4}");
    }
    if !surf_cone_faces.is_empty() && cone_pressure_mpa > 0.0 {
        let _ = writeln!(inp, "*DSLOAD");
        let _ = writeln!(inp, "SURF_CONE, P, {cone_pressure_mpa:.4}");
    }
    // Restrict DISP output to solid nodes (`NALL`) so generalized B31 *PRE-TENSION control DOFs
    // do not pollute physical displacement or radial TIR calculations.
    let _ = writeln!(inp, "*NODE FILE, NSET=NALL");
    let _ = writeln!(inp, "U");
    let _ = writeln!(inp, "*EL FILE");
    let _ = writeln!(inp, "S, E");
    let _ = writeln!(inp, "*NODE PRINT, NSET=N_CONE_CONTACT");
    let _ = writeln!(inp, "U");
    let _ = writeln!(inp, "*END STEP");

    // Step 2: Lock Bolt Pre-Tension + Centrifugal Speed + Superimposed Draw & Cutting Loads
    let _ = writeln!(inp, "*STEP, NLGEOM");
    let _ = writeln!(inp, "*STATIC");
    let _ = writeln!(inp, "0.25, 1.0, 1.0E-5, 0.5");
    if !bolts.is_empty() {
        // Freeze pre-tension control DOF 1 at its end-of-Step-1 shortening so bolts behave as
        // tightened elastic fasteners rather than constant-force actuators under cutting load.
        let _ = writeln!(inp, "*BOUNDARY, FIXED");
        let _ = writeln!(inp, "N_PRETENSION_CTRL, 1, 1");
    }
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
    // Use OP=NEW to clear Step 1's bolt preload *CLOAD (now locked via *BOUNDARY, FIXED) and
    // explicitly superimpose Step 1 axial draw load + Step 2 radial/axial cutting loads without
    // OP=MOD overwriting shared nodes.
    let mut step2_cloads: std::collections::BTreeMap<(usize, u8), f64> =
        std::collections::BTreeMap::new();
    for &nid in &n_draw_load {
        *step2_cloads.entry((nid, 2)).or_insert(0.0) += f_draw_per_node;
    }
    let f_rad_node = load_case.radial_cutting_force_n / (n_cone_contact.len().max(1) as f64);
    let f_ax_cut_node = -load_case.axial_cutting_force_n / (n_cone_contact.len().max(1) as f64);
    for &nid in &n_cone_contact {
        *step2_cloads.entry((nid, 1)).or_insert(0.0) += f_rad_node;
        if f_ax_cut_node.abs() > 1e-6 {
            *step2_cloads.entry((nid, 2)).or_insert(0.0) += f_ax_cut_node;
        }
    }
    let _ = writeln!(inp, "*CLOAD, OP=NEW");
    for ((nid, dof), val) in step2_cloads {
        if val.abs() > 1e-9 {
            let _ = writeln!(inp, "{nid}, {dof}, {val:.4}");
        }
    }
    let _ = writeln!(inp, "*NODE FILE, NSET=NALL");
    let _ = writeln!(inp, "U");
    let _ = writeln!(inp, "*EL FILE");
    let _ = writeln!(inp, "S, E");
    let _ = writeln!(inp, "*NODE PRINT, NSET=N_CONE_CONTACT");
    let _ = writeln!(inp, "U");
    let _ = writeln!(inp, "*END STEP");

    if let Some(parent) = out_path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)?;
        }
    }
    std::fs::write(out_path, inp.as_bytes())?;

    let total_nodes = next_node_id - 1;
    let total_elems = next_elem_id - 1;

    // 5. Independently parse the ACTUALLY GENERATED .inp deck & assemble shared LoadContractAudit
    let parsed_b31 = parse_generated_ccx_b31_deck(&inp);
    let audit_1d = audit_1d_load_contract(load_case);
    let mut load_contract = LoadContractAudit {
        status: LoadContractStatus::ExactMatch,
        scope: Some(LoadContractScope::CalculixB31Deck),
        unit_system: audit_1d.unit_system.clone(),
        release_grade_ready: false,
        exact_load_spec_match: false,
        placement_match: PlacementMatchKind::UnverifiedOrOutOfTolerance,
        requested_rings: audit_1d.requested_rings.clone(),
        effective_rings: b31_build.effective_rings,
        placement_audits: b31_build.placement_audits,
        discrepancies: audit_1d.discrepancies.clone(),
        proxy_caveats: b31_build.proxy_caveats,
    };
    load_contract.proxy_caveats.push(format!(
        "Single-part SURF_CONE pressure patch ({:.1} mm^2, {:.2} MPa) selected geometrically from exterior faces (y_rel >= 0.45, r <= 0.78*r_max); use multi-body assembly export for physical cone contact.",
        surf_cone_area_mm2, cone_pressure_mpa
    ));
    if let Some(d) = cone_pressure_clamped_disc {
        load_contract.discrepancies.push(d);
    }
    if cfg.include_bolt_pretension {
        for d in b31_build.discrepancies {
            if !load_contract
                .discrepancies
                .iter()
                .any(|ex| ex.message == d.message)
            {
                load_contract.discrepancies.push(d);
            }
        }
        for d in verify_parsed_ccx_b31_deck_against_load_case(&parsed_b31, load_case) {
            if !load_contract
                .discrepancies
                .iter()
                .any(|ex| ex.message == d.message)
            {
                load_contract.discrepancies.push(d);
            }
        }
        for d in audit_cross_solver_load_contract(&audit_1d, &load_contract) {
            if !load_contract
                .discrepancies
                .iter()
                .any(|ex| ex.message == d.message)
            {
                load_contract.discrepancies.push(d);
            }
        }
    }
    load_contract.finalize_status();

    let mut single_export_warnings: Vec<String> = Vec::new();
    if cfg.include_bolt_pretension {
        for msg in load_contract.blocking_messages() {
            if !single_export_warnings.contains(&msg) {
                single_export_warnings.push(msg);
            }
        }
    }

    Ok(CalculixExportReport {
        output_path: out_path.to_string_lossy().to_string(),
        node_count: total_nodes,
        element_count: total_elems,
        bolt_pretension_sections: bolts.len(),
        defeature_report,
        mesher_used,
        file_size_bytes: inp.len(),
        omitted_components: Vec::new(),
        export_warnings: single_export_warnings,
        contact_pairs_count: 0,
        contact_overlap_area_mm2: 0.0,
        body_bc_summary: vec![format!(
            "Body 1 ({}): Fixed (N_SPINDLE_FIX, Einzelteil-Deck)",
            work_doc.name
        )],
        load_contract,
        parsed_b31_deck: Some(parsed_b31),
    })
}

struct MeshedAssemblyBody {
    body_index: usize,
    comp_id: u32,
    is_fixed: bool,
    name: String,
    material: MaterialKind,
    node_offset: usize,
    elem_offset: usize,
    nodes: Vec<[f64; 3]>,
    tets: Vec<[usize; 4]>,
    ext_faces: Vec<Tet4SurfaceFace>,
    bmin: [f64; 3],
    bmax: [f64; 3],
    mesher_used: String,
}

struct DetectedContactPair {
    master_body_idx: usize,
    slave_body_idx: usize,
    master_faces: Vec<Tet4SurfaceFace>,
    slave_faces: Vec<Tet4SurfaceFace>,
    adjust_mm: f64,
    min_gap_mm: f64,
    overlap_area_mm2: f64,
}

/// Projects both triangles onto the master face's local orthonormal tangent plane `(u, v)` and
/// computes their exact 2D polygon intersection via zero-allocation Sutherland-Hodgman clipping.
///
/// Returns `Some((overlap_area_mm2, overlap_fraction))` where `overlap_fraction` is the clipped
/// area divided by `min(area_master_2d, area_slave_2d)`, or `None` when the projected polygons
/// are disjoint or touch only along a degenerate edge/vertex.
fn projected_triangle_overlap_2d(
    m_pts: [[f64; 3]; 3],
    m_normal: [f64; 3],
    m_origin: [f64; 3],
    s_pts: [[f64; 3]; 3],
) -> Option<(f64, f64)> {
    let ref_v = if m_normal[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let d = ref_v[0] * m_normal[0] + ref_v[1] * m_normal[1] + ref_v[2] * m_normal[2];
    let ux = ref_v[0] - d * m_normal[0];
    let uy = ref_v[1] - d * m_normal[1];
    let uz = ref_v[2] - d * m_normal[2];
    let u_len = (ux * ux + uy * uy + uz * uz).sqrt();
    if !u_len.is_finite() || u_len < 1e-12 {
        return None;
    }
    let u = [ux / u_len, uy / u_len, uz / u_len];
    let v = [
        m_normal[1] * u[2] - m_normal[2] * u[1],
        m_normal[2] * u[0] - m_normal[0] * u[2],
        m_normal[0] * u[1] - m_normal[1] * u[0],
    ];

    let proj = |p: [f64; 3]| -> [f64; 2] {
        let r = [p[0] - m_origin[0], p[1] - m_origin[1], p[2] - m_origin[2]];
        [
            r[0] * u[0] + r[1] * u[1] + r[2] * u[2],
            r[0] * v[0] + r[1] * v[1] + r[2] * v[2],
        ]
    };
    let mut tm = [proj(m_pts[0]), proj(m_pts[1]), proj(m_pts[2])];
    let mut ts = [proj(s_pts[0]), proj(s_pts[1]), proj(s_pts[2])];

    // Fast 2D AABB separating-axis rejection
    let (mut m_min_x, mut m_max_x) = (tm[0][0], tm[0][0]);
    let (mut m_min_y, mut m_max_y) = (tm[0][1], tm[0][1]);
    let (mut s_min_x, mut s_max_x) = (ts[0][0], ts[0][0]);
    let (mut s_min_y, mut s_max_y) = (ts[0][1], ts[0][1]);
    for k in 1..3 {
        m_min_x = m_min_x.min(tm[k][0]);
        m_max_x = m_max_x.max(tm[k][0]);
        m_min_y = m_min_y.min(tm[k][1]);
        m_max_y = m_max_y.max(tm[k][1]);
        s_min_x = s_min_x.min(ts[k][0]);
        s_max_x = s_max_x.max(ts[k][0]);
        s_min_y = s_min_y.min(ts[k][1]);
        s_max_y = s_max_y.max(ts[k][1]);
    }
    if m_max_x <= s_min_x || s_max_x <= m_min_x || m_max_y <= s_min_y || s_max_y <= m_min_y {
        return None;
    }

    let signed_tri_area = |t: [[f64; 2]; 3]| -> f64 {
        0.5 * ((t[1][0] - t[0][0]) * (t[2][1] - t[0][1])
            - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0]))
    };
    let mut am = signed_tri_area(tm);
    if am < 0.0 {
        tm.swap(1, 2);
        am = -am;
    }
    let mut as_ = signed_tri_area(ts);
    if as_ < 0.0 {
        ts.swap(1, 2);
        as_ = -as_;
    }
    if !am.is_finite() || !as_.is_finite() || am <= 1e-8 || as_ <= 1e-8 {
        return None;
    }

    // Sutherland-Hodgman clip of subject triangle `ts` against the 3 CCW half-planes of `tm`
    // (intersection of two triangles is a convex polygon with at most 6 vertices).
    let mut poly = [[0.0_f64; 2]; 8];
    poly[0] = ts[0];
    poly[1] = ts[1];
    poly[2] = ts[2];
    let mut n_poly = 3usize;
    for edge_i in 0..3 {
        let a = tm[edge_i];
        let b = tm[(edge_i + 1) % 3];
        let ex = b[0] - a[0];
        let ey = b[1] - a[1];
        let edge_dist = |p: [f64; 2]| -> f64 { ex * (p[1] - a[1]) - ey * (p[0] - a[0]) };

        let mut out = [[0.0_f64; 2]; 8];
        let mut n_out = 0usize;
        let mut prev = poly[n_poly - 1];
        let mut prev_d = edge_dist(prev);
        for &cur in &poly[..n_poly] {
            let cur_d = edge_dist(cur);
            let prev_in = prev_d >= -1e-11;
            let cur_in = cur_d >= -1e-11;
            if cur_in {
                if !prev_in {
                    let denom = prev_d - cur_d;
                    if denom.abs() > 1e-15 && n_out < out.len() {
                        let t = (prev_d / denom).clamp(0.0, 1.0);
                        out[n_out] = [
                            prev[0] + t * (cur[0] - prev[0]),
                            prev[1] + t * (cur[1] - prev[1]),
                        ];
                        n_out += 1;
                    }
                }
                if n_out < out.len() {
                    out[n_out] = cur;
                    n_out += 1;
                }
            } else if prev_in {
                let denom = prev_d - cur_d;
                if denom.abs() > 1e-15 && n_out < out.len() {
                    let t = (prev_d / denom).clamp(0.0, 1.0);
                    out[n_out] = [
                        prev[0] + t * (cur[0] - prev[0]),
                        prev[1] + t * (cur[1] - prev[1]),
                    ];
                    n_out += 1;
                }
            }
            prev = cur;
            prev_d = cur_d;
        }
        poly = out;
        n_poly = n_out;
        if n_poly < 3 {
            return None;
        }
    }

    let mut area2 = 0.0_f64;
    for i in 0..n_poly {
        let p = poly[i];
        let q = poly[(i + 1) % n_poly];
        area2 += p[0] * q[1] - q[0] * p[1];
    }
    let overlap_area = 0.5 * area2.abs();
    if !overlap_area.is_finite() || overlap_area <= 1e-8 {
        return None;
    }
    let overlap_frac = overlap_area / am.min(as_);
    Some((overlap_area, overlap_frac))
}

/// Strict contact-interface detector requiring:
/// 1) bounded AABB proximity (<= 6 mm),
/// 2) strictly opposing outward normals (`dot(n_slave, n_master) <= -0.35`, rejecting side walls),
/// 3) bounded front-facing normal gap (`-1.5 mm <= signed_n <= 5.0 mm`), and
/// 4) exact 2D projected triangle-triangle polygon intersection (`Sutherland-Hodgman`) on the
///    master tangent plane with positive overlap area (`>= 1e-4 mm²`, fraction `>= 1%`).
///
/// Never fabricates contact from non-opposing or horizontally disjoint faces.
fn find_strict_opposing_contact_pair(
    master: &MeshedAssemblyBody,
    master_body_idx: usize,
    slave: &MeshedAssemblyBody,
    slave_body_idx: usize,
) -> Result<DetectedContactPair, String> {
    // 1. AABB proximity pre-check
    let mut aabb_gap_sq = 0.0_f64;
    for k in 0..3 {
        let g = (master.bmin[k] - slave.bmax[k])
            .max(slave.bmin[k] - master.bmax[k])
            .max(0.0);
        aabb_gap_sq += g * g;
    }
    let aabb_gap = aabb_gap_sq.sqrt();
    if aabb_gap > 6.0 {
        return Err(format!(
            "Körper {} ('{}') und Körper {} ('{}') sind {:.2} mm voneinander getrennt (> 6.0 mm)",
            master.body_index, master.name, slave.body_index, slave.name, aabb_gap
        ));
    }

    const MAX_NORMAL_DOT: f64 = -0.35;
    const MAX_NORMAL_GAP_MM: f64 = 5.0;
    const MAX_INTERFERENCE_MM: f64 = 1.5;
    const MIN_OVERLAP_AREA_MM2: f64 = 1e-4;
    const MIN_OVERLAP_FRACTION: f64 = 0.01;

    // Collect every exact 2D overlapping opposing-normal triangle pair `(si, mi, n_gap, ov_area)`
    let mut overlaps: Vec<(usize, usize, f64, f64)> = Vec::new();
    for (si, sf) in slave.ext_faces.iter().enumerate() {
        let s_pts = [
            slave.nodes[sf.node_indices[0]],
            slave.nodes[sf.node_indices[1]],
            slave.nodes[sf.node_indices[2]],
        ];
        for (mi, mf) in master.ext_faces.iter().enumerate() {
            let ndot = sf.outward_normal[0] * mf.outward_normal[0]
                + sf.outward_normal[1] * mf.outward_normal[1]
                + sf.outward_normal[2] * mf.outward_normal[2];
            if !ndot.is_finite() || ndot > MAX_NORMAL_DOT {
                continue;
            }
            let dx = sf.centroid[0] - mf.centroid[0];
            let dy = sf.centroid[1] - mf.centroid[1];
            let dz = sf.centroid[2] - mf.centroid[2];
            let signed_n =
                dx * mf.outward_normal[0] + dy * mf.outward_normal[1] + dz * mf.outward_normal[2];
            if !signed_n.is_finite()
                || signed_n < -MAX_INTERFERENCE_MM
                || signed_n > MAX_NORMAL_GAP_MM
            {
                continue;
            }
            let n_gap = signed_n.abs();
            let m_pts = [
                master.nodes[mf.node_indices[0]],
                master.nodes[mf.node_indices[1]],
                master.nodes[mf.node_indices[2]],
            ];
            let Some((ov_area, ov_frac)) =
                projected_triangle_overlap_2d(m_pts, mf.outward_normal, mf.centroid, s_pts)
            else {
                continue;
            };
            if ov_area >= MIN_OVERLAP_AREA_MM2 && ov_frac >= MIN_OVERLAP_FRACTION {
                overlaps.push((si, mi, n_gap, ov_area));
            }
        }
    }

    if overlaps.is_empty() {
        return Err(format!(
            "Keine gegenüberliegenden 2D-überlappenden Kontaktflächen zwischen Körper {} ('{}') und Körper {} ('{}') gefunden (Normalen-Check dot <= {:.2}, Spalt <= {:.1} mm)",
            master.body_index, master.name, slave.body_index, slave.name, MAX_NORMAL_DOT, MAX_NORMAL_GAP_MM
        ));
    }

    let min_n_gap = overlaps.iter().map(|o| o.2).fold(f64::INFINITY, f64::min);
    let gap_tol = (min_n_gap + 0.50).clamp(0.35, MAX_NORMAL_GAP_MM);

    let mut master_used: HashSet<usize> = HashSet::new();
    let mut slave_used: HashSet<usize> = HashSet::new();
    let mut master_faces: Vec<Tet4SurfaceFace> = Vec::new();
    let mut slave_faces: Vec<Tet4SurfaceFace> = Vec::new();
    let mut slave_overlap_acc: HashMap<usize, f64> = HashMap::new();

    for &(si, mi, n_gap, ov_area) in &overlaps {
        if n_gap <= gap_tol {
            if slave_used.insert(si) {
                slave_faces.push(slave.ext_faces[si]);
            }
            if master_used.insert(mi) {
                master_faces.push(master.ext_faces[mi]);
            }
            *slave_overlap_acc.entry(si).or_insert(0.0) += ov_area;
        }
    }

    if slave_faces.is_empty() || master_faces.is_empty() {
        return Err(format!(
            "Kontaktpatch zwischen Körper {} und Körper {} blieb nach Spaltfilterung ({:.2} mm) leer",
            master.body_index, slave.body_index, gap_tol
        ));
    }

    // Clamp each slave face's accumulated clipped overlap to its own physical area to avoid double-counting
    let overlap_area_mm2: f64 = slave_overlap_acc
        .iter()
        .map(|(&si, &acc)| acc.min(slave.ext_faces[si].area_mm2))
        .sum();

    // Base ADJUST on the true minimum interface gap (+ small closure margin) so curved cylindrical/
    // conical surfaces are never snapped across >1 mm into artificial initial interpenetration.
    let adjust_mm = (min_n_gap + 0.08).clamp(0.05, 0.75);
    Ok(DetectedContactPair {
        master_body_idx,
        slave_body_idx,
        master_faces,
        slave_faces,
        adjust_mm,
        min_gap_mm: min_n_gap,
        overlap_area_mm2,
    })
}

/// Exports a multi-body `AssemblyDocument` as a solver-valid 360° CalculiX `.inp` deck with
/// strictly disjoint global node/element IDs per solid (`E_BODY_1`..`E_BODY_4`), genuine 2-body
/// `*CONTACT PAIR, TYPE=SURFACE TO SURFACE` between real `*SURFACE, TYPE=ELEMENT` (`S1..S4`) faces
/// on distinct bodies, valid 2-value `*FRICTION` (`mu, 1.0E6`), 1D `B31` pre-tensioned flange bolts,
/// and 2 `*STEP, NLGEOM` load steps with `*CONTACT FILE` (`CDIS, CSTR`).
pub fn export_assembly_calculix_inp(
    asm: &AssemblyDocument,
    load_case: &ScanLoadCase,
    cfg: &CalculixExportConfig,
    out_path: &Path,
) -> Result<CalculixExportReport, CoreError> {
    validate_calculix_load_case(load_case)?;
    // Optionally auto-defeature embedded parts so small cosmetic fillets/engravings do not create
    // tiny sliver tetrahedra under bolt heads or contact patches
    let work_asm = if cfg.auto_defeature {
        let mut cloned = asm.clone();
        for comp in &mut cloned.components {
            if let ComponentSource::EmbeddedPart(part) = &mut comp.source {
                let (def_part, _) = defeature_for_simulation(part, &cfg.defeature_config, false);
                **part = def_part;
            }
        }
        cloned
    } else {
        asm.clone()
    };

    let build = work_asm.solve_and_build(0.25);
    if build.component_parts.is_empty() {
        return Err(CoreError::InvalidDocument(
            "AssemblyDocument enthaelt keine 3D-Komponenten fuer CalculiX .inp Export".into(),
        ));
    }

    // Match component materials, IDs, and fixed/grounded flags from assembly components by unique
    // `ComponentId` first (via `build.components[comp_idx].id`), falling back to name/part_number
    // only if absent so repeated identical component instances (e.g. jaw segments) NEVER collide.
    let mut part_materials_by_id: HashMap<u32, MaterialKind> = HashMap::new();
    let mut comp_fixed_by_id: HashMap<u32, bool> = HashMap::new();
    let mut part_materials: HashMap<String, MaterialKind> = HashMap::new();
    let mut comp_meta_by_name: HashMap<String, (u32, bool)> = HashMap::new();
    for comp in &work_asm.components {
        comp_fixed_by_id.insert(comp.id, comp.fixed);
        comp_meta_by_name
            .entry(comp.name.clone())
            .or_insert((comp.id, comp.fixed));
        comp_meta_by_name
            .entry(comp.part_number.clone())
            .or_insert((comp.id, comp.fixed));
        if let ComponentSource::EmbeddedPart(part) = &comp.source {
            part_materials_by_id.insert(comp.id, part.material);
            part_materials
                .entry(comp.name.clone())
                .or_insert(part.material);
            part_materials
                .entry(comp.part_number.clone())
                .or_insert(part.material);
        }
    }

    let resolve_comp_meta = |comp_idx: usize, fallback_slot: usize| -> (u32, bool, MaterialKind) {
        let cp = &build.component_parts[comp_idx];
        if let Some(rc) = build.components.get(comp_idx) {
            let cid = rc.id;
            let fixed = comp_fixed_by_id
                .get(&cid)
                .copied()
                .unwrap_or(fallback_slot == 0);
            let mat = part_materials_by_id
                .get(&cid)
                .or_else(|| part_materials.get(&cp.name))
                .or_else(|| part_materials.get(&cp.part_number))
                .copied()
                .unwrap_or(MaterialKind::AlloySteel42CrMo4);
            return (cid, fixed, mat);
        }
        let (cid, fixed) = comp_meta_by_name
            .get(&cp.name)
            .or_else(|| comp_meta_by_name.get(&cp.part_number))
            .copied()
            .unwrap_or(((fallback_slot + 1) as u32, fallback_slot == 0));
        let mat = part_materials
            .get(&cp.name)
            .or_else(|| part_materials.get(&cp.part_number))
            .copied()
            .unwrap_or(MaterialKind::AlloySteel42CrMo4);
        (cid, fixed, mat)
    };

    // Rank built solids with grounded/fixed components FIRST, then by volume descending,
    // so grounded spindle flanges are never dropped or replaced as Body 1 by larger free bodies.
    let mut ranked: Vec<(usize, f64, MassProperties)> = build
        .component_parts
        .iter()
        .enumerate()
        .filter_map(|(idx, cp)| {
            let mp = cp.solid.mass_properties();
            if mp.volume_mm3.is_finite() && mp.volume_mm3 > 1e-3 {
                Some((idx, mp.volume_mm3, mp))
            } else {
                None
            }
        })
        .collect();
    ranked.sort_by(|a, b| {
        let (_, fix_a, _) = resolve_comp_meta(a.0, a.0);
        let (_, fix_b, _) = resolve_comp_meta(b.0, b.0);
        fix_b.cmp(&fix_a).then_with(|| b.1.total_cmp(&a.1))
    });
    let mut omitted_components: Vec<String> = Vec::new();
    let mut export_warnings: Vec<String> = Vec::new();
    const MAX_CCX_ASSEMBLY_BODIES: usize = 4;
    if ranked.len() > MAX_CCX_ASSEMBLY_BODIES {
        for &(idx, vol, _) in &ranked[MAX_CCX_ASSEMBLY_BODIES..] {
            let name = build.component_parts[idx].name.clone();
            omitted_components.push(format!("{name} ({vol:.1} mm^3)"));
        }
        export_warnings.push(format!(
            "Multi-Body CalculiX export included the {} largest structural bodies and omitted {} smaller component(s): {}",
            MAX_CCX_ASSEMBLY_BODIES,
            omitted_components.len(),
            omitted_components.join(", ")
        ));
        ranked.truncate(MAX_CCX_ASSEMBLY_BODIES);
    }

    if ranked.is_empty() {
        return Err(CoreError::InvalidDocument(
            "AssemblyDocument enthaelt keine gueltigen Volumenkoerper fuer CalculiX .inp Export"
                .into(),
        ));
    }

    let res = cfg.grid_resolution.clamp(4, 24);
    let mut bodies: Vec<MeshedAssemblyBody> = Vec::with_capacity(ranked.len());
    let mut next_node_id = 1usize;
    let mut next_elem_id = 1usize;

    for (b_slot, (comp_idx, _vol, mp)) in ranked.into_iter().enumerate() {
        let cp = &build.component_parts[comp_idx];
        let (nodes, mut tets, mesher_used) =
            match crate::fem::build_conformal_tet4_for_multiphysics(&cp.solid, &mp, res) {
                Ok((n, t, _)) if !t.is_empty() && n.len() >= 4 => {
                    (n, t, "Gmsh-Conformal-Tet4".to_string())
                }
                _ => {
                    let (n, t) = build_structured_5tet_fallback(&cp.solid, &mp, res)?;
                    (n, t, "Structured-Voxel-5Tet".to_string())
                }
            };
        ensure_positive_tet4_jacobians(&nodes, &mut tets);

        let node_offset = next_node_id - 1;
        let elem_offset = next_elem_id - 1;
        let mut ext_faces = extract_tet4_exterior_element_faces(&nodes, &tets);
        for f in &mut ext_faces {
            f.elem_id += elem_offset;
        }

        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        for p in &nodes {
            for k in 0..3 {
                bmin[k] = bmin[k].min(p[k]);
                bmax[k] = bmax[k].max(p[k]);
            }
        }

        let (comp_id, is_fixed, material) = resolve_comp_meta(comp_idx, b_slot);

        next_node_id += nodes.len();
        next_elem_id += tets.len();

        bodies.push(MeshedAssemblyBody {
            body_index: b_slot + 1,
            comp_id,
            is_fixed,
            name: cp.name.clone(),
            material,
            node_offset,
            elem_offset,
            nodes,
            tets,
            ext_faces,
            bmin,
            bmax,
            mesher_used,
        });
    }

    // Global bounding box across all meshed bodies
    let mut g_bmin = [f64::INFINITY; 3];
    let mut g_bmax = [f64::NEG_INFINITY; 3];
    for b in &bodies {
        for k in 0..3 {
            g_bmin[k] = g_bmin[k].min(b.bmin[k]);
            g_bmax[k] = g_bmax[k].max(b.bmax[k]);
        }
    }
    let cx = 0.5 * (g_bmin[0] + g_bmax[0]);
    let cz = 0.5 * (g_bmin[2] + g_bmax[2]);

    // Primary Body 1 (Master / Chuck Body) fixity at spindle base
    let b1 = &bodies[0];
    let b1_dy = (b1.bmax[1] - b1.bmin[1]).max(1e-3);
    let b1_tol_y = (b1_dy * 0.08).max(0.5);
    let b1_r_max = b1
        .nodes
        .iter()
        .map(|p| (p[0] - cx).hypot(p[2] - cz))
        .fold(0.0_f64, f64::max)
        .max(1.0);

    let mut n_spindle_fix: Vec<usize> = b1
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(i, p)| {
            if p[1] <= b1.bmin[1] + b1_tol_y {
                Some(b1.node_offset + i + 1)
            } else {
                None
            }
        })
        .collect();
    if n_spindle_fix.is_empty() {
        let min_i = b1
            .nodes
            .iter()
            .enumerate()
            .min_by(|a, b| a.1[1].total_cmp(&b.1[1]))
            .map(|(i, _)| i)
            .unwrap_or(0);
        n_spindle_fix.push(b1.node_offset + min_i + 1);
    }
    let fixed_set: HashSet<usize> = n_spindle_fix.iter().copied().collect();

    // Identify ALL genuine multi-body contact interfaces across assembly mates + adjacent bodies
    // using strict opposing-normal & projected-overlap checks (ZERO unchecked fallback!).
    let mut contact_pairs: Vec<DetectedContactPair> = Vec::new();
    let mut n_slave_draw: Vec<usize> = Vec::new();
    let mut n_slave_guide_xz: Vec<usize> = Vec::new();
    let mut n_aux_body_fix: Vec<usize> = Vec::new();
    let mut aux_contact_guide_nodes: Vec<usize> = Vec::new();
    let mut body_bc_summary: Vec<String> = Vec::with_capacity(bodies.len());

    if bodies.len() >= 2 && cfg.include_contact_pair {
        let mut comp_id_to_body_idx: HashMap<u32, usize> = HashMap::new();
        for (bi, b) in bodies.iter().enumerate() {
            comp_id_to_body_idx.insert(b.comp_id, bi);
        }

        // Build ordered unique candidate body pairs: mate-linked pairs first, then remaining pairs
        let mut candidate_pairs: Vec<(usize, usize, bool)> = Vec::new();
        let mut seen_pair: HashSet<(usize, usize)> = HashSet::new();
        for mate in &work_asm.mates {
            if let (Some(&ia), Some(&ib)) = (
                comp_id_to_body_idx.get(&mate.comp_a),
                comp_id_to_body_idx.get(&mate.comp_b),
            ) {
                if ia != ib {
                    let (lo, hi) = if ia < ib { (ia, ib) } else { (ib, ia) };
                    if seen_pair.insert((lo, hi)) {
                        candidate_pairs.push((lo, hi, true));
                    }
                }
            }
        }
        for i in 0..bodies.len() {
            for j in (i + 1)..bodies.len() {
                if seen_pair.insert((i, j)) {
                    candidate_pairs.push((i, j, false));
                }
            }
        }

        for (i, j, from_mate) in candidate_pairs {
            match find_strict_opposing_contact_pair(&bodies[i], i, &bodies[j], j) {
                Ok(pair) => {
                    contact_pairs.push(pair);
                }
                Err(reason) => {
                    if from_mate {
                        export_warnings.push(format!(
                            "Mate-Verbindung zwischen Body {} und Body {} erzeugte keinen gültigen Kontaktpatch: {reason}",
                            bodies[i].body_index, bodies[j].body_index
                        ));
                    }
                }
            }
        }
        if contact_pairs.is_empty() {
            export_warnings.push(
                "Kein gültiges gegenüberliegendes Kontaktpaar zwischen den Baugruppenkörpern gefunden — kein ungeprüfter Fallback erzeugt.".to_string(),
            );
        }
    }

    // Collect every global node ID participating in ANY slave contact surface so SPC/guides NEVER
    // overconstrain active slave contact nodes in CalculiX.
    let mut all_slave_contact_nodes: HashSet<usize> = HashSet::new();
    let mut body1_master_contact_nodes: HashSet<usize> = HashSet::new();
    for pair in &contact_pairs {
        let sb = &bodies[pair.slave_body_idx];
        for sf in &pair.slave_faces {
            for &ni in &sf.node_indices {
                all_slave_contact_nodes.insert(sb.node_offset + ni + 1);
            }
        }
        if pair.master_body_idx == 0 {
            for mf in &pair.master_faces {
                for &ni in &mf.node_indices {
                    body1_master_contact_nodes.insert(bodies[0].node_offset + ni + 1);
                }
            }
        }
    }

    // Determine kinematic connectivity via BFS from fixed bodies through verified *CONTACT PAIR edges
    let mut grounded_or_coupled = vec![false; bodies.len()];
    let mut queue = std::collections::VecDeque::new();
    for (bi, b) in bodies.iter().enumerate() {
        if bi == 0 || b.is_fixed {
            grounded_or_coupled[bi] = true;
            queue.push_back(bi);
        }
    }
    while let Some(cur) = queue.pop_front() {
        for pair in &contact_pairs {
            let nbr = if pair.master_body_idx == cur {
                Some(pair.slave_body_idx)
            } else if pair.slave_body_idx == cur {
                Some(pair.master_body_idx)
            } else {
                None
            };
            if let Some(nb) = nbr {
                if !grounded_or_coupled[nb] {
                    grounded_or_coupled[nb] = true;
                    queue.push_back(nb);
                }
            }
        }
    }

    body_bc_summary.push(format!(
        "Body 1 ({}): Fixed (N_SPINDLE_FIX, {} Kontakte)",
        bodies[0].name,
        contact_pairs
            .iter()
            .filter(|p| p.master_body_idx == 0 || p.slave_body_idx == 0)
            .count()
    ));

    // Primary slave Body 2 draw & radial centering guide (if present and contact-coupled)
    if bodies.len() >= 2 {
        let slave = &bodies[1];
        let s_dy = (slave.bmax[1] - slave.bmin[1]).max(1e-3);
        let s_tol = (s_dy * 0.14).max(0.5);
        if slave.is_fixed {
            // Fixed secondary body: ground non-contact nodes without applying conflicting
            // draw-tube guides or SPRING1 elements.
            let tol_b = (s_dy * 0.12).max(0.5);
            let mut added = 0usize;
            for (i, p) in slave.nodes.iter().enumerate() {
                let gid = slave.node_offset + i + 1;
                if p[1] <= slave.bmin[1] + tol_b && !all_slave_contact_nodes.contains(&gid) {
                    n_aux_body_fix.push(gid);
                    added += 1;
                }
            }
            if added == 0 {
                // Bottom face is entirely in contact: ground remote top non-contact nodes instead
                for (i, p) in slave.nodes.iter().enumerate() {
                    let gid = slave.node_offset + i + 1;
                    if p[1] >= slave.bmax[1] - tol_b && !all_slave_contact_nodes.contains(&gid) {
                        n_aux_body_fix.push(gid);
                        added += 1;
                    }
                }
            }
            if added == 0 {
                if let Some(gid) = (0..slave.nodes.len())
                    .map(|i| slave.node_offset + i + 1)
                    .find(|g| !all_slave_contact_nodes.contains(g))
                {
                    n_aux_body_fix.push(gid);
                }
            }
            body_bc_summary.push(format!(
                "Body 2 ({}): Fixed (Assembly-Fixierung)",
                slave.name
            ));
        } else {
            for (i, p) in slave.nodes.iter().enumerate() {
                let gid = slave.node_offset + i + 1;
                if all_slave_contact_nodes.contains(&gid) {
                    continue;
                }
                if p[1] >= slave.bmax[1] - s_tol {
                    n_slave_draw.push(gid);
                    n_slave_guide_xz.push(gid);
                }
            }
            if n_slave_draw.is_empty() {
                if let Some(gid) = (slave.node_offset + 1..=slave.node_offset + slave.nodes.len())
                    .rev()
                    .find(|id| !all_slave_contact_nodes.contains(id))
                {
                    n_slave_draw.push(gid);
                    n_slave_guide_xz.push(gid);
                } else {
                    n_slave_draw.push(slave.node_offset + slave.nodes.len());
                }
            }
            if grounded_or_coupled[1] {
                body_bc_summary.push(format!(
                    "Body 2 ({}): ContactCoupled (DrawLoad + GuideXZ + AxialSpring)",
                    slave.name
                ));
            } else {
                let tol_b = (s_dy * 0.12).max(0.5);
                for (i, p) in slave.nodes.iter().enumerate() {
                    let gid = slave.node_offset + i + 1;
                    if p[1] <= slave.bmin[1] + tol_b && !all_slave_contact_nodes.contains(&gid) {
                        n_aux_body_fix.push(gid);
                    }
                }
                export_warnings.push(format!(
                    "Body 2 ('{}') ist über keinen gültigen Kontakt mit Body 1 verbunden — Hilfslagerung (N_AUX_BODY_FIX) gesetzt.",
                    slave.name
                ));
                body_bc_summary.push(format!(
                    "Body 2 ({}): StabilizedFallback (keine Kontaktverbindung)",
                    slave.name
                ));
            }
        }
    }

    // Additional bodies (Body 3, Body 4): distinguish Fixed, ContactCoupled (NOT grounded!), and StabilizedFallback
    for (bi, b) in bodies.iter().enumerate().skip(2) {
        let dy_b = (b.bmax[1] - b.bmin[1]).max(1e-3);
        let tol_b = (dy_b * 0.12).max(0.5);
        if b.is_fixed {
            let mut added = 0usize;
            for (i, p) in b.nodes.iter().enumerate() {
                let gid = b.node_offset + i + 1;
                if p[1] <= b.bmin[1] + tol_b && !all_slave_contact_nodes.contains(&gid) {
                    n_aux_body_fix.push(gid);
                    added += 1;
                }
            }
            if added == 0 && !b.nodes.is_empty() {
                if let Some(gid) = (0..b.nodes.len())
                    .map(|i| b.node_offset + i + 1)
                    .find(|g| !all_slave_contact_nodes.contains(g))
                {
                    n_aux_body_fix.push(gid);
                }
            }
            body_bc_summary.push(format!(
                "Body {} ({}): Fixed (Assembly-Fixierung)",
                b.body_index, b.name
            ));
        } else if grounded_or_coupled[bi] {
            // Contact-coupled body: do NOT weld it to ground! Pick whichever axial end face
            // (top vs bottom) has the MORE non-contact nodes so we always stabilize all 3 rigid-body
            // rotations + XZ centering without overlapping any slave contact node (e.g. Schutzring
            // contacts on its TOP face, so its BOTTOM face is the free remote end).
            let top_free: Vec<usize> = b
                .nodes
                .iter()
                .enumerate()
                .filter_map(|(i, p)| {
                    let gid = b.node_offset + i + 1;
                    if !all_slave_contact_nodes.contains(&gid) && p[1] >= b.bmax[1] - tol_b {
                        Some(gid)
                    } else {
                        None
                    }
                })
                .collect();
            let bot_free: Vec<usize> = b
                .nodes
                .iter()
                .enumerate()
                .filter_map(|(i, p)| {
                    let gid = b.node_offset + i + 1;
                    if !all_slave_contact_nodes.contains(&gid) && p[1] <= b.bmin[1] + tol_b {
                        Some(gid)
                    } else {
                        None
                    }
                })
                .collect();
            let chosen = if bot_free.len() > top_free.len() {
                bot_free
            } else {
                top_free
            };
            if chosen.len() >= 3 {
                aux_contact_guide_nodes.extend(chosen);
            } else {
                // Fallback: collect all non-contact nodes on this body furthest from any contact node
                let mut any_free: Vec<usize> = (0..b.nodes.len())
                    .map(|i| b.node_offset + i + 1)
                    .filter(|gid| !all_slave_contact_nodes.contains(gid))
                    .collect();
                any_free.truncate(12);
                aux_contact_guide_nodes.extend(any_free);
            }
            body_bc_summary.push(format!(
                "Body {} ({}): ContactCoupled (Kontaktkette zu gelagertem Körper, nicht am Boden fixiert)",
                b.body_index, b.name
            ));
        } else {
            let mut added = 0usize;
            for (i, p) in b.nodes.iter().enumerate() {
                let gid = b.node_offset + i + 1;
                if p[1] <= b.bmin[1] + tol_b && !all_slave_contact_nodes.contains(&gid) {
                    n_aux_body_fix.push(gid);
                    added += 1;
                }
            }
            if added == 0 && !b.nodes.is_empty() {
                if let Some(gid) = (0..b.nodes.len())
                    .map(|i| b.node_offset + i + 1)
                    .find(|g| !all_slave_contact_nodes.contains(g))
                {
                    n_aux_body_fix.push(gid);
                }
            }
            export_warnings.push(format!(
                "Body {} ('{}') besitzt keinen gültigen Kontakt zu einem gelagerten Körper — mit Hilfslagerung (N_AUX_BODY_FIX) stabilisiert.",
                b.body_index, b.name
            ));
            body_bc_summary.push(format!(
                "Body {} ({}): StabilizedFallback (keine Kontaktverbindung)",
                b.body_index, b.name
            ));
        }
    }

    // Cone/cutting load nodes on highest body (Body 2 if available, else Body 1)
    let load_body = if bodies.len() >= 2 {
        &bodies[1]
    } else {
        &bodies[0]
    };
    let lb_dy = (load_body.bmax[1] - load_body.bmin[1]).max(1e-3);
    let mut n_cone_contact: Vec<usize> = load_body
        .nodes
        .iter()
        .enumerate()
        .filter_map(|(i, p)| {
            let gid = load_body.node_offset + i + 1;
            if !fixed_set.contains(&gid) && (p[1] - load_body.bmin[1]) / lb_dy >= 0.60 {
                Some(gid)
            } else {
                None
            }
        })
        .collect();
    if n_cone_contact.is_empty() {
        let fallback = (load_body.node_offset + 1..=load_body.node_offset + load_body.nodes.len())
            .rev()
            .find(|id| !fixed_set.contains(id))
            .unwrap_or(load_body.node_offset + 1);
        n_cone_contact.push(fallback);
    }

    // Fallback draw load nodes on Body 1 if single-body assembly
    if n_slave_draw.is_empty() {
        for (i, p) in b1.nodes.iter().enumerate() {
            let gid = b1.node_offset + i + 1;
            let y_rel = (p[1] - b1.bmin[1]) / b1_dy;
            if !fixed_set.contains(&gid) && (0.25..=0.60).contains(&y_rel) {
                n_slave_draw.push(gid);
            }
        }
        if n_slave_draw.is_empty() {
            n_slave_draw.extend(n_cone_contact.iter().copied());
        }
    }

    // 1D B31 pre-tensioned flange bolts anchored to Body 1 (strictly excluding fixed & contact nodes;
    // ZERO silent default-bolt fabrication when load_case.bolts is empty!)
    let mut bolt_excluded_nodes = fixed_set.clone();
    bolt_excluded_nodes.extend(body1_master_contact_nodes.iter().copied());
    bolt_excluded_nodes.extend(all_slave_contact_nodes.iter().copied());
    let bolt_specs: Vec<BoltPreloadSpec> = if cfg.include_bolt_pretension {
        load_case.bolts.clone()
    } else {
        Vec::new()
    };
    let b1_exterior_solid_nodes: HashSet<usize> = b1
        .ext_faces
        .iter()
        .flat_map(|f| f.node_indices.iter().map(|&ni| b1.node_offset + ni + 1))
        .collect();
    let ring_start_angles_deg: Vec<f64> = bolt_specs
        .iter()
        .map(|spec| {
            let Some(fid) = spec
                .geometry_binding
                .as_ref()
                .and_then(|b| b.cad_feature_id)
            else {
                return 0.0;
            };
            for comp in &asm.components {
                if comp.suppressed || comp.id != b1.comp_id {
                    continue;
                }
                if let ComponentSource::EmbeddedPart(part) = &comp.source {
                    if let Some(feat) = part.features.iter().find(|f| f.id == fid && !f.suppressed)
                    {
                        if let FeatureKind::CircularHolePattern {
                            start_angle_deg, ..
                        } = feat.kind
                        {
                            return start_angle_deg + comp.rotation_deg[1];
                        }
                    }
                }
            }
            0.0
        })
        .collect();
    let b31_build = build_b31_pretension_bolts(
        &bolt_specs,
        &b1.nodes,
        b1.node_offset,
        &bolt_excluded_nodes,
        &b1_exterior_solid_nodes,
        &ring_start_angles_deg,
        cx,
        cz,
        b1.bmin[1],
        b1.bmax[1],
        b1_dy,
        b1_r_max,
        &mut next_node_id,
        &mut next_elem_id,
    );
    let bolts = b31_build.bolts;

    let total_solid_nodes: usize = bodies.iter().map(|b| b.nodes.len()).sum();
    let total_solid_tets: usize = bodies.iter().map(|b| b.tets.len()).sum();
    let has_contact = !contact_pairs.is_empty();
    let total_slave_faces: usize = contact_pairs.iter().map(|p| p.slave_faces.len()).sum();
    let total_master_faces: usize = contact_pairs.iter().map(|p| p.master_faces.len()).sum();

    let mut inp = String::with_capacity(total_solid_nodes * 48 + total_solid_tets * 40 + 8192);
    let _ = writeln!(inp, "*HEADING");
    let _ = writeln!(
        inp,
        "Hainbuch CAD v{} Multi-Body CalculiX Assembly Deck - {} (Units: mm, N, MPa, tonne, s)",
        env!("CARGO_PKG_VERSION"),
        asm.name
    );
    let _ = writeln!(
        inp,
        "** Bodies: {} | Solid Nodes: {} | C3D4 Elements: {} | B31 Bolts: {} | Contact Pairs: {} (Faces {}/{})",
        bodies.len(),
        total_solid_nodes,
        total_solid_tets,
        bolts.len(),
        contact_pairs.len(),
        total_slave_faces,
        total_master_faces
    );
    for bc_line in &body_bc_summary {
        let _ = writeln!(inp, "** BC: {bc_line}");
    }
    for w in &export_warnings {
        let _ = writeln!(inp, "** WARNING: {w}");
    }
    for pa in &b31_build.placement_audits {
        let _ = writeln!(
            inp,
            "** B31_PLACEMENT: ring #{} ('{}') kind={:?} req_r={:.3}mm mean_r={:.3}mm max_dr={:.4}mm (lever_arm_bound={:.3}% <= {:.2}%) max_dy={:.4}mm cad_hole_rim_verified={}",
            pa.ring_index,
            pa.ring_name,
            pa.placement_kind,
            pa.requested_radius_mm,
            pa.mean_actual_radius_mm,
            pa.max_radial_snap_error_mm,
            pa.relative_bending_lever_arm_bound * 100.0,
            pa.max_release_lever_arm_bound * 100.0,
            pa.max_axial_snap_error_mm,
            pa.cad_hole_rim_verified
        );
    }
    for d in &b31_build.discrepancies {
        let _ = writeln!(inp, "** LOAD_CONTRACT: {}", d.message);
    }

    // Emit strictly disjoint nodes & elements per body
    for b in &bodies {
        let _ = writeln!(
            inp,
            "** Body {}: {} (Nodes {}..{}, Elems {}..{})",
            b.body_index,
            b.name,
            b.node_offset + 1,
            b.node_offset + b.nodes.len(),
            b.elem_offset + 1,
            b.elem_offset + b.tets.len()
        );
        let _ = writeln!(inp, "*NODE, NSET=N_BODY_{}", b.body_index);
        for (i, p) in b.nodes.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {:.6}, {:.6}, {:.6}",
                b.node_offset + i + 1,
                p[0],
                p[1],
                p[2]
            );
        }
        let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=E_BODY_{}", b.body_index);
        for (ei, tet) in b.tets.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {}, {}, {}, {}",
                b.elem_offset + ei + 1,
                b.node_offset + tet[0] + 1,
                b.node_offset + tet[1] + 1,
                b.node_offset + tet[2] + 1,
                b.node_offset + tet[3] + 1
            );
        }
    }

    // Combined solid NSET=N_SOLIDS & ELSET=EALL
    let _ = writeln!(inp, "*NSET, NSET=N_SOLIDS");
    for (i, b) in bodies.iter().enumerate() {
        if i > 0 {
            inp.push_str(", ");
        }
        let _ = write!(inp, "N_BODY_{}", b.body_index);
    }
    inp.push('\n');

    let _ = writeln!(inp, "*ELSET, ELSET=EALL");
    for (i, b) in bodies.iter().enumerate() {
        if i > 0 {
            inp.push_str(", ");
        }
        let _ = write!(inp, "E_BODY_{}", b.body_index);
    }
    inp.push('\n');

    // Materials + Solid sections per body
    for b in &bodies {
        let mat_name = format!("MAT_BODY_{}", b.body_index);
        let e_mpa = b.material.youngs_modulus_mpa();
        let nu = b.material.poissons_ratio();
        let rho = b.material.density_g_cm3() * 1e-9;
        let _ = writeln!(inp, "*MATERIAL, NAME={mat_name}");
        let _ = writeln!(inp, "*ELASTIC");
        let _ = writeln!(inp, "{e_mpa:.3}, {nu:.4}");
        let _ = writeln!(inp, "*DENSITY");
        let _ = writeln!(inp, "{rho:.6e}");
        let _ = writeln!(
            inp,
            "*SOLID SECTION, ELSET=E_BODY_{}, MATERIAL={mat_name}",
            b.body_index
        );
    }

    // Canonical deterministic ordering for all node sets before writing *NSET / SPRING1 cards
    n_spindle_fix.sort_unstable();
    n_spindle_fix.dedup();
    n_cone_contact.sort_unstable();
    n_cone_contact.dedup();
    n_slave_draw.sort_unstable();
    n_slave_draw.dedup();
    n_slave_guide_xz.sort_unstable();
    n_slave_guide_xz.dedup();
    aux_contact_guide_nodes.sort_unstable();
    aux_contact_guide_nodes.dedup();
    n_aux_body_fix.sort_unstable();
    n_aux_body_fix.dedup();

    // Node sets
    write_ccx_nset(&mut inp, "N_SPINDLE_FIX", &n_spindle_fix);
    write_ccx_nset(&mut inp, "N_CONE_CONTACT", &n_cone_contact);
    write_ccx_nset(&mut inp, "N_DRAW_LOAD", &n_slave_draw);
    if !n_slave_guide_xz.is_empty() {
        write_ccx_nset(&mut inp, "N_SLAVE_GUIDE", &n_slave_guide_xz);
    }
    if !aux_contact_guide_nodes.is_empty() {
        write_ccx_nset(&mut inp, "N_AUX_CONTACT_GUIDE", &aux_contact_guide_nodes);
    }
    if !n_aux_body_fix.is_empty() {
        write_ccx_nset(&mut inp, "N_AUX_BODY_FIX", &n_aux_body_fix);
    }

    // Genuine Multi-Body Surface-to-Surface Contact Pairs with strict opposing-normal TYPE=ELEMENT surfaces
    if has_contact {
        let _ = writeln!(inp, "*SURFACE INTERACTION, NAME=INT_CONE_CONTACT");
        let _ = writeln!(inp, "*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR");
        let _ = writeln!(inp, "1.0E4");
        let _ = writeln!(inp, "*FRICTION");
        let _ = writeln!(
            inp,
            "{:.4}, 1.0E4",
            load_case.cone_friction_mu.clamp(0.0, 0.6)
        );
        if contact_pairs.len() > 1 {
            let _ = writeln!(inp, "*SURFACE INTERACTION, NAME=INT_AUX_CONTACT");
            let _ = writeln!(inp, "*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR");
            let _ = writeln!(inp, "2.0E3");
            let _ = writeln!(inp, "*FRICTION");
            let _ = writeln!(
                inp,
                "{:.4}, 2.0E3",
                load_case.cone_friction_mu.clamp(0.0, 0.6)
            );
        }
        for (p_idx, pair) in contact_pairs.iter().enumerate() {
            let (m_name, s_name, interaction) = if p_idx == 0 {
                (
                    "SURF_MASTER_1".to_string(),
                    "SURF_SLAVE_2".to_string(),
                    "INT_CONE_CONTACT",
                )
            } else {
                (
                    format!("SURF_MASTER_P{}", p_idx + 1),
                    format!("SURF_SLAVE_P{}", p_idx + 1),
                    "INT_AUX_CONTACT",
                )
            };
            let _ = writeln!(
                inp,
                "** Contact Pair #{}: Body {} ('{}') <-> Body {} ('{}'), min_gap={:.3} mm, overlap_2d={:.1} mm^2",
                p_idx + 1,
                bodies[pair.master_body_idx].body_index,
                bodies[pair.master_body_idx].name,
                bodies[pair.slave_body_idx].body_index,
                bodies[pair.slave_body_idx].name,
                pair.min_gap_mm,
                pair.overlap_area_mm2
            );
            let _ = writeln!(inp, "*SURFACE, TYPE=ELEMENT, NAME={m_name}");
            for f in &pair.master_faces {
                let _ = writeln!(inp, "{}, {}", f.elem_id, f.face_label);
            }
            let _ = writeln!(inp, "*SURFACE, TYPE=ELEMENT, NAME={s_name}");
            for f in &pair.slave_faces {
                let _ = writeln!(inp, "{}, {}", f.elem_id, f.face_label);
            }
            let _ = writeln!(
                inp,
                "*CONTACT PAIR, INTERACTION={interaction}, TYPE=SURFACE TO SURFACE, ADJUST={:.3}",
                pair.adjust_mm
            );
            let _ = writeln!(inp, "{s_name}, {m_name}");
        }
    }

    // Realistic axial draw-tube stiffness springs (`SPRING1` in DOF 2, ~25 kN/mm steel draw tube)
    // on slave guide nodes so Body 2 closes initial assembly clearance smoothly without overshoot.
    if has_contact && !n_slave_guide_xz.is_empty() {
        let k_per_node = (25_000.0 / (n_slave_guide_xz.len() as f64)).clamp(100.0, 5_000.0);
        let _ = writeln!(inp, "** Axial draw-tube stabilization springs (DOF 2)");
        let _ = writeln!(inp, "*ELEMENT, TYPE=SPRING1, ELSET=E_SLAVE_STAB");
        for &nid in &n_slave_guide_xz {
            let eid = next_elem_id;
            next_elem_id += 1;
            let _ = writeln!(inp, "{eid}, {nid}");
        }
        let _ = writeln!(inp, "*SPRING, ELSET=E_SLAVE_STAB");
        let _ = writeln!(inp, "2");
        let _ = writeln!(inp, "{k_per_node:.4}");
    }
    if has_contact && !aux_contact_guide_nodes.is_empty() {
        let k_aux = (25_000.0 / (aux_contact_guide_nodes.len() as f64)).clamp(100.0, 5_000.0);
        let _ = writeln!(
            inp,
            "** Axial contact-stabilization springs for contact-coupled auxiliary bodies (DOF 2)"
        );
        let _ = writeln!(inp, "*ELEMENT, TYPE=SPRING1, ELSET=E_AUX_CONTACT_STAB");
        for &nid in &aux_contact_guide_nodes {
            let eid = next_elem_id;
            next_elem_id += 1;
            let _ = writeln!(inp, "{eid}, {nid}");
        }
        let _ = writeln!(inp, "*SPRING, ELSET=E_AUX_CONTACT_STAB");
        let _ = writeln!(inp, "2");
        let _ = writeln!(inp, "{k_aux:.4}");
    }

    // 1D B31 Pre-Tensioned Flange Bolts
    write_b31_bolts_section(&mut inp, &bolts, "MAT_BODY_1");

    // Boundary conditions
    let _ = writeln!(inp, "*BOUNDARY");
    let _ = writeln!(inp, "N_SPINDLE_FIX, 1, 3, 0.0");
    if !bolts.is_empty() {
        let _ = writeln!(inp, "N_BOLT_BASE, 1, 6, 0.0");
    }
    if !n_slave_guide_xz.is_empty() {
        let _ = writeln!(inp, "N_SLAVE_GUIDE, 1, 1, 0.0");
        let _ = writeln!(inp, "N_SLAVE_GUIDE, 3, 3, 0.0");
    }
    if !aux_contact_guide_nodes.is_empty() {
        let _ = writeln!(inp, "N_AUX_CONTACT_GUIDE, 1, 1, 0.0");
        let _ = writeln!(inp, "N_AUX_CONTACT_GUIDE, 3, 3, 0.0");
    }
    if !n_aux_body_fix.is_empty() {
        let _ = writeln!(inp, "N_AUX_BODY_FIX, 1, 3, 0.0");
    }

    // Step 1: Bolt Pre-Tension + Axial Draw Force closing cone contact
    let _ = writeln!(inp, "*STEP, NLGEOM");
    let _ = writeln!(inp, "*STATIC");
    let _ = writeln!(inp, "0.1, 1.0, 1.0E-5, 0.25");
    let _ = writeln!(inp, "*CLOAD");
    for b in &bolts {
        let _ = writeln!(inp, "{}, 1, {:.3}", b.ctrl_node_id, b.preload_n);
    }
    let f_draw_per_node = -load_case.axial_draw_force_n / (n_slave_draw.len().max(1) as f64);
    for &nid in &n_slave_draw {
        let _ = writeln!(inp, "{nid}, 2, {f_draw_per_node:.4}");
    }
    let _ = writeln!(inp, "*NODE FILE, NSET=N_SOLIDS");
    let _ = writeln!(inp, "U");
    let _ = writeln!(inp, "*EL FILE");
    let _ = writeln!(inp, "S, E");
    if has_contact {
        let _ = writeln!(inp, "*CONTACT FILE");
        let _ = writeln!(inp, "CDIS, CSTR");
    }
    let _ = writeln!(inp, "*NODE PRINT, NSET=N_CONE_CONTACT");
    let _ = writeln!(inp, "U");
    let _ = writeln!(inp, "*END STEP");

    // Step 2: Lock Bolt Pre-Tension + Centrifugal Speed + Superimposed Draw & Cutting Loads
    let _ = writeln!(inp, "*STEP, NLGEOM");
    let _ = writeln!(inp, "*STATIC");
    let _ = writeln!(inp, "0.25, 1.0, 1.0E-5, 0.5");
    if !bolts.is_empty() {
        let _ = writeln!(inp, "*BOUNDARY, FIXED");
        let _ = writeln!(inp, "N_PRETENSION_CTRL, 1, 1");
    }
    if cfg.include_centrifugal && load_case.spindle_rpm > 0.0 {
        let omega = 2.0 * PI * load_case.spindle_rpm / 60.0;
        let omega_sq = omega * omega;
        let _ = writeln!(inp, "*DLOAD");
        let _ = writeln!(
            inp,
            "EALL, CENTRIF, {omega_sq:.4}, {cx:.4}, {bmin_y:.4}, {cz:.4}, 0.0, 1.0, 0.0",
            bmin_y = g_bmin[1]
        );
    }
    // Superimpose Step 1 axial draw load + Step 2 radial/axial cutting loads explicitly under OP=NEW
    // so Step 2 never wipes out the 40 kN clamping draw force. Apply radial cutting load only to
    // non-guide nodes when available so N_SLAVE_GUIDE (DOF 1 fixed) does not absorb the cutting force.
    let guide_set: HashSet<usize> = n_slave_guide_xz.iter().copied().collect();
    let rad_load_nodes: Vec<usize> = {
        let free: Vec<usize> = n_cone_contact
            .iter()
            .copied()
            .filter(|nid| !guide_set.contains(nid))
            .collect();
        if free.is_empty() {
            n_cone_contact.clone()
        } else {
            free
        }
    };
    let mut step2_cloads: std::collections::BTreeMap<(usize, u8), f64> =
        std::collections::BTreeMap::new();
    for &nid in &n_slave_draw {
        *step2_cloads.entry((nid, 2)).or_insert(0.0) += f_draw_per_node;
    }
    let f_rad_node = load_case.radial_cutting_force_n / (rad_load_nodes.len().max(1) as f64);
    for &nid in &rad_load_nodes {
        *step2_cloads.entry((nid, 1)).or_insert(0.0) += f_rad_node;
    }
    let f_ax_cut_node = -load_case.axial_cutting_force_n / (n_cone_contact.len().max(1) as f64);
    if f_ax_cut_node.abs() > 1e-6 {
        for &nid in &n_cone_contact {
            *step2_cloads.entry((nid, 2)).or_insert(0.0) += f_ax_cut_node;
        }
    }
    let _ = writeln!(inp, "*CLOAD, OP=NEW");
    for ((nid, dof), val) in step2_cloads {
        if val.abs() > 1e-9 {
            let _ = writeln!(inp, "{nid}, {dof}, {val:.4}");
        }
    }
    let _ = writeln!(inp, "*NODE FILE, NSET=N_SOLIDS");
    let _ = writeln!(inp, "U");
    let _ = writeln!(inp, "*EL FILE");
    let _ = writeln!(inp, "S, E");
    if has_contact {
        let _ = writeln!(inp, "*CONTACT FILE");
        let _ = writeln!(inp, "CDIS, CSTR");
    }
    let _ = writeln!(inp, "*NODE PRINT, NSET=N_CONE_CONTACT");
    let _ = writeln!(inp, "U");
    let _ = writeln!(inp, "*END STEP");

    if let Some(parent) = out_path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)?;
        }
    }
    std::fs::write(out_path, inp.as_bytes())?;

    let mesher_summary = bodies
        .iter()
        .map(|b| format!("B{}:{}", b.body_index, b.mesher_used))
        .collect::<Vec<_>>()
        .join("+");

    let total_overlap_area_mm2: f64 = contact_pairs.iter().map(|p| p.overlap_area_mm2).sum();

    // Independently parse the ACTUALLY GENERATED assembly .inp deck & assemble shared LoadContractAudit
    let parsed_b31 = parse_generated_ccx_b31_deck(&inp);
    let audit_1d = audit_1d_load_contract(load_case);
    let mut load_contract = LoadContractAudit {
        status: LoadContractStatus::ExactMatch,
        scope: Some(LoadContractScope::CalculixB31Deck),
        unit_system: audit_1d.unit_system.clone(),
        release_grade_ready: false,
        exact_load_spec_match: false,
        placement_match: PlacementMatchKind::UnverifiedOrOutOfTolerance,
        requested_rings: audit_1d.requested_rings.clone(),
        effective_rings: b31_build.effective_rings,
        placement_audits: b31_build.placement_audits,
        discrepancies: audit_1d.discrepancies.clone(),
        proxy_caveats: b31_build.proxy_caveats,
    };
    if !omitted_components.is_empty() {
        load_contract.discrepancies.push(LoadContractDiscrepancy {
            code: LOAD_CONTRACT_PROXY_GEOMETRY_CODE.into(),
            scope: LoadContractScope::CalculixB31Deck,
            ring_index: None,
            field: "assembly_bodies".into(),
            requested: format!("{} components", bodies.len() + omitted_components.len()),
            effective: format!(
                "{} meshed bodies ({} omitted)",
                bodies.len(),
                omitted_components.len()
            ),
            blocks_release: true,
            unsupported: false,
            message: format!(
                "{LOAD_CONTRACT_PROXY_GEOMETRY_CODE}: Assembly CalculiX export omitted {} component(s): {}",
                omitted_components.len(),
                omitted_components.join(", ")
            ),
        });
    }
    if cfg.include_bolt_pretension {
        for d in b31_build.discrepancies {
            if !load_contract
                .discrepancies
                .iter()
                .any(|ex| ex.message == d.message)
            {
                load_contract.discrepancies.push(d);
            }
        }
        for d in verify_parsed_ccx_b31_deck_against_load_case(&parsed_b31, load_case) {
            if !load_contract
                .discrepancies
                .iter()
                .any(|ex| ex.message == d.message)
            {
                load_contract.discrepancies.push(d);
            }
        }
        for d in audit_cross_solver_load_contract(&audit_1d, &load_contract) {
            if !load_contract
                .discrepancies
                .iter()
                .any(|ex| ex.message == d.message)
            {
                load_contract.discrepancies.push(d);
            }
        }
    }
    load_contract.finalize_status();

    if cfg.include_bolt_pretension {
        for msg in load_contract.blocking_messages() {
            if !export_warnings.contains(&msg) {
                export_warnings.push(msg);
            }
        }
    }

    Ok(CalculixExportReport {
        output_path: out_path.to_string_lossy().to_string(),
        node_count: next_node_id - 1,
        element_count: next_elem_id - 1,
        bolt_pretension_sections: bolts.len(),
        defeature_report: None,
        mesher_used: mesher_summary,
        file_size_bytes: inp.len(),
        omitted_components,
        export_warnings,
        contact_pairs_count: contact_pairs.len(),
        contact_overlap_area_mm2: total_overlap_area_mm2,
        body_bc_summary,
        load_contract,
        parsed_b31_deck: Some(parsed_b31),
    })
}

fn ccx_element_node_count(elem_type: &str) -> Option<usize> {
    match elem_type {
        "C3D4" => Some(4),
        "C3D10" => Some(10),
        "C3D6" => Some(6),
        "C3D15" => Some(15),
        "C3D8" | "C3D8R" | "C3D8I" => Some(8),
        "C3D20" | "C3D20R" => Some(20),
        "B31" | "T3D2" => Some(2),
        "B32" | "T3D3" => Some(3),
        "SPRING1" => Some(1),
        _ => None,
    }
}

fn ccx_surface_face_valid_for_element(elem_type: &str, face_label: &str) -> bool {
    match elem_type {
        "C3D4" | "C3D10" => matches!(face_label, "S1" | "S2" | "S3" | "S4"),
        "C3D6" | "C3D15" => matches!(face_label, "S1" | "S2" | "S3" | "S4" | "S5"),
        "C3D8" | "C3D8R" | "C3D8I" | "C3D20" | "C3D20R" => {
            matches!(face_label, "S1" | "S2" | "S3" | "S4" | "S5" | "S6")
        }
        _ => false,
    }
}

/// Strictly validates a CalculiX `.inp` input deck against real `ccx` solver rules:
/// - non-zero nodes and elements with valid connectivity
/// - no `TYPE=NODE` contact master or `SURFACE TO SURFACE` contact surfaces
/// - no `TYPE=NODE` in `*PRE-TENSION SECTION`, and pretension control nodes are free of elements
/// - every `*FRICTION` card supplies 2 finite numeric arguments (`mu, stick_slope`)
/// - valid `*SURFACE, TYPE=ELEMENT` (`S1..S4`) element references and disjoint contact bodies
/// - balanced `*STEP` / `*END STEP` blocks and valid set/material references.
///
/// Returns an empty `Vec` when the deck passes all checks.
pub fn validate_calculix_inp(deck: &str) -> Vec<String> {
    #[derive(Debug, Clone, PartialEq, Eq)]
    enum ActiveCard {
        None,
        Node {
            nset: Option<String>,
        },
        Element {
            elem_type: String,
            elset: Option<String>,
        },
        Nset(String),
        Elset(String),
        Surface {
            name: String,
            is_node: bool,
        },
        Friction,
        ContactPair {
            interaction: String,
            is_s2s: bool,
        },
        PreTension {
            line_no: usize,
        },
        Boundary,
        Equation {
            expected_terms: usize,
            collected: usize,
        },
        Cload,
        Dsload,
        Other,
    }

    let mut errors: Vec<String> = Vec::new();
    let mut nodes: HashSet<usize> = HashSet::new();
    let mut elem_nodes: HashSet<usize> = HashSet::new();
    let mut elements: HashMap<usize, String> = HashMap::new();
    let mut nsets: HashMap<String, HashSet<usize>> = HashMap::new();
    let mut elsets: HashMap<String, HashSet<usize>> = HashMap::new();
    let mut materials: HashSet<String> = HashSet::new();
    let mut interactions: HashSet<String> = HashSet::new();
    let mut surfaces: HashMap<String, (bool, HashSet<usize>)> = HashMap::new();
    let mut solid_beam_refs: Vec<(usize, String, String)> = Vec::new();
    let mut contact_pairs: Vec<(usize, String, String, String, bool)> = Vec::new();
    let mut pretension_checks: Vec<(usize, Option<String>, Option<usize>, usize)> = Vec::new();
    let mut boundary_entries: Vec<(usize, String, usize)> = Vec::new();
    let mut equation_dep_dofs: Vec<(usize, usize, usize)> = Vec::new();
    let mut cload_targets: Vec<(usize, String)> = Vec::new();

    let mut active = ActiveCard::None;
    let mut step_depth = 0usize;
    let mut total_steps = 0usize;
    let mut friction_lines_seen = 0usize;
    let mut in_friction = false;
    let mut has_boundary = false;

    let parse_kv = |header: &str, key: &str| -> Option<String> {
        let key_u = key.to_ascii_uppercase();
        for part in header.split(',').skip(1) {
            if let Some((k, v)) = part.split_once('=') {
                if k.trim().eq_ignore_ascii_case(&key_u) {
                    return Some(v.trim().to_ascii_uppercase());
                }
            }
        }
        None
    };

    for (idx, raw_line) in deck.lines().enumerate() {
        let line_no = idx + 1;
        let trimmed = raw_line.trim();
        if trimmed.is_empty() || trimmed.starts_with("**") {
            continue;
        }

        if trimmed.starts_with('*') {
            if in_friction && friction_lines_seen == 0 {
                errors.push(format!(
                    "Line {line_no}: *FRICTION card had no data line before next keyword"
                ));
            }
            in_friction = false;
            friction_lines_seen = 0;

            let upper = trimmed.to_ascii_uppercase();
            let kw = upper.split(',').next().unwrap_or("").trim();

            match kw {
                "*NODE" => {
                    let nset = parse_kv(trimmed, "NSET");
                    if let Some(ref ns) = nset {
                        nsets.entry(ns.clone()).or_default();
                    }
                    active = ActiveCard::Node { nset };
                }
                "*ELEMENT" => {
                    let elem_type = parse_kv(trimmed, "TYPE").unwrap_or_default();
                    let elset = parse_kv(trimmed, "ELSET");
                    if let Some(ref es) = elset {
                        elsets.entry(es.clone()).or_default();
                    }
                    if elem_type.is_empty() {
                        errors.push(format!("Line {line_no}: *ELEMENT missing TYPE="));
                    }
                    active = ActiveCard::Element { elem_type, elset };
                }
                "*NSET" => {
                    let name = parse_kv(trimmed, "NSET").unwrap_or_default();
                    if name.is_empty() {
                        errors.push(format!("Line {line_no}: *NSET missing NSET="));
                    } else {
                        nsets.entry(name.clone()).or_default();
                    }
                    active = ActiveCard::Nset(name);
                }
                "*ELSET" => {
                    let name = parse_kv(trimmed, "ELSET").unwrap_or_default();
                    if name.is_empty() {
                        errors.push(format!("Line {line_no}: *ELSET missing ELSET="));
                    } else {
                        elsets.entry(name.clone()).or_default();
                    }
                    active = ActiveCard::Elset(name);
                }
                "*MATERIAL" => {
                    if let Some(name) = parse_kv(trimmed, "NAME") {
                        materials.insert(name);
                    } else {
                        errors.push(format!("Line {line_no}: *MATERIAL missing NAME="));
                    }
                    active = ActiveCard::Other;
                }
                "*SOLID SECTION" | "*BEAM SECTION" => {
                    let es = parse_kv(trimmed, "ELSET").unwrap_or_default();
                    let mat = parse_kv(trimmed, "MATERIAL").unwrap_or_default();
                    if es.is_empty() || mat.is_empty() {
                        errors.push(format!(
                            "Line {line_no}: {kw} requires both ELSET= and MATERIAL="
                        ));
                    } else {
                        solid_beam_refs.push((line_no, es, mat));
                    }
                    active = ActiveCard::Other;
                }
                "*SURFACE" => {
                    let name = parse_kv(trimmed, "NAME").unwrap_or_default();
                    let stype = parse_kv(trimmed, "TYPE").unwrap_or_else(|| "ELEMENT".into());
                    let is_node = stype == "NODE";
                    if name.is_empty() {
                        errors.push(format!("Line {line_no}: *SURFACE missing NAME="));
                    } else {
                        surfaces
                            .entry(name.clone())
                            .or_insert((is_node, HashSet::new()));
                    }
                    active = ActiveCard::Surface { name, is_node };
                }
                "*SURFACE INTERACTION" => {
                    if let Some(name) = parse_kv(trimmed, "NAME") {
                        interactions.insert(name);
                    } else {
                        errors.push(format!(
                            "Line {line_no}: *SURFACE INTERACTION missing NAME="
                        ));
                    }
                    active = ActiveCard::Other;
                }
                "*FRICTION" => {
                    in_friction = true;
                    friction_lines_seen = 0;
                    active = ActiveCard::Friction;
                }
                "*CONTACT PAIR" => {
                    let interaction = parse_kv(trimmed, "INTERACTION").unwrap_or_default();
                    let ctype = parse_kv(trimmed, "TYPE").unwrap_or_default();
                    let is_s2s = ctype.contains("SURFACE TO SURFACE");
                    if interaction.is_empty() {
                        errors.push(format!(
                            "Line {line_no}: *CONTACT PAIR missing INTERACTION="
                        ));
                    }
                    active = ActiveCard::ContactPair {
                        interaction,
                        is_s2s,
                    };
                }
                "*PRE-TENSION SECTION" => {
                    let surf = parse_kv(trimmed, "SURFACE");
                    let elem = parse_kv(trimmed, "ELEMENT").and_then(|s| s.parse::<usize>().ok());
                    let ctrl = parse_kv(trimmed, "NODE").and_then(|s| s.parse::<usize>().ok());
                    match ctrl {
                        Some(cid) => {
                            if surf.is_none() && elem.is_none() {
                                errors.push(format!(
                                    "Line {line_no}: *PRE-TENSION SECTION requires ELEMENT= or SURFACE="
                                ));
                            } else {
                                pretension_checks.push((line_no, surf, elem, cid));
                            }
                        }
                        None => errors.push(format!(
                            "Line {line_no}: *PRE-TENSION SECTION missing valid NODE="
                        )),
                    }
                    active = ActiveCard::PreTension { line_no };
                }
                "*BOUNDARY" => {
                    has_boundary = true;
                    active = ActiveCard::Boundary;
                }
                "*EQUATION" => {
                    active = ActiveCard::Equation {
                        expected_terms: 0,
                        collected: 0,
                    };
                }
                "*CLOAD" => {
                    active = ActiveCard::Cload;
                }
                "*DSLOAD" => {
                    active = ActiveCard::Dsload;
                }
                "*STEP" => {
                    if step_depth > 0 {
                        errors.push(format!("Line {line_no}: nested *STEP without *END STEP"));
                    }
                    step_depth += 1;
                    total_steps += 1;
                    active = ActiveCard::Other;
                }
                "*END STEP" => {
                    if step_depth == 0 {
                        errors.push(format!("Line {line_no}: *END STEP without matching *STEP"));
                    } else {
                        step_depth -= 1;
                    }
                    active = ActiveCard::Other;
                }
                _ => {
                    active = ActiveCard::Other;
                }
            }
            continue;
        }

        // Data line processing
        match &mut active {
            ActiveCard::Node { nset } => {
                let parts: Vec<&str> = trimmed.split(',').map(str::trim).collect();
                if parts.len() < 4 {
                    errors.push(format!("Line {line_no}: malformed *NODE line '{trimmed}'"));
                } else if let Ok(nid) = parts[0].parse::<usize>() {
                    if nid == 0 || !nodes.insert(nid) {
                        errors.push(format!(
                            "Line {line_no}: invalid or duplicate node ID {nid}"
                        ));
                    } else if let Some(ref ns) = nset {
                        nsets.entry(ns.clone()).or_default().insert(nid);
                    }
                    for coord in &parts[1..4] {
                        if coord.parse::<f64>().map_or(true, |v| !v.is_finite()) {
                            errors.push(format!(
                                "Line {line_no}: non-finite node coordinate '{coord}'"
                            ));
                        }
                    }
                } else {
                    errors.push(format!("Line {line_no}: invalid node ID '{}'", parts[0]));
                }
            }
            ActiveCard::Element { elem_type, elset } => {
                let parts: Vec<&str> = trimmed
                    .split(',')
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .collect();
                let Some(expected_nodes) = ccx_element_node_count(elem_type.as_str()) else {
                    errors.push(format!(
                        "Line {line_no}: unsupported or unknown *ELEMENT TYPE='{elem_type}'"
                    ));
                    continue;
                };
                if parts.len() < 1 + expected_nodes {
                    errors.push(format!(
                        "Line {line_no}: *ELEMENT {elem_type} expects {expected_nodes} nodes"
                    ));
                } else if let Ok(eid) = parts[0].parse::<usize>() {
                    if eid == 0 || elements.insert(eid, elem_type.clone()).is_some() {
                        errors.push(format!(
                            "Line {line_no}: invalid or duplicate element ID {eid}"
                        ));
                    }
                    if let Some(ref es) = elset {
                        elsets.entry(es.clone()).or_default().insert(eid);
                    }
                    let mut seen_local: HashSet<usize> = HashSet::new();
                    for nstr in &parts[1..=expected_nodes] {
                        match nstr.parse::<usize>() {
                            Ok(nid) if nodes.contains(&nid) => {
                                if !seen_local.insert(nid) {
                                    errors.push(format!(
                                        "Line {line_no}: element {eid} repeats node {nid}"
                                    ));
                                }
                                elem_nodes.insert(nid);
                            }
                            _ => errors.push(format!(
                                "Line {line_no}: element {eid} references undefined node '{nstr}'"
                            )),
                        }
                    }
                } else {
                    errors.push(format!("Line {line_no}: invalid element ID '{}'", parts[0]));
                }
            }
            ActiveCard::Nset(name) => {
                let mut collected = Vec::new();
                for tok in trimmed.split(',').map(str::trim).filter(|s| !s.is_empty()) {
                    if let Ok(nid) = tok.parse::<usize>() {
                        if !nodes.contains(&nid) {
                            errors.push(format!(
                                "Line {line_no}: *NSET '{name}' references undefined node {nid}"
                            ));
                        } else {
                            collected.push(nid);
                        }
                    } else {
                        let ref_u = tok.to_ascii_uppercase();
                        if let Some(sub) = nsets.get(&ref_u) {
                            collected.extend(sub.iter().copied());
                        } else {
                            errors.push(format!(
                                "Line {line_no}: *NSET '{name}' references undefined member '{tok}'"
                            ));
                        }
                    }
                }
                if !name.is_empty() {
                    nsets.entry(name.clone()).or_default().extend(collected);
                }
            }
            ActiveCard::Elset(name) => {
                let mut collected = Vec::new();
                for tok in trimmed.split(',').map(str::trim).filter(|s| !s.is_empty()) {
                    if let Ok(eid) = tok.parse::<usize>() {
                        if !elements.contains_key(&eid) {
                            errors.push(format!(
                                "Line {line_no}: *ELSET '{name}' references undefined element {eid}"
                            ));
                        } else {
                            collected.push(eid);
                        }
                    } else {
                        let ref_u = tok.to_ascii_uppercase();
                        if let Some(sub) = elsets.get(&ref_u) {
                            collected.extend(sub.iter().copied());
                        } else {
                            errors.push(format!(
                                "Line {line_no}: *ELSET '{name}' references undefined elset '{tok}'"
                            ));
                        }
                    }
                }
                elsets.entry(name.clone()).or_default().extend(collected);
            }
            ActiveCard::Surface { name, is_node } => {
                if !*is_node {
                    let parts: Vec<&str> = trimmed.split(',').map(str::trim).collect();
                    if parts.len() != 2 {
                        errors.push(format!(
                            "Line {line_no}: *SURFACE, TYPE=ELEMENT '{name}' expects '<elem_id>, <S1..Sn>'"
                        ));
                    } else {
                        let eid_ok = parts[0].parse::<usize>().ok();
                        let flabel = parts[1].to_ascii_uppercase();
                        match eid_ok.and_then(|eid| elements.get(&eid).map(|et| (eid, et))) {
                            Some((eid, etype))
                                if ccx_surface_face_valid_for_element(etype, &flabel) =>
                            {
                                if let Some(entry) = surfaces.get_mut(name) {
                                    entry.1.insert(eid);
                                }
                            }
                            Some((eid, etype)) => errors.push(format!(
                                "Line {line_no}: invalid face label '{flabel}' for {etype} element {eid} in surface '{name}'"
                            )),
                            None => errors.push(format!(
                                "Line {line_no}: invalid or undefined element surface face '{trimmed}' in '{name}'"
                            )),
                        }
                    }
                }
            }
            ActiveCard::Friction => {
                friction_lines_seen += 1;
                let vals: Vec<Result<f64, _>> = trimmed
                    .split(',')
                    .map(|s| s.trim().parse::<f64>())
                    .collect();
                if vals.len() < 2 {
                    errors.push(format!(
                        "Line {line_no}: *FRICTION must supply 2 values (mu, stick_slope), found '{trimmed}'"
                    ));
                } else {
                    match (vals[0].as_ref(), vals[1].as_ref()) {
                        (Ok(&mu), Ok(&lam))
                            if mu.is_finite() && mu >= 0.0 && lam.is_finite() && lam > 0.0 => {}
                        _ => errors.push(format!(
                            "Line {line_no}: *FRICTION values invalid in '{trimmed}'"
                        )),
                    }
                }
            }
            ActiveCard::ContactPair {
                interaction,
                is_s2s,
            } => {
                let parts: Vec<&str> = trimmed.split(',').map(str::trim).collect();
                if parts.len() < 2 {
                    errors.push(format!(
                        "Line {line_no}: *CONTACT PAIR requires 'SLAVE, MASTER'"
                    ));
                } else {
                    contact_pairs.push((
                        line_no,
                        interaction.clone(),
                        parts[0].to_ascii_uppercase(),
                        parts[1].to_ascii_uppercase(),
                        *is_s2s,
                    ));
                }
            }
            ActiveCard::PreTension { line_no: pt_line } => {
                let vals: Vec<f64> = trimmed
                    .split(',')
                    .filter_map(|s| s.trim().parse::<f64>().ok())
                    .collect();
                if vals.len() != 3 || !vals.iter().all(|v| v.is_finite()) {
                    errors.push(format!(
                        "Line {line_no}: *PRE-TENSION SECTION (from line {pt_line}) requires 3D normal vector"
                    ));
                } else {
                    let norm = (vals[0] * vals[0] + vals[1] * vals[1] + vals[2] * vals[2]).sqrt();
                    if norm < 1e-6 {
                        errors.push(format!(
                            "Line {line_no}: *PRE-TENSION SECTION normal vector cannot be zero"
                        ));
                    }
                }
            }
            ActiveCard::Boundary => {
                let parts: Vec<&str> = trimmed.split(',').map(str::trim).collect();
                if parts.len() >= 2 {
                    let target = parts[0].to_ascii_uppercase();
                    let d1 = parts[1].parse::<usize>().unwrap_or(1);
                    let d2 = parts
                        .get(2)
                        .and_then(|s| s.parse::<usize>().ok())
                        .unwrap_or(d1);
                    for d in d1..=d2 {
                        boundary_entries.push((line_no, target.clone(), d));
                    }
                }
            }
            ActiveCard::Equation {
                expected_terms,
                collected,
            } => {
                if *expected_terms == 0 {
                    match trimmed.parse::<usize>() {
                        Ok(n) if n >= 2 => {
                            *expected_terms = n;
                            *collected = 0;
                        }
                        _ => errors.push(format!(
                            "Line {line_no}: *EQUATION term count must be integer >= 2, got '{trimmed}'"
                        )),
                    }
                } else {
                    let parts: Vec<&str> = trimmed
                        .split(',')
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                        .collect();
                    if !parts.len().is_multiple_of(3) {
                        errors.push(format!(
                            "Line {line_no}: *EQUATION data line must have groups of 3 (node, dof, coeff)"
                        ));
                    } else {
                        for (t_i, chunk) in parts.chunks(3).enumerate() {
                            let nid = chunk[0].parse::<usize>().ok();
                            let dof = chunk[1].parse::<usize>().ok();
                            let coeff = chunk[2].parse::<f64>().ok();
                            match (nid, dof, coeff) {
                                (Some(n), Some(d), Some(c))
                                    if nodes.contains(&n)
                                        && (1..=6).contains(&d)
                                        && c.is_finite() =>
                                {
                                    if *collected == 0 && t_i == 0 {
                                        equation_dep_dofs.push((line_no, n, d));
                                    }
                                }
                                _ => errors.push(format!(
                                    "Line {line_no}: invalid *EQUATION term '{},{},{}'",
                                    chunk[0], chunk[1], chunk[2]
                                )),
                            }
                        }
                        *collected += parts.len() / 3;
                        if *collected >= *expected_terms {
                            *expected_terms = 0;
                            *collected = 0;
                        }
                    }
                }
            }
            ActiveCard::Cload => {
                let parts: Vec<&str> = trimmed.split(',').map(str::trim).collect();
                if parts.len() < 3 {
                    errors.push(format!("Line {line_no}: malformed *CLOAD line '{trimmed}'"));
                } else {
                    if parts[2].parse::<f64>().map_or(true, |v| !v.is_finite()) {
                        errors.push(format!(
                            "Line {line_no}: *CLOAD has non-finite magnitude '{}'",
                            parts[2]
                        ));
                    }
                    cload_targets.push((line_no, parts[0].to_ascii_uppercase()));
                }
            }
            ActiveCard::Dsload => {
                let parts: Vec<&str> = trimmed.split(',').map(str::trim).collect();
                if parts.len() < 3 {
                    errors.push(format!(
                        "Line {line_no}: malformed *DSLOAD line '{trimmed}'"
                    ));
                } else {
                    let sname = parts[0].to_ascii_uppercase();
                    match surfaces.get(&sname) {
                        Some((false, elems)) if !elems.is_empty() => {}
                        _ => errors.push(format!(
                            "Line {line_no}: *DSLOAD surface '{sname}' must be a non-empty TYPE=ELEMENT surface"
                        )),
                    }
                }
            }
            ActiveCard::None | ActiveCard::Other => {}
        }
    }

    if in_friction && friction_lines_seen == 0 {
        errors.push("*FRICTION card at end of file had no data line".into());
    }
    if nodes.is_empty() {
        errors.push("Deck has zero *NODE definitions".into());
    }
    if elements.is_empty() {
        errors.push("Deck has zero *ELEMENT definitions".into());
    }
    if total_steps == 0 {
        errors.push("Deck has no *STEP block".into());
    }
    if step_depth != 0 {
        errors.push("Unbalanced *STEP / *END STEP blocks".into());
    }
    if !has_boundary {
        errors.push("Deck has no *BOUNDARY constraints".into());
    }

    for (line_no, es, mat) in solid_beam_refs {
        if !elsets.contains_key(&es) {
            errors.push(format!(
                "Line {line_no}: section references undefined ELSET '{es}'"
            ));
        }
        if !materials.contains(&mat) {
            errors.push(format!(
                "Line {line_no}: section references undefined MATERIAL '{mat}'"
            ));
        }
    }

    // Strict *CONTACT PAIR checks (Bug 1 + Bug 4)
    for (line_no, interaction, slave, master, is_s2s) in contact_pairs {
        if !interactions.contains(&interaction) {
            errors.push(format!(
                "Line {line_no}: *CONTACT PAIR references undefined INTERACTION '{interaction}'"
            ));
        }
        if slave == master {
            errors.push(format!(
                "Line {line_no}: *CONTACT PAIR slave and master are identical ('{slave}')"
            ));
        }
        match surfaces.get(&master) {
            None => errors.push(format!(
                "Line {line_no}: *CONTACT PAIR master surface '{master}' is undefined"
            )),
            Some((true, _)) => errors.push(format!(
                "Line {line_no}: *CONTACT PAIR master surface '{master}' MUST NOT be TYPE=NODE"
            )),
            Some((false, elems)) if elems.is_empty() => errors.push(format!(
                "Line {line_no}: *CONTACT PAIR master surface '{master}' has zero element faces"
            )),
            Some((false, _)) => {}
        }
        match surfaces.get(&slave) {
            None => errors.push(format!(
                "Line {line_no}: *CONTACT PAIR slave surface '{slave}' is undefined"
            )),
            Some((true, _)) if is_s2s => errors.push(format!(
                "Line {line_no}: SURFACE TO SURFACE *CONTACT PAIR slave '{slave}' MUST NOT be TYPE=NODE"
            )),
            Some((false, elems)) if elems.is_empty() => errors.push(format!(
                "Line {line_no}: *CONTACT PAIR slave surface '{slave}' has zero element faces"
            )),
            _ => {}
        }
        if let (Some((false, s_elems)), Some((false, m_elems))) =
            (surfaces.get(&slave), surfaces.get(&master))
        {
            if s_elems.iter().any(|e| m_elems.contains(e)) {
                errors.push(format!(
                    "Line {line_no}: *CONTACT PAIR '{slave}' and '{master}' share elements (invalid self-contact)"
                ));
            }
        }
    }

    // Strict *PRE-TENSION SECTION checks (Bug 2)
    for (line_no, surf_opt, elem_opt, ctrl_nid) in pretension_checks {
        if !nodes.contains(&ctrl_nid) {
            errors.push(format!(
                "Line {line_no}: *PRE-TENSION SECTION control NODE={ctrl_nid} is undefined"
            ));
        } else if elem_nodes.contains(&ctrl_nid) {
            errors.push(format!(
                "Line {line_no}: *PRE-TENSION SECTION control NODE={ctrl_nid} must not belong to any element"
            ));
        }
        if let Some(sname) = surf_opt {
            match surfaces.get(&sname) {
                None => errors.push(format!(
                    "Line {line_no}: *PRE-TENSION SECTION SURFACE='{sname}' is undefined"
                )),
                Some((true, _)) => errors.push(format!(
                    "Line {line_no}: *PRE-TENSION SECTION SURFACE='{sname}' MUST NOT be TYPE=NODE"
                )),
                Some((false, elems)) if elems.is_empty() => errors.push(format!(
                    "Line {line_no}: *PRE-TENSION SECTION SURFACE='{sname}' has zero element faces"
                )),
                Some((false, _)) => {}
            }
        }
        if let Some(eid) = elem_opt {
            match elements.get(&eid) {
                Some(etype) if etype == "B31" || etype == "T3D2" => {}
                Some(other) => errors.push(format!(
                    "Line {line_no}: *PRE-TENSION SECTION ELEMENT={eid} has type '{other}', expected 1D B31/T3D2"
                )),
                None => errors.push(format!(
                    "Line {line_no}: *PRE-TENSION SECTION ELEMENT={eid} is undefined"
                )),
            }
        }
    }

    // Expand *BOUNDARY targets (both explicit node IDs AND NSET members) so *EQUATION vs *BOUNDARY
    // overconstraints are caught even when SPCs are defined via NSETs (e.g. N_SPINDLE_FIX).
    let mut constrained_node_dofs: HashSet<(usize, usize)> = HashSet::new();
    for (line_no, target, dof) in boundary_entries {
        if let Ok(nid) = target.parse::<usize>() {
            if !nodes.contains(&nid) {
                errors.push(format!(
                    "Line {line_no}: *BOUNDARY references undefined node {nid}"
                ));
            } else {
                constrained_node_dofs.insert((nid, dof));
            }
        } else if let Some(members) = nsets.get(&target) {
            for &nid in members {
                constrained_node_dofs.insert((nid, dof));
            }
        } else {
            errors.push(format!(
                "Line {line_no}: *BOUNDARY references undefined NSET '{target}'"
            ));
        }
    }

    let mut seen_eq_dep_dofs: HashSet<(usize, usize)> = HashSet::new();
    for (line_no, dep_nid, dof) in equation_dep_dofs {
        if !seen_eq_dep_dofs.insert((dep_nid, dof)) {
            errors.push(format!(
                "Line {line_no}: duplicate *EQUATION dependent node {dep_nid} DOF {dof}"
            ));
        }
        if constrained_node_dofs.contains(&(dep_nid, dof)) {
            errors.push(format!(
                "Line {line_no}: *EQUATION dependent node {dep_nid} DOF {dof} conflicts with *BOUNDARY"
            ));
        }
    }

    for (line_no, tgt) in cload_targets {
        if let Ok(nid) = tgt.parse::<usize>() {
            if !nodes.contains(&nid) {
                errors.push(format!(
                    "Line {line_no}: *CLOAD references undefined node {nid}"
                ));
            }
        } else if !nsets.contains_key(&tgt) {
            errors.push(format!(
                "Line {line_no}: *CLOAD references undefined NSET '{tgt}'"
            ));
        }
    }

    errors
}

// ============================================================================
// 4. Live CalculiX (`ccx`) Solver Runner & `.frd` / `.dat` Results Parser
// ============================================================================

/// Result returned after executing a live CalculiX (`ccx`) solve on an exported `.inp` deck.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CalculixSolveResult {
    pub solver_binary: String,
    pub exit_code: i32,
    pub converged: bool,
    pub elapsed_s: f64,
    pub node_count: usize,
    pub element_count: usize,
    pub max_displacement_mm: f64,
    pub max_radial_tir_um: f64,
    pub max_von_mises_mpa: f64,
    pub max_contact_pressure_mpa: f64,
    pub max_gap_opening_um: f64,
    pub warnings: Vec<String>,
    pub stdout_tail: String,
    pub stderr_tail: String,
    pub inp_path: String,
    pub frd_path: Option<String>,
    pub dat_path: Option<String>,
}

/// Parsed numerical summary extracted from a CalculiX ASCII `.frd` output file.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CalculixFrdSummary {
    pub node_count: usize,
    pub element_count: usize,
    pub max_displacement_mm: f64,
    pub max_radial_tir_um: f64,
    pub max_von_mises_mpa: f64,
    pub max_contact_pressure_mpa: f64,
    pub max_gap_opening_um: f64,
}

fn is_calculix_candidate_name(name: &str) -> bool {
    let low = name.to_ascii_lowercase();
    low == "ccx" || low.starts_with("ccx_") || low.starts_with("ccx-") || low.starts_with("ccx.")
}

fn calculix_candidate_priority(path: &Path) -> u8 {
    // Prefer native executables ahead of `.cmd` / `.bat` shims (e.g. conda-forge / Scoop wrappers).
    match path
        .extension()
        .and_then(|e| e.to_str())
        .map(str::to_ascii_lowercase)
        .as_deref()
    {
        Some("exe") => 0,
        Some("cmd") => 1,
        Some("bat") => 2,
        _ => 0,
    }
}

#[cfg(any(windows, test))]
fn is_windows_calculix_executable_path(path: &Path) -> bool {
    path.extension().and_then(|e| e.to_str()).is_some_and(|e| {
        e.eq_ignore_ascii_case("exe")
            || e.eq_ignore_ascii_case("cmd")
            || e.eq_ignore_ascii_case("bat")
    })
}

#[cfg(test)]
fn select_best_calculix_candidate(mut matches: Vec<PathBuf>) -> Option<PathBuf> {
    // Prefer native `.exe` ahead of `.cmd`/`.bat` shims, then highest version descending
    // (e.g. ccx_2.23 > ccx_2.22 > ccx_2.21).
    matches.sort_by(|a, b| {
        calculix_candidate_priority(a)
            .cmp(&calculix_candidate_priority(b))
            .then_with(|| b.file_name().cmp(&a.file_name()))
    });
    matches.into_iter().next()
}

fn parse_require_ccx_flag(raw: &str) -> bool {
    let trimmed = raw.trim();
    trimmed == "1" || trimmed.eq_ignore_ascii_case("true") || trimmed.eq_ignore_ascii_case("yes")
}

/// Returns `true` when `HAINBUCH_REQUIRE_CCX` is set to `"1"` (or `"true"` / `"yes"`),
/// requiring live CalculiX (`ccx`) independent-solver verification instead of optional skipping.
pub fn calculix_required_by_env() -> bool {
    std::env::var("HAINBUCH_REQUIRE_CCX")
        .ok()
        .is_some_and(|v| parse_require_ccx_flag(&v))
}

/// Formats the standardized skip notice emitted whenever an optional live-CalculiX test is skipped
/// because `ccx` is not installed and `HAINBUCH_REQUIRE_CCX` is not enabled.
pub fn format_calculix_optional_skip_notice(test_name: &str) -> String {
    format!(
        "[SKIPPED_OPTIONAL_CCX] {test_name}: CalculiX binary not installed; independent solver check NOT executed (set HAINBUCH_REQUIRE_CCX=1 to require)"
    )
}

/// Deterministic, side-effect-free evaluation of the live-CalculiX test gate.
///
/// Accepts `(test_name, require_ccx, found)` explicitly so unit tests can verify fail-closed
/// behavior without mutating process-wide environment variables across parallel test threads.
pub fn evaluate_calculix_test_gate(
    test_name: &str,
    require_ccx: bool,
    found: Option<PathBuf>,
) -> Result<Option<PathBuf>, String> {
    match found {
        Some(path) => Ok(Some(path)),
        None if require_ccx => Err(format!(
            "{test_name}: HAINBUCH_REQUIRE_CCX=1 set, but CalculiX (ccx) binary was not found — independent solver validation CANNOT be skipped!"
        )),
        None => Ok(None),
    }
}

/// Resolves the live CalculiX (`ccx`) binary for independent-solver validation tests.
///
/// - When `ccx` is found: returns `Ok(Some(path))`.
/// - When `HAINBUCH_REQUIRE_CCX=1` is set and `ccx` is missing: returns `Err(...)` (fail-closed).
/// - When `HAINBUCH_REQUIRE_CCX` is unset/`0` and `ccx` is missing: emits an unmistakable
///   `[SKIPPED_OPTIONAL_CCX]` notice to `stderr` and returns `Ok(None)`.
pub fn resolve_calculix_for_test(test_name: &str) -> Result<Option<PathBuf>, String> {
    let res = evaluate_calculix_test_gate(
        test_name,
        calculix_required_by_env(),
        find_calculix_binary(),
    );
    if matches!(res, Ok(None)) {
        eprintln!("{}", format_calculix_optional_skip_notice(test_name));
    }
    res
}

/// Minimum supported CalculiX (`ccx`) version (`2.15`) required for `*PRETENSION SECTION`
/// and nonlinear surface-to-surface contact.
pub const MIN_SUPPORTED_CALCULIX_VERSION: (u32, u32) = (2, 15);

/// Strictly parses CalculiX (`ccx -v`) version output and rejects empty/impostor/stub banners.
///
/// Authentic CalculiX binaries print `"This is Version X.Y"` (commonly with exit code `201` on
/// `2.17..=2.23`, or `0` on some wrappers) or `"CalculiX ... Version X.Y"`. Any stub or impostor
/// lacking a valid CalculiX signature and parseable version `>= 2.15` is rejected fail-closed.
pub fn parse_calculix_version_output(
    stdout: &str,
    stderr: &str,
) -> Result<(String, u32, u32), String> {
    let parse_ver_token = |raw_tok: &str| -> Option<(String, u32, u32)> {
        let tok = raw_tok
            .trim()
            .trim_matches(|c: char| matches!(c, ',' | ';' | ')' | '(' | ':' | '\'' | '"'));
        if tok.is_empty() || tok.len() > 32 {
            return None;
        }
        if !tok.bytes().next().is_some_and(|b| b.is_ascii_digit()) {
            return None;
        }
        if !tok
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b'+' | b'_'))
        {
            return None;
        }
        let core = tok.split(['-', '+']).next().unwrap_or("");
        let mut parts = core.split('.');
        let maj_str = parts.next()?;
        let min_str = parts.next()?;
        if maj_str.is_empty()
            || min_str.is_empty()
            || !maj_str.bytes().all(|b| b.is_ascii_digit())
            || !min_str.bytes().all(|b| b.is_ascii_digit())
        {
            return None;
        }
        for extra in parts {
            if extra.is_empty() || !extra.bytes().all(|b| b.is_ascii_digit()) {
                return None;
            }
        }
        let major: u32 = maj_str.parse().ok()?;
        let minor: u32 = min_str.parse().ok()?;
        if major == 0 || major > 99 || minor > 999 {
            return None;
        }
        Some((tok.to_string(), major, minor))
    };

    let mut non_empty: Vec<&str> = Vec::new();
    for line in stdout.lines().chain(stderr.lines()) {
        let t = line.trim();
        if !t.is_empty() {
            non_empty.push(t);
        }
    }
    if non_empty.is_empty() {
        return Err("Leere Ausgabe von `ccx -v` (Stub oder defektes Binary)".into());
    }

    for &line in &non_empty {
        let low = line.to_ascii_lowercase();
        let rest_opt = if let Some(idx) = low.find("this is version ") {
            Some(&line[idx + "this is version ".len()..])
        } else if low.contains("calculix") {
            low.find("version ")
                .map(|idx| &line[idx + "version ".len()..])
        } else {
            None
        };
        if let Some(rest) = rest_opt {
            if let Some(first_tok) = rest.split_whitespace().next() {
                if let Some((ver_str, major, minor)) = parse_ver_token(first_tok) {
                    if (major, minor) < MIN_SUPPORTED_CALCULIX_VERSION {
                        return Err(format!(
                            "CalculiX-Version '{ver_str}' ({major}.{minor}) ist veraltet (mindestens {}.{} erforderlich)",
                            MIN_SUPPORTED_CALCULIX_VERSION.0, MIN_SUPPORTED_CALCULIX_VERSION.1
                        ));
                    }
                    return Ok((ver_str, major, minor));
                }
            }
        }
    }

    let sample = non_empty
        .iter()
        .take(3)
        .copied()
        .collect::<Vec<_>>()
        .join(" | ");
    Err(format!(
        "Ungueltige oder nicht authentische CalculiX-Signatur von `ccx -v`: '{sample}'"
    ))
}

fn run_ccx_probe_command_with_timeout(
    mut cmd: Command,
    timeout: Duration,
) -> Result<std::process::Output, String> {
    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        cmd.process_group(0);
    }
    let mut child = cmd
        .spawn()
        .map_err(|e| format!("CalculiX-Probe-Subprozess konnte nicht gestartet werden: {e}"))?;
    let child_pid = child.id();
    const MAX_PROBE_PIPE_BYTES: u64 = 256 * 1024;

    let stdout_handle = child.stdout.take().map(|mut pipe| {
        std::thread::spawn(move || {
            let mut buf = Vec::new();
            let _ = pipe
                .by_ref()
                .take(MAX_PROBE_PIPE_BYTES)
                .read_to_end(&mut buf);
            let mut sink = [0u8; 2048];
            while let Ok(n) = pipe.read(&mut sink) {
                if n == 0 {
                    break;
                }
            }
            buf
        })
    });
    let stderr_handle = child.stderr.take().map(|mut pipe| {
        std::thread::spawn(move || {
            let mut buf = Vec::new();
            let _ = pipe
                .by_ref()
                .take(MAX_PROBE_PIPE_BYTES)
                .read_to_end(&mut buf);
            let mut sink = [0u8; 2048];
            while let Ok(n) = pipe.read(&mut sink) {
                if n == 0 {
                    break;
                }
            }
            buf
        })
    });

    let deadline = Instant::now() + timeout.max(Duration::from_millis(100));
    let status = loop {
        match child.try_wait() {
            Ok(Some(st)) => break st,
            Ok(None) => {
                let now = Instant::now();
                if now >= deadline {
                    crate::job::terminate_child_process_tree(&mut child, child_pid);
                    if let Some(h) = stdout_handle {
                        let _ = h.join();
                    }
                    if let Some(h) = stderr_handle {
                        let _ = h.join();
                    }
                    return Err(format!(
                        "CalculiX-Probe-Timeout nach {:.2}s (Subprozess beendet)",
                        timeout.as_secs_f64()
                    ));
                }
                let rem = deadline.saturating_duration_since(now);
                std::thread::sleep(rem.min(Duration::from_millis(15)));
            }
            Err(e) => {
                crate::job::terminate_child_process_tree(&mut child, child_pid);
                if let Some(h) = stdout_handle {
                    let _ = h.join();
                }
                if let Some(h) = stderr_handle {
                    let _ = h.join();
                }
                return Err(format!("Fehler beim Warten auf CalculiX-Probe: {e}"));
            }
        }
    };

    let stdout = stdout_handle
        .and_then(|h| h.join().ok())
        .unwrap_or_default();
    let stderr = stderr_handle
        .and_then(|h| h.join().ok())
        .unwrap_or_default();
    Ok(std::process::Output {
        status,
        stdout,
        stderr,
    })
}

/// Probes a specific CalculiX (`ccx`) executable path via bounded `path -v` execution.
///
/// Accepts exit code `0` OR `201` (standard CalculiX `2.17..=2.23` `-v` exit code) ONLY when a
/// genuine CalculiX version signature (`This is Version X.Y` / `CalculiX ... Version X.Y`,
/// `>= 2.15`) is present and the process was not killed by a signal. Rejects missing exec bit,
/// corrupt/wrong-arch binaries, stubs, impostors, and timeouts as `LocatedNotRunnable`.
pub fn probe_calculix_binary_at(path: &Path, timeout: Duration) -> SolverProbeStatus {
    probe_calculix_binary_at_with_env(path, timeout, None)
}

fn probe_calculix_binary_at_with_env(
    path: &Path,
    timeout: Duration,
    env_override: Option<String>,
) -> SolverProbeStatus {
    if !path.exists() {
        return SolverProbeStatus::NotFound;
    }
    if let Err(reason) = crate::fem::check_solver_file_executable(path) {
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason,
        };
    }
    let Some(fp) = crate::fem::compute_solver_binary_fingerprint(path, env_override) else {
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: "Dateimetadaten fuer CalculiX-Fingerprint konnten nicht gelesen werden".into(),
        };
    };

    let mut cmd = Command::new(path);
    cmd.arg("-v")
        .env("OMP_NUM_THREADS", "1")
        .env("CCX_NPROC_EQUATION_SOLVER", "1");
    let output = match run_ccx_probe_command_with_timeout(cmd, timeout) {
        Ok(out) => out,
        Err(reason) => {
            return SolverProbeStatus::LocatedNotRunnable {
                path: path.to_path_buf(),
                reason,
            };
        }
    };

    let Some(exit_code) = output.status.code() else {
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: "`ccx -v` durch Betriebssystem-Signal abgebrochen".into(),
        };
    };
    let stdout_s = String::from_utf8_lossy(&output.stdout);
    let stderr_s = String::from_utf8_lossy(&output.stderr);
    if exit_code != 0 && exit_code != 201 {
        let diag = tail_lines(
            if stderr_s.trim().is_empty() {
                &stdout_s
            } else {
                &stderr_s
            },
            4,
        );
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: format!(
                "`ccx -v` fehlgeschlagen mit unerwartetem Exit-Code {exit_code} (erwartet 0 oder 201): {diag}"
            ),
        };
    }

    match parse_calculix_version_output(&stdout_s, &stderr_s) {
        Ok((version_string, version_major, version_minor)) => {
            SolverProbeStatus::RunnableVersionCompatible {
                path: path.to_path_buf(),
                diagnostic: format!(
                    "CalculiX-Versionsbanner {version_string} erkannt ({}, `ccx -v` exit={exit_code}, >= {}.{}) — Minimal-Solve-Ausfuehrung NICHT verifiziert",
                    fp.canonical_path,
                    MIN_SUPPORTED_CALCULIX_VERSION.0,
                    MIN_SUPPORTED_CALCULIX_VERSION.1
                ),
                version_string,
                version_major,
                version_minor,
                fingerprint: fp,
            }
        }
        Err(reason) => SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason,
        },
    }
}

/// Cryptographic + filesystem fingerprint for a CalculiX (`ccx`) executable path covering
/// canonical path, byte length, mtime, SHA-256 content digest, and `HAINBUCH_CCX_BIN` override so
/// swapping a fake script for real `ccx` (or vice versa, even in-place with identical length/mtime)
/// immediately invalidates cached probe verdicts.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CalculixBinaryContentFingerprint {
    pub canonical_path: String,
    pub file_len: u64,
    pub mtime_ns: u128,
    pub content_sha256: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub env_override: Option<String>,
}

/// Maximum binary size (128 MiB) hashed for CalculiX binary content fingerprinting to stay bounded.
const MAX_CCX_FINGERPRINT_READ_BYTES: u64 = 128 * 1024 * 1024;

/// Computes a bounded content-addressed fingerprint (canonical path + size + mtime + SHA-256)
/// for `path`, returning `None` if `path` is not a readable regular file.
pub fn compute_calculix_content_fingerprint(
    path: &Path,
    env_override: Option<String>,
) -> Option<CalculixBinaryContentFingerprint> {
    let base = crate::fem::compute_solver_binary_fingerprint(path, env_override.clone())?;
    let file = std::fs::File::open(path).ok()?;
    let mut buf = Vec::with_capacity((base.file_len.min(1024 * 1024)) as usize);
    let mut reader = file.take(MAX_CCX_FINGERPRINT_READ_BYTES);
    reader.read_to_end(&mut buf).ok()?;
    let content_sha256 = crate::drawing::sha256_hex(&buf);
    Some(CalculixBinaryContentFingerprint {
        canonical_path: base.canonical_path,
        file_len: base.file_len,
        mtime_ns: base.mtime_ns,
        content_sha256,
        env_override,
    })
}

/// Explicit honesty tier separating mere `-v` banner detection from true bounded C3D4 solve
/// execution verification.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CalculixProbeTier {
    /// No CalculiX candidate binary located.
    NotFound,
    /// `ccx -v` returned a compatible version banner (`>= 2.15`), but minimal solve execution has
    /// NOT been verified (NEVER treated as execution-verified or runnable by verified APIs!).
    VersionBannerCompatibleUnverified,
    /// A candidate file was located on disk, but failed executable permissions, `-v` version
    /// checks, OR the bounded minimal 1-element `C3D4` solve probe (e.g. fake `ccx` script printing
    /// `"This is Version 2.20"` + exit `201` on `-v` while failing on solve!).
    ExecutionProbeFailed,
    /// Binary passed BOTH version compatibility AND bounded 1-element `C3D4` minimal solve with
    /// exit `0`, zero `*ERROR`, `Job finished`, and finite physical `.frd` nodal displacement.
    VerifiedMinimalExecution,
}

impl CalculixProbeTier {
    /// Returns `true` ONLY when full minimal solve execution was verified end-to-end.
    pub fn is_execution_verified(self) -> bool {
        matches!(self, Self::VerifiedMinimalExecution)
    }
}

/// Honest, execution-verified CalculiX (`ccx`) solver probe report clearly separating version
/// banner detection from real bounded minimal-solve verification.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CalculixExecutionProbeReport {
    pub solver_name: String,
    pub tier: CalculixProbeTier,
    pub status: SolverProbeStatus,
    /// `true` ONLY when `tier == CalculixProbeTier::VerifiedMinimalExecution` (NEVER `true` for a
    /// fake `ccx` binary that only spoofs `-v`!).
    pub installed_and_verified: bool,
    /// `true` when `ccx -v` returned an authentic compatible version banner (`>= 2.15`), even if
    /// minimal execution subsequently failed (allows diagnostics to distinguish banner spoofing).
    pub version_banner_compatible: bool,
    /// `true` ONLY when the bounded minimal `C3D4` solve passed with valid `.frd` displacement.
    pub execution_verified: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub binary_path: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub version_string: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub binary_fingerprint: Option<CalculixBinaryContentFingerprint>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub minimal_solve_ms: Option<u64>,
    #[serde(default)]
    pub candidate_paths_checked: Vec<PathBuf>,
    #[serde(default)]
    pub diagnostics: Vec<String>,
}

impl CalculixExecutionProbeReport {
    /// Returns `true` ONLY when CalculiX passed full bounded minimal-solve execution verification.
    pub fn is_execution_verified(&self) -> bool {
        self.execution_verified
            && self.installed_and_verified
            && self.tier.is_execution_verified()
            && self.status.is_verified_execution()
    }

    /// Honest runnability predicate: `true` ONLY when execution-verified (NEVER `true` for a fake
    /// `ccx` script that only echoes a version banner).
    pub fn is_runnable(&self) -> bool {
        self.is_execution_verified()
    }

    /// Returns the verified executable path ONLY when `is_execution_verified()` holds.
    pub fn executable_path(&self) -> Option<&Path> {
        if self.is_execution_verified() {
            self.binary_path.as_deref()
        } else {
            None
        }
    }

    /// Projects this execution-verified report into a standard [`SolverProbeReport`] (`status` is
    /// `VerifiedMinimalExecution` ONLY for genuinely verified binaries and `LocatedNotRunnable`
    /// for fake binaries that failed execution!).
    pub fn to_solver_probe_report(&self) -> SolverProbeReport {
        SolverProbeReport {
            solver_name: self.solver_name.clone(),
            status: self.status.clone(),
            candidate_paths_checked: self.candidate_paths_checked.clone(),
            diagnostics: self.diagnostics.clone(),
        }
    }
}

struct CcxProbeTempDir {
    path: PathBuf,
}

impl CcxProbeTempDir {
    fn new() -> Result<Self, String> {
        static COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
        let pid = std::process::id();
        let base = std::env::temp_dir();
        for _ in 0..16 {
            let seq = COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            let dir = base.join(format!("hainbuch_ccx_probe_{pid}_{seq}"));
            #[cfg(unix)]
            let builder = {
                use std::os::unix::fs::DirBuilderExt;
                let mut b = std::fs::DirBuilder::new();
                b.mode(0o700);
                b
            };
            #[cfg(not(unix))]
            let builder = std::fs::DirBuilder::new();
            match builder.create(&dir) {
                Ok(()) => return Ok(Self { path: dir }),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => {
                    return Err(format!(
                        "Temp-Verzeichnis fuer CCX-Probe fehlgeschlagen: {e}"
                    ))
                }
            }
        }
        Err("Konnte kein eindeutiges CCX-Probe-Temp-Verzeichnis anlegen".into())
    }
}

impl Drop for CcxProbeTempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

/// Runs a real minimal 1-element `C3D4` linear elastic CalculiX solve on `path`, promoting a
/// `RunnableVersionCompatible` CalculiX binary to [`SolverProbeStatus::VerifiedMinimalExecution`]
/// ONLY when `ccx` exits `0`, prints `Job finished`, emits zero `*ERROR`s, and produces finite
/// non-zero nodal displacements in `.frd`.
pub fn verify_calculix_minimal_solve(path: &Path, timeout: Duration) -> SolverProbeStatus {
    let base = probe_calculix_binary_at(path, timeout);
    let (version_string, fingerprint) = match base {
        SolverProbeStatus::RunnableVersionCompatible {
            version_string,
            fingerprint,
            ..
        } => (version_string, fingerprint),
        other => return other,
    };

    let tmp_dir = match CcxProbeTempDir::new() {
        Ok(d) => d,
        Err(reason) => {
            return SolverProbeStatus::LocatedNotRunnable {
                path: path.to_path_buf(),
                reason,
            };
        }
    };
    let inp_path = tmp_dir.path.join("minimal_probe.inp");
    let deck = "\
*HEADING
Hainbuch minimal CalculiX solver probe (1-element C3D4)
*NODE, NSET=NALL
1, 0.0, 0.0, 0.0
2, 10.0, 0.0, 0.0
3, 0.0, 10.0, 0.0
4, 0.0, 0.0, 10.0
*ELEMENT, TYPE=C3D4, ELSET=EALL
1, 1, 2, 3, 4
*MATERIAL, NAME=STEEL
*ELASTIC
210000.0, 0.3
*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL
*BOUNDARY
1, 1, 3
2, 2, 3
3, 3, 3
*STEP
*STATIC
*CLOAD
4, 3, 1000.0
*NODE FILE, NSET=NALL
U
*END STEP
";
    if let Err(e) = std::fs::write(&inp_path, deck) {
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: format!("CCX Minimal-Solve .inp Schreibfehler: {e}"),
        };
    }

    let t0 = Instant::now();
    let mut cmd = Command::new(path);
    cmd.arg("-i")
        .arg("minimal_probe")
        .current_dir(&tmp_dir.path)
        .env("OMP_NUM_THREADS", "1")
        .env("CCX_NPROC_EQUATION_SOLVER", "1");
    let output =
        match run_ccx_probe_command_with_timeout(cmd, timeout.max(Duration::from_millis(200))) {
            Ok(out) => out,
            Err(reason) => {
                return SolverProbeStatus::LocatedNotRunnable {
                    path: path.to_path_buf(),
                    reason: format!("CalculiX Minimal-Solve fehlgeschlagen: {reason}"),
                };
            }
        };
    let elapsed_ms = t0.elapsed().as_millis() as u64;
    let stdout_s = String::from_utf8_lossy(&output.stdout);
    let stderr_s = String::from_utf8_lossy(&output.stderr);
    let stdout_low = stdout_s.to_ascii_lowercase();
    let stderr_low = stderr_s.to_ascii_lowercase();
    let frd_path = tmp_dir.path.join("minimal_probe.frd");
    let has_error = stdout_low.contains("*error") || stderr_low.contains("*error");
    if output.status.code() != Some(0)
        || has_error
        || !stdout_low.contains("job finished")
        || !frd_path.is_file()
    {
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: format!(
                "CalculiX Minimal-Solve nicht konvergiert (exit={:?}, frd={}, dt={}ms): {}",
                output.status.code(),
                frd_path.is_file(),
                elapsed_ms,
                tail_lines(
                    if stderr_s.trim().is_empty() {
                        &stdout_s
                    } else {
                        &stderr_s
                    },
                    6
                )
            ),
        };
    }

    let frd_txt = match std::fs::read_to_string(&frd_path) {
        Ok(s) => s,
        Err(e) => {
            return SolverProbeStatus::LocatedNotRunnable {
                path: path.to_path_buf(),
                reason: format!("CalculiX Minimal-Solve .frd Lesefehler: {e}"),
            };
        }
    };
    let summary = parse_calculix_frd(&frd_txt);
    if summary.node_count < 4
        || summary.element_count < 1
        || !summary.max_displacement_mm.is_finite()
        || summary.max_displacement_mm <= 1.0e-9
        || summary.max_displacement_mm >= 10.0
    {
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: format!(
                "CalculiX Minimal-Solve lieferte ungueltige .frd-Ergebnisse (nodes={}, elems={}, u_max={} mm)",
                summary.node_count, summary.element_count, summary.max_displacement_mm
            ),
        };
    }

    SolverProbeStatus::VerifiedMinimalExecution {
        path: path.to_path_buf(),
        diagnostic: format!(
            "CalculiX {version_string} Minimal-Solve bestanden (nodes={}, elems={}, u_max={:.6} mm in {elapsed_ms} ms)",
            summary.node_count, summary.element_count, summary.max_displacement_mm
        ),
        version_string,
        fingerprint,
        minimal_check_ms: elapsed_ms,
    }
}

/// Probes a specific CalculiX (`ccx`) executable path end-to-end: first checks `-v` version
/// compatibility, then runs a bounded safe 1-element `C3D4` minimal solve with temp-dir cleanup.
///
/// A fake `ccx` binary that prints `"This is Version 2.20"` and exits `201` on `-v` while failing
/// on solve input reports `version_banner_compatible = true`, `execution_verified = false`,
/// `installed_and_verified = false`, `tier = CalculixProbeTier::ExecutionProbeFailed`, and
/// `status = SolverProbeStatus::LocatedNotRunnable { .. }` (`is_execution_verified() == false`,
/// `is_runnable() == false`)!
pub fn probe_calculix_binary_verified_at(
    path: &Path,
    timeout: Duration,
) -> CalculixExecutionProbeReport {
    probe_calculix_binary_verified_at_with_env(path, timeout, None)
}

fn probe_calculix_binary_verified_at_with_env(
    path: &Path,
    timeout: Duration,
    env_override: Option<String>,
) -> CalculixExecutionProbeReport {
    let checked = vec![path.to_path_buf()];
    if !path.exists() {
        return CalculixExecutionProbeReport {
            solver_name: "calculix".into(),
            tier: CalculixProbeTier::NotFound,
            status: SolverProbeStatus::NotFound,
            installed_and_verified: false,
            version_banner_compatible: false,
            execution_verified: false,
            binary_path: None,
            version_string: None,
            binary_fingerprint: None,
            minimal_solve_ms: None,
            candidate_paths_checked: checked,
            diagnostics: vec![format!("{}: Datei nicht gefunden", path.display())],
        };
    }

    let content_fp = compute_calculix_content_fingerprint(path, env_override.clone());
    let banner_status = probe_calculix_binary_at_with_env(path, timeout, env_override);
    let (version_string, banner_diag) = match banner_status {
        SolverProbeStatus::RunnableVersionCompatible {
            version_string,
            diagnostic,
            ..
        } => (version_string, diagnostic),
        SolverProbeStatus::VerifiedMinimalExecution {
            ref version_string,
            minimal_check_ms,
            ref diagnostic,
            ..
        } => {
            let ver = version_string.clone();
            let diag = diagnostic.clone();
            return CalculixExecutionProbeReport {
                solver_name: "calculix".into(),
                tier: CalculixProbeTier::VerifiedMinimalExecution,
                status: banner_status,
                installed_and_verified: true,
                version_banner_compatible: true,
                execution_verified: true,
                binary_path: Some(path.to_path_buf()),
                version_string: Some(ver),
                binary_fingerprint: content_fp,
                minimal_solve_ms: Some(minimal_check_ms),
                candidate_paths_checked: checked,
                diagnostics: vec![diag],
            };
        }
        SolverProbeStatus::LocatedNotRunnable { path: p, reason } => {
            return CalculixExecutionProbeReport {
                solver_name: "calculix".into(),
                tier: CalculixProbeTier::ExecutionProbeFailed,
                status: SolverProbeStatus::LocatedNotRunnable {
                    path: p.clone(),
                    reason: reason.clone(),
                },
                installed_and_verified: false,
                version_banner_compatible: false,
                execution_verified: false,
                binary_path: None,
                version_string: None,
                binary_fingerprint: content_fp,
                minimal_solve_ms: None,
                candidate_paths_checked: checked,
                diagnostics: vec![format!("{}: {reason}", p.display())],
            };
        }
        SolverProbeStatus::NotFound => {
            return CalculixExecutionProbeReport {
                solver_name: "calculix".into(),
                tier: CalculixProbeTier::NotFound,
                status: SolverProbeStatus::NotFound,
                installed_and_verified: false,
                version_banner_compatible: false,
                execution_verified: false,
                binary_path: None,
                version_string: None,
                binary_fingerprint: None,
                minimal_solve_ms: None,
                candidate_paths_checked: checked,
                diagnostics: vec![format!("{}: Datei nicht gefunden", path.display())],
            };
        }
    };

    let exec_status = verify_calculix_minimal_solve(path, timeout);
    match exec_status {
        SolverProbeStatus::VerifiedMinimalExecution {
            path: verified_path,
            version_string: verified_ver,
            fingerprint,
            minimal_check_ms,
            diagnostic,
        } => CalculixExecutionProbeReport {
            solver_name: "calculix".into(),
            tier: CalculixProbeTier::VerifiedMinimalExecution,
            status: SolverProbeStatus::VerifiedMinimalExecution {
                path: verified_path.clone(),
                version_string: verified_ver.clone(),
                fingerprint,
                minimal_check_ms,
                diagnostic: diagnostic.clone(),
            },
            installed_and_verified: true,
            version_banner_compatible: true,
            execution_verified: true,
            binary_path: Some(verified_path),
            version_string: Some(verified_ver),
            binary_fingerprint: content_fp,
            minimal_solve_ms: Some(minimal_check_ms),
            candidate_paths_checked: checked,
            diagnostics: vec![banner_diag, diagnostic],
        },
        SolverProbeStatus::LocatedNotRunnable { path: fail_path, reason } => {
            CalculixExecutionProbeReport {
                solver_name: "calculix".into(),
                tier: CalculixProbeTier::ExecutionProbeFailed,
                status: SolverProbeStatus::LocatedNotRunnable {
                    path: fail_path.clone(),
                    reason: format!(
                        "Versionsbanner '{version_string}' erkannt, aber Minimal-Solve-Ausfuehrungsprobe fehlgeschlagen: {reason}"
                    ),
                },
                installed_and_verified: false,
                version_banner_compatible: true,
                execution_verified: false,
                binary_path: None,
                version_string: Some(version_string),
                binary_fingerprint: content_fp,
                minimal_solve_ms: None,
                candidate_paths_checked: checked,
                diagnostics: vec![banner_diag, format!("{}: {reason}", fail_path.display())],
            }
        }
        other => CalculixExecutionProbeReport {
            solver_name: "calculix".into(),
            tier: CalculixProbeTier::ExecutionProbeFailed,
            status: SolverProbeStatus::LocatedNotRunnable {
                path: path.to_path_buf(),
                reason: format!(
                    "Minimal-Solve-Ausfuehrungsprobe erreichte keinen verifizierten Status: {other:?}"
                ),
            },
            installed_and_verified: false,
            version_banner_compatible: true,
            execution_verified: false,
            binary_path: None,
            version_string: Some(version_string),
            binary_fingerprint: content_fp,
            minimal_solve_ms: None,
            candidate_paths_checked: checked,
            diagnostics: vec![banner_diag],
        },
    }
}

struct CachedCalculixProbe {
    env_override: Option<String>,
    candidate_fingerprints: Vec<(PathBuf, Option<CalculixBinaryContentFingerprint>)>,
    report: SolverProbeReport,
}

fn calculix_probe_cache() -> &'static std::sync::Mutex<Option<CachedCalculixProbe>> {
    static CACHE: std::sync::OnceLock<std::sync::Mutex<Option<CachedCalculixProbe>>> =
        std::sync::OnceLock::new();
    CACHE.get_or_init(|| std::sync::Mutex::new(None))
}

struct CachedVerifiedCalculixProbe {
    env_override: Option<String>,
    candidate_fingerprints: Vec<(PathBuf, Option<CalculixBinaryContentFingerprint>)>,
    report: CalculixExecutionProbeReport,
}

fn calculix_verified_probe_cache() -> &'static std::sync::Mutex<Option<CachedVerifiedCalculixProbe>>
{
    static CACHE: std::sync::OnceLock<std::sync::Mutex<Option<CachedVerifiedCalculixProbe>>> =
        std::sync::OnceLock::new();
    CACHE.get_or_init(|| std::sync::Mutex::new(None))
}

fn collect_calculix_candidates() -> (Option<String>, Vec<PathBuf>) {
    if let Some(env_bin) = std::env::var_os("HAINBUCH_CCX_BIN") {
        let trimmed = env_bin.to_string_lossy().trim().to_string();
        if !trimmed.is_empty() {
            return (Some(trimmed.clone()), vec![PathBuf::from(trimmed)]);
        }
    }

    #[cfg(windows)]
    const CANDIDATE_NAMES: [&str; 9] = [
        "ccx.exe",
        "ccx_MT.exe",
        "ccx_2.23.exe",
        "ccx_2.22.exe",
        "ccx_2.21.exe",
        "ccx.cmd",
        "ccx.bat",
        "ccx_MT.cmd",
        "ccx_MT.bat",
    ];
    #[cfg(not(windows))]
    const CANDIDATE_NAMES: [&str; 5] = ["ccx", "ccx_MT", "ccx_2.23", "ccx_2.22", "ccx_2.21"];

    let mut out: Vec<PathBuf> = Vec::new();
    let mut seen: HashSet<PathBuf> = HashSet::new();
    let mut push_unique = |p: PathBuf| {
        if !p.as_os_str().is_empty() && seen.insert(p.clone()) {
            out.push(p);
        }
    };

    let mut scan_dir = |dir: &Path| {
        for name in CANDIDATE_NAMES {
            let p = dir.join(name);
            if p.is_file() {
                push_unique(p);
            }
        }
        if let Ok(rd) = std::fs::read_dir(dir) {
            let mut matches: Vec<PathBuf> = rd
                .filter_map(|e| e.ok())
                .map(|e| e.path())
                .filter(|p| {
                    p.is_file()
                        && p.file_name()
                            .and_then(|n| n.to_str())
                            .is_some_and(is_calculix_candidate_name)
                })
                .collect();
            matches.sort_by(|a, b| {
                calculix_candidate_priority(a)
                    .cmp(&calculix_candidate_priority(b))
                    .then_with(|| b.file_name().cmp(&a.file_name()))
            });
            for m in matches {
                push_unique(m);
            }
        }
    };

    if let Ok(exe) = std::env::current_exe() {
        if let Some(exe_dir) = exe.parent() {
            for rel in [
                exe_dir.to_path_buf(),
                exe_dir.join("bin"),
                exe_dir.join("..").join("bin"),
            ] {
                scan_dir(&rel);
            }
        }
    }

    if let Some(path_var) = std::env::var_os("PATH") {
        for dir in std::env::split_paths(&path_var) {
            scan_dir(&dir);
        }
    }

    for dir_str in ["/opt/homebrew/bin", "/usr/local/bin", "/usr/bin"] {
        scan_dir(Path::new(dir_str));
    }

    (None, out)
}

fn probe_calculix_solver_uncached() -> (CachedCalculixProbe, SolverProbeReport) {
    let (env_override, candidates) = collect_calculix_candidates();
    let timeout = Duration::from_secs(DEFAULT_SOLVER_PROBE_TIMEOUT_SECS);
    let mut checked: Vec<PathBuf> = Vec::new();
    let mut diagnostics: Vec<String> = Vec::new();
    let mut fingerprints: Vec<(PathBuf, Option<CalculixBinaryContentFingerprint>)> = Vec::new();
    let mut first_located_err: Option<(PathBuf, String)> = None;

    for cand in &candidates {
        checked.push(cand.clone());
        let fp = compute_calculix_content_fingerprint(cand, env_override.clone());
        fingerprints.push((cand.clone(), fp));
        let status = probe_calculix_binary_at_with_env(cand, timeout, env_override.clone());
        match status {
            SolverProbeStatus::RunnableVersionCompatible { ref diagnostic, .. }
            | SolverProbeStatus::VerifiedMinimalExecution { ref diagnostic, .. } => {
                diagnostics.push(diagnostic.clone());
                let report = SolverProbeReport {
                    solver_name: "calculix".into(),
                    status,
                    candidate_paths_checked: checked,
                    diagnostics,
                };
                let cache_entry = CachedCalculixProbe {
                    env_override,
                    candidate_fingerprints: fingerprints,
                    report: report.clone(),
                };
                return (cache_entry, report);
            }
            SolverProbeStatus::LocatedNotRunnable { path, reason } => {
                diagnostics.push(format!("{}: {reason}", path.display()));
                if first_located_err.is_none() {
                    first_located_err = Some((path, reason));
                }
            }
            SolverProbeStatus::NotFound => {
                diagnostics.push(format!("{}: Datei nicht gefunden", cand.display()));
            }
        }
    }

    let status = match first_located_err {
        Some((path, reason)) => SolverProbeStatus::LocatedNotRunnable { path, reason },
        None => {
            if let Some(ref ov) = env_override {
                diagnostics.push(format!(
                    "HAINBUCH_CCX_BIN='{ov}' existiert nicht (Fail-Closed: kein stilles Ausweichen auf PATH)"
                ));
            }
            SolverProbeStatus::NotFound
        }
    };
    let report = SolverProbeReport {
        solver_name: "calculix".into(),
        status,
        candidate_paths_checked: checked,
        diagnostics,
    };
    let cache_entry = CachedCalculixProbe {
        env_override,
        candidate_fingerprints: fingerprints,
        report: report.clone(),
    };
    (cache_entry, report)
}

/// Probes the active CalculiX (`ccx`) solver binary version banner (`-v`) with automatic
/// SHA-256 content-fingerprint cache invalidation (`HAINBUCH_CCX_BIN`, canonical path, file
/// length, mtime, SHA-256).
///
/// NOTE: Version-banner checks alone do NOT prove solve execution! For authoritative
/// execution-verified solver availability (`installed_and_verified`), use
/// [`detect_calculix_solver_verified`] / [`probe_calculix_solver_verified`].
pub fn probe_calculix_solver() -> SolverProbeReport {
    let (env_override, candidates) = collect_calculix_candidates();
    let live_fps: Vec<(PathBuf, Option<CalculixBinaryContentFingerprint>)> = candidates
        .iter()
        .map(|c| {
            (
                c.clone(),
                compute_calculix_content_fingerprint(c, env_override.clone()),
            )
        })
        .collect();

    if let Ok(guard) = calculix_probe_cache().lock() {
        if let Some(ref cached) = *guard {
            if cached.env_override == env_override {
                let prefix_matches = cached.candidate_fingerprints.len() <= live_fps.len()
                    && cached
                        .candidate_fingerprints
                        .iter()
                        .zip(live_fps.iter())
                        .all(|(a, b)| a == b)
                    && (cached.report.is_runnable()
                        || cached.candidate_fingerprints.len() == live_fps.len());
                if prefix_matches {
                    return cached.report.clone();
                }
            }
        }
    }

    let (cache_entry, report) = probe_calculix_solver_uncached();
    if let Ok(mut guard) = calculix_probe_cache().lock() {
        *guard = Some(cache_entry);
    }
    report
}

/// Explicitly clears the CalculiX banner probe cache and performs a fresh bounded `-v` probe.
pub fn refresh_calculix_probe() -> SolverProbeReport {
    if let Ok(mut guard) = calculix_probe_cache().lock() {
        *guard = None;
    }
    let (cache_entry, report) = probe_calculix_solver_uncached();
    if let Ok(mut guard) = calculix_probe_cache().lock() {
        *guard = Some(cache_entry);
    }
    report
}

fn detect_calculix_solver_verified_uncached(
) -> (CachedVerifiedCalculixProbe, CalculixExecutionProbeReport) {
    let (env_override, candidates) = collect_calculix_candidates();
    let timeout = Duration::from_secs(DEFAULT_SOLVER_PROBE_TIMEOUT_SECS.max(15));
    let mut checked: Vec<PathBuf> = Vec::new();
    let mut diagnostics: Vec<String> = Vec::new();
    let mut fingerprints: Vec<(PathBuf, Option<CalculixBinaryContentFingerprint>)> = Vec::new();
    let mut first_failed: Option<CalculixExecutionProbeReport> = None;

    for cand in &candidates {
        checked.push(cand.clone());
        let fp = compute_calculix_content_fingerprint(cand, env_override.clone());
        fingerprints.push((cand.clone(), fp));
        let mut rep =
            probe_calculix_binary_verified_at_with_env(cand, timeout, env_override.clone());
        diagnostics.extend(rep.diagnostics.iter().cloned());
        if rep.is_execution_verified() {
            rep.candidate_paths_checked = checked;
            rep.diagnostics = diagnostics;
            let cache_entry = CachedVerifiedCalculixProbe {
                env_override,
                candidate_fingerprints: fingerprints,
                report: rep.clone(),
            };
            return (cache_entry, rep);
        }
        if first_failed.is_none() && rep.tier != CalculixProbeTier::NotFound {
            first_failed = Some(rep);
        }
    }

    let report = if let Some(mut failed) = first_failed {
        failed.candidate_paths_checked = checked;
        failed.diagnostics = diagnostics;
        failed
    } else {
        if let Some(ref ov) = env_override {
            diagnostics.push(format!(
                "HAINBUCH_CCX_BIN='{ov}' existiert nicht (Fail-Closed: kein stilles Ausweichen auf PATH)"
            ));
        }
        CalculixExecutionProbeReport {
            solver_name: "calculix".into(),
            tier: CalculixProbeTier::NotFound,
            status: SolverProbeStatus::NotFound,
            installed_and_verified: false,
            version_banner_compatible: false,
            execution_verified: false,
            binary_path: None,
            version_string: None,
            binary_fingerprint: None,
            minimal_solve_ms: None,
            candidate_paths_checked: checked,
            diagnostics,
        }
    };
    let cache_entry = CachedVerifiedCalculixProbe {
        env_override,
        candidate_fingerprints: fingerprints,
        report: report.clone(),
    };
    (cache_entry, report)
}

/// Authoritative, execution-verified CalculiX (`ccx`) detector with bounded minimal `C3D4` solve
/// verification and automatic SHA-256 content-fingerprint cache invalidation (canonical path +
/// size + mtime + SHA-256 + `HAINBUCH_CCX_BIN`).
///
/// NEVER reports `installed_and_verified = true`, `is_execution_verified() = true`, or
/// `is_runnable() = true` for a fake `ccx` binary that only prints `"This is Version 2.20"` on `-v`!
pub fn detect_calculix_solver_verified() -> CalculixExecutionProbeReport {
    let (env_override, candidates) = collect_calculix_candidates();
    let live_fps: Vec<(PathBuf, Option<CalculixBinaryContentFingerprint>)> = candidates
        .iter()
        .map(|c| {
            (
                c.clone(),
                compute_calculix_content_fingerprint(c, env_override.clone()),
            )
        })
        .collect();

    if let Ok(guard) = calculix_verified_probe_cache().lock() {
        if let Some(ref cached) = *guard {
            if cached.env_override == env_override {
                let prefix_matches = cached.candidate_fingerprints.len() <= live_fps.len()
                    && cached
                        .candidate_fingerprints
                        .iter()
                        .zip(live_fps.iter())
                        .all(|(a, b)| a == b)
                    && (cached.report.is_execution_verified()
                        || cached.candidate_fingerprints.len() == live_fps.len());
                if prefix_matches {
                    return cached.report.clone();
                }
            }
        }
    }

    let (cache_entry, report) = detect_calculix_solver_verified_uncached();
    if let Ok(mut guard) = calculix_verified_probe_cache().lock() {
        *guard = Some(cache_entry);
    }
    report
}

/// Explicitly clears ALL CalculiX probe caches (verified + banner) and executes a fresh bounded
/// minimal-solve verification probe.
pub fn refresh_calculix_solver_verified() -> CalculixExecutionProbeReport {
    if let Ok(mut guard) = calculix_verified_probe_cache().lock() {
        *guard = None;
    }
    if let Ok(mut guard) = calculix_probe_cache().lock() {
        *guard = None;
    }
    let (cache_entry, report) = detect_calculix_solver_verified_uncached();
    if let Ok(mut guard) = calculix_verified_probe_cache().lock() {
        *guard = Some(cache_entry);
    }
    report
}

/// Returns a [`SolverProbeReport`] backed by [`detect_calculix_solver_verified`] (`status` is
/// [`SolverProbeStatus::VerifiedMinimalExecution`] ONLY when minimal `C3D4` execution succeeded,
/// and [`SolverProbeStatus::LocatedNotRunnable`] for fake binaries that fail solve execution).
pub fn probe_calculix_solver_verified() -> SolverProbeReport {
    detect_calculix_solver_verified().to_solver_probe_report()
}

/// Locates an execution-verified CalculiX (`ccx`) solver binary via
/// [`detect_calculix_solver_verified`]. Fails closed (`None`) for missing binaries, non-executable
/// files, version-only fake scripts, impostors, corrupt binaries, or timeouts.
pub fn find_verified_calculix_binary() -> Option<PathBuf> {
    detect_calculix_solver_verified()
        .executable_path()
        .map(Path::to_path_buf)
}

/// Locates a genuinely execution-verified (`>= 2.15` + minimal `C3D4` solve verified) CalculiX
/// (`ccx`) solver binary with automatic SHA-256 content-fingerprint cache invalidation.
/// Fails closed (`None`) for non-executable files, version-only fake scripts, stubs, impostors,
/// corrupt binaries, or timeouts.
pub fn find_calculix_binary() -> Option<PathBuf> {
    find_verified_calculix_binary()
}

/// Executes CalculiX (`ccx -i <job_stem>`) on `inp_path` with a wall-clock timeout and parses
/// displacements, radial TIR, Von Mises stress, contact pressure, and gap opening from `.frd`/`.dat`.
pub fn run_calculix_solver(
    inp_path: &Path,
    timeout_secs: u64,
) -> Result<CalculixSolveResult, CoreError> {
    run_calculix_solver_with_context(inp_path, timeout_secs, &crate::job::JobContext::new())
}

/// Executes CalculiX (`ccx`) with cooperative [`crate::job::JobContext`] cancellation and process-group
/// termination so cancelled or timed-out jobs leave zero lingering `ccx` processes.
pub fn run_calculix_solver_with_context(
    inp_path: &Path,
    timeout_secs: u64,
    ctx: &crate::job::JobContext,
) -> Result<CalculixSolveResult, CoreError> {
    if let Err(je) = ctx.check() {
        return Err(CoreError::InvalidDocument(format!("CalculiX {je}")));
    }
    if !inp_path.is_file() {
        return Err(CoreError::InvalidDocument(format!(
            "CalculiX .inp Datei nicht gefunden: {}",
            inp_path.display()
        )));
    }
    let ccx_bin = match detect_calculix_solver_verified().status {
        SolverProbeStatus::VerifiedMinimalExecution { path, .. } => path,
        SolverProbeStatus::RunnableVersionCompatible { path, .. } => {
            return Err(CoreError::InvalidDocument(format!(
                "CalculiX (ccx) unter '{}' wurde nur per Versionsbanner erkannt, aber nicht per Minimal-Solve verifiziert.",
                path.display()
            )));
        }
        SolverProbeStatus::LocatedNotRunnable { path, reason } => {
            return Err(CoreError::InvalidDocument(format!(
                "CalculiX (ccx) gefunden unter '{}', aber Ausfuehrungsprobe fehlgeschlagen/inkompatibel: {reason}",
                path.display()
            )));
        }
        SolverProbeStatus::NotFound => {
            return Err(CoreError::InvalidDocument(
                "CalculiX (ccx) Binary nicht gefunden. Bitte installieren (z. B. `brew install calculix-ccx` oder `HAINBUCH_CCX_BIN` setzen)."
                    .into(),
            ));
        }
    };

    let job_stem = inp_path
        .file_stem()
        .and_then(|s| s.to_str())
        .ok_or_else(|| CoreError::InvalidDocument("Ungueltiger .inp Dateiname".into()))?
        .to_string();
    let work_dir = inp_path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));

    // Remove stale solver output artifacts before spawning `ccx` so a failed/aborted run can
    // NEVER silently parse and return results from an earlier run of the same job_stem.
    for ext in ["frd", "dat", "sta", "cvg"] {
        let stale = work_dir.join(format!("{job_stem}.{ext}"));
        if stale.is_file() {
            let _ = std::fs::remove_file(&stale);
        }
    }

    let t0 = Instant::now();
    let timeout = Duration::from_secs(timeout_secs.clamp(5, 3600));
    const MAX_CCX_PIPE_BYTES: u64 = 4 * 1024 * 1024;

    let mut cmd = Command::new(&ccx_bin);
    cmd.arg("-i")
        .arg(&job_stem)
        .current_dir(work_dir)
        // SPOOLES unsymmetric frictional contact solver has a known MT race condition on ARM64
        // (`SubMtx_denseInfo bad type`); keep equation solver single-threaded for deterministic solves.
        .env("OMP_NUM_THREADS", "1")
        .env("CCX_NPROC_EQUATION_SOLVER", "1")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        cmd.process_group(0);
    }
    let mut child = cmd.spawn().map_err(|e| {
        CoreError::InvalidDocument(format!(
            "CalculiX-Subprozess '{}' konnte nicht gestartet werden: {e}",
            ccx_bin.display()
        ))
    })?;
    let child_pid = child.id();

    let stdout_handle = child.stdout.take().map(|pipe| {
        std::thread::spawn(move || read_ccx_pipe_tail_and_diags(pipe, MAX_CCX_PIPE_BYTES as usize))
    });
    let stderr_handle = child.stderr.take().map(|pipe| {
        std::thread::spawn(move || read_ccx_pipe_tail_and_diags(pipe, MAX_CCX_PIPE_BYTES as usize))
    });

    let deadline = Instant::now() + timeout;
    let status = loop {
        match child.try_wait() {
            Ok(Some(st)) => break st,
            Ok(None) => {
                if let Err(je) = ctx.check() {
                    crate::job::terminate_child_process_tree(&mut child, child_pid);
                    if let Some(h) = stdout_handle {
                        let _ = h.join();
                    }
                    if let Some(h) = stderr_handle {
                        let _ = h.join();
                    }
                    return Err(CoreError::InvalidDocument(format!(
                        "CalculiX abgebrochen ({je}) - Subprozess beendet"
                    )));
                }
                let now = Instant::now();
                if now >= deadline {
                    crate::job::terminate_child_process_tree(&mut child, child_pid);
                    if let Some(h) = stdout_handle {
                        let _ = h.join();
                    }
                    if let Some(h) = stderr_handle {
                        let _ = h.join();
                    }
                    return Err(CoreError::InvalidDocument(format!(
                        "CalculiX Timeout nach {} s - Subprozess wurde abgebrochen",
                        timeout.as_secs()
                    )));
                }
                let remaining = deadline.saturating_duration_since(now);
                std::thread::sleep(remaining.min(Duration::from_millis(20)));
            }
            Err(e) => {
                crate::job::terminate_child_process_tree(&mut child, child_pid);
                if let Some(h) = stdout_handle {
                    let _ = h.join();
                }
                if let Some(h) = stderr_handle {
                    let _ = h.join();
                }
                return Err(CoreError::InvalidDocument(format!(
                    "Fehler beim Warten auf CalculiX: {e}"
                )));
            }
        }
    };

    let elapsed_s = t0.elapsed().as_secs_f64();
    let (stdout_bytes, stdout_diags, stdout_has_error) = stdout_handle
        .and_then(|h| h.join().ok())
        .unwrap_or_default();
    let (stderr_bytes, stderr_diags, stderr_has_error) = stderr_handle
        .and_then(|h| h.join().ok())
        .unwrap_or_default();
    let stdout_str = String::from_utf8_lossy(&stdout_bytes).to_string();
    let stderr_str = String::from_utf8_lossy(&stderr_bytes).to_string();

    let exit_code = status.code().unwrap_or(-1);
    let mut warnings: Vec<String> = Vec::new();
    for line in stdout_diags.into_iter().chain(stderr_diags) {
        if warnings.len() < 40 {
            warnings.push(line);
        }
    }

    let frd_candidate = work_dir.join(format!("{job_stem}.frd"));
    let dat_candidate = work_dir.join(format!("{job_stem}.dat"));
    let frd_path = frd_candidate
        .is_file()
        .then(|| frd_candidate.to_string_lossy().to_string());
    let dat_path = dat_candidate
        .is_file()
        .then(|| dat_candidate.to_string_lossy().to_string());

    let mut summary = if let Some(ref fp) = frd_path {
        let frd_text = std::fs::read_to_string(fp).unwrap_or_default();
        parse_calculix_frd(&frd_text)
    } else {
        CalculixFrdSummary::default()
    };

    if summary.max_displacement_mm <= 0.0 {
        if let Some(ref dp) = dat_path {
            if let Ok(dat_text) = std::fs::read_to_string(dp) {
                let dat_max = parse_calculix_dat_max_disp(&dat_text);
                if dat_max > summary.max_displacement_mm {
                    summary.max_displacement_mm = dat_max;
                }
            }
        }
    }

    let stdout_lower = stdout_str.to_ascii_lowercase();
    let stderr_lower = stderr_str.to_ascii_lowercase();
    let has_fatal_error = stdout_has_error
        || stderr_has_error
        || stdout_lower.contains("*error")
        || stderr_lower.contains("*error")
        || stdout_lower.contains("too many cutbacks")
        || stdout_lower.contains("increment size smaller than minimum");
    let converged = exit_code == 0
        && !has_fatal_error
        && stdout_lower.contains("job finished")
        && (frd_path.is_some() || dat_path.is_some());

    Ok(CalculixSolveResult {
        solver_binary: ccx_bin.to_string_lossy().to_string(),
        exit_code,
        converged,
        elapsed_s,
        node_count: summary.node_count,
        element_count: summary.element_count,
        max_displacement_mm: summary.max_displacement_mm,
        max_radial_tir_um: summary.max_radial_tir_um,
        max_von_mises_mpa: summary.max_von_mises_mpa,
        max_contact_pressure_mpa: summary.max_contact_pressure_mpa,
        max_gap_opening_um: summary.max_gap_opening_um,
        warnings,
        stdout_tail: tail_lines(&stdout_str, 40),
        stderr_tail: tail_lines(&stderr_str, 20),
        inp_path: inp_path.to_string_lossy().to_string(),
        frd_path,
        dat_path,
    })
}

fn read_ccx_pipe_tail_and_diags<R: Read>(
    mut pipe: R,
    max_bytes: usize,
) -> (Vec<u8>, Vec<String>, bool) {
    let mut ring = std::collections::VecDeque::with_capacity(max_bytes.min(64 * 1024));
    let mut diags: Vec<String> = Vec::new();
    let mut has_error = false;
    let mut line_buf: Vec<u8> = Vec::with_capacity(256);
    let mut chunk = [0u8; 8192];

    let mut scan_line = |raw: &[u8]| {
        let s = String::from_utf8_lossy(raw);
        let trimmed = s.trim();
        if trimmed.is_empty() {
            return;
        }
        let up = trimmed.to_ascii_uppercase();
        if up.contains("*ERROR")
            || up.contains("TOO MANY CUTBACKS")
            || up.contains("INCREMENT SIZE SMALLER THAN MINIMUM")
        {
            has_error = true;
        }
        if (up.contains("*WARNING") || up.contains("*ERROR")) && diags.len() < 40 {
            diags.push(trimmed.to_string());
        }
    };

    while let Ok(n) = pipe.read(&mut chunk) {
        if n == 0 {
            break;
        }
        let slice = &chunk[..n];
        for &b in slice {
            if b == b'\n' {
                scan_line(&line_buf);
                line_buf.clear();
            } else if line_buf.len() < 1024 {
                line_buf.push(b);
            }
        }
        if max_bytes > 0 {
            if n >= max_bytes {
                ring.clear();
                ring.extend(&slice[n - max_bytes..]);
            } else {
                let overflow = (ring.len() + n).saturating_sub(max_bytes);
                if overflow > 0 {
                    ring.drain(..overflow);
                }
                ring.extend(slice);
            }
        }
    }
    if !line_buf.is_empty() {
        scan_line(&line_buf);
    }
    (ring.into_iter().collect(), diags, has_error)
}

/// Parses a CalculiX ASCII `.frd` results file, handling both fixed-width FORTRAN format
/// (with touching negative numbers) and whitespace-separated columns, extracting peak displacement,
/// radial TIR (`µm`), Von Mises stress (`MPa`), contact pressure (`MPa`), and gap opening (`µm`).
pub fn parse_calculix_frd(frd_text: &str) -> CalculixFrdSummary {
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum FrdBlock {
        None,
        Nodes,
        Elements,
        Disp,
        Stress,
        Contact,
    }

    let mut block = FrdBlock::None;
    let mut node_coords: HashMap<usize, [f64; 3]> = HashMap::new();
    let mut element_count = 0usize;
    let mut max_disp_mm = 0.0_f64;
    let mut max_tir_um = 0.0_f64;
    let mut max_vm_mpa = 0.0_f64;
    let mut max_cpress_mpa = 0.0_f64;
    let mut max_copen_um = 0.0_f64;

    let mut step_disps: Vec<(usize, [f64; 3])> = Vec::new();

    let flush_disp_step = |step_disps: &mut Vec<(usize, [f64; 3])>,
                           node_coords: &HashMap<usize, [f64; 3]>,
                           max_tir_um: &mut f64| {
        if step_disps.is_empty() {
            return;
        }
        let (cx, cz) = if !node_coords.is_empty() {
            let n = node_coords.len() as f64;
            let sx: f64 = node_coords.values().map(|p| p[0]).sum();
            let sz: f64 = node_coords.values().map(|p| p[2]).sum();
            (sx / n, sz / n)
        } else {
            (0.0, 0.0)
        };

        let mut min_ur = f64::INFINITY;
        let mut max_ur = f64::NEG_INFINITY;
        for &(nid, u) in step_disps.iter() {
            let ur = if let Some(&p) = node_coords.get(&nid) {
                let rx = p[0] - cx;
                let rz = p[2] - cz;
                let r = rx.hypot(rz);
                if r > 1e-6 {
                    (u[0] * rx + u[2] * rz) / r
                } else {
                    u[0].hypot(u[2])
                }
            } else {
                u[0].hypot(u[2])
            };
            if ur.is_finite() {
                min_ur = min_ur.min(ur);
                max_ur = max_ur.max(ur);
            }
        }
        if min_ur.is_finite() && max_ur.is_finite() {
            let tir_um = ((max_ur - min_ur).max(0.0)) * 1000.0;
            if tir_um > *max_tir_um {
                *max_tir_um = tir_um;
            }
        }
        step_disps.clear();
    };

    for line in frd_text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if trimmed.starts_with("-3") {
            if block == FrdBlock::Disp {
                flush_disp_step(&mut step_disps, &node_coords, &mut max_tir_um);
            }
            block = FrdBlock::None;
            continue;
        }
        if trimmed.starts_with("2C") {
            block = FrdBlock::Nodes;
            continue;
        }
        if trimmed.starts_with("3C") {
            block = FrdBlock::Elements;
            continue;
        }
        if trimmed.starts_with("-4") {
            if block == FrdBlock::Disp {
                flush_disp_step(&mut step_disps, &node_coords, &mut max_tir_um);
            }
            let up = trimmed.to_ascii_uppercase();
            if up.contains("DISP") {
                block = FrdBlock::Disp;
            } else if up.contains("STRESS") {
                block = FrdBlock::Stress;
            } else if up.contains("CONTACT") {
                block = FrdBlock::Contact;
            } else {
                block = FrdBlock::None;
            }
            continue;
        }

        if !trimmed.starts_with("-1") {
            continue;
        }

        match block {
            FrdBlock::Nodes => {
                if let Some((nid, vals)) = parse_frd_data_line(line) {
                    if vals.len() >= 3 {
                        node_coords.insert(nid, [vals[0], vals[1], vals[2]]);
                    }
                }
            }
            FrdBlock::Elements => {
                element_count += 1;
            }
            FrdBlock::Disp => {
                if let Some((nid, vals)) = parse_frd_data_line(line) {
                    if vals.len() >= 3 {
                        let mag =
                            (vals[0] * vals[0] + vals[1] * vals[1] + vals[2] * vals[2]).sqrt();
                        if mag.is_finite() && mag > max_disp_mm {
                            max_disp_mm = mag;
                        }
                        step_disps.push((nid, [vals[0], vals[1], vals[2]]));
                    }
                }
            }
            FrdBlock::Stress => {
                if let Some((_nid, vals)) = parse_frd_data_line(line) {
                    if vals.len() >= 6 {
                        let (sxx, syy, szz, sxy, syz, szx) =
                            (vals[0], vals[1], vals[2], vals[3], vals[4], vals[5]);
                        let vm = (0.5
                            * ((sxx - syy).powi(2)
                                + (syy - szz).powi(2)
                                + (szz - sxx).powi(2)
                                + 6.0 * (sxy * sxy + syz * syz + szx * szx)))
                            .sqrt();
                        if vm.is_finite() && vm > max_vm_mpa {
                            max_vm_mpa = vm;
                        }
                    }
                }
            }
            FrdBlock::Contact => {
                if let Some((_nid, vals)) = parse_frd_data_line(line) {
                    if !vals.is_empty() {
                        let copen_um = vals[0].max(0.0) * 1000.0;
                        if copen_um.is_finite() && copen_um > max_copen_um {
                            max_copen_um = copen_um;
                        }
                    }
                    if vals.len() >= 4 {
                        let cpress = vals[3].max(0.0);
                        if cpress.is_finite() && cpress > max_cpress_mpa {
                            max_cpress_mpa = cpress;
                        }
                    }
                }
            }
            FrdBlock::None => {}
        }
    }

    if block == FrdBlock::Disp {
        flush_disp_step(&mut step_disps, &node_coords, &mut max_tir_um);
    }

    CalculixFrdSummary {
        node_count: node_coords.len(),
        element_count,
        max_displacement_mm: max_disp_mm,
        max_radial_tir_um: max_tir_um,
        max_von_mises_mpa: max_vm_mpa,
        max_contact_pressure_mpa: max_cpress_mpa,
        max_gap_opening_um: max_copen_um,
    }
}

/// Extracts exact 1-based nodal displacement vectors `[ux, uy, uz]` (mm) from the final `DISP`
/// block of a CalculiX ASCII `.frd` result file for exact apples-to-apples node-by-node
/// comparison (identical tip probes, identical Clapeyron strain energy `0.5 * f^T * u`).
pub fn parse_calculix_frd_nodal_displacements(frd_text: &str) -> HashMap<usize, [f64; 3]> {
    let mut in_disp = false;
    let mut current: HashMap<usize, [f64; 3]> = HashMap::new();
    let mut latest: HashMap<usize, [f64; 3]> = HashMap::new();
    for line in frd_text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if trimmed.starts_with("-3") {
            if in_disp && !current.is_empty() {
                latest = std::mem::take(&mut current);
            }
            in_disp = false;
            continue;
        }
        if trimmed.starts_with("-4") {
            if in_disp && !current.is_empty() {
                latest = std::mem::take(&mut current);
            }
            in_disp = trimmed.to_ascii_uppercase().contains("DISP");
            continue;
        }
        if in_disp && trimmed.starts_with("-1") {
            if let Some((nid, vals)) = parse_frd_data_line(line) {
                if vals.len() >= 3
                    && vals[0].is_finite()
                    && vals[1].is_finite()
                    && vals[2].is_finite()
                {
                    current.insert(nid, [vals[0], vals[1], vals[2]]);
                }
            }
        }
    }
    if in_disp && !current.is_empty() {
        latest = current;
    }
    latest
}

/// Extracts the total support reaction force vector `[RFx, RFy, RFz]` (N) from a CalculiX `.dat`
/// file generated with `*NODE PRINT, NSET=..., TOTALS=ONLY / RF`.
pub fn parse_calculix_dat_total_reaction_force(dat_text: &str) -> Option<[f64; 3]> {
    let mut expect_total_row = false;
    let mut latest: Option<[f64; 3]> = None;
    for line in dat_text.lines() {
        let lower = line.to_ascii_lowercase();
        if lower.contains("total force (fx,fy,fz)") {
            expect_total_row = true;
            continue;
        }
        if expect_total_row {
            let nums: Vec<f64> = line
                .split_whitespace()
                .filter_map(|tok| tok.parse::<f64>().ok())
                .filter(|v| v.is_finite())
                .collect();
            if nums.len() >= 3 {
                latest = Some([nums[0], nums[1], nums[2]]);
                expect_total_row = false;
            }
        }
    }
    latest
}

/// Parses CalculiX's own reported `Total CalculiX Time: <seconds>` from stdout (if emitted).
pub fn parse_calculix_stdout_total_time_s(stdout_text: &str) -> Option<f64> {
    for line in stdout_text.lines().rev() {
        let lower = line.to_ascii_lowercase();
        if let Some(pos) = lower.find("total calculix time:") {
            let tail = &line[pos + "total calculix time:".len()..];
            if let Some(tok) = tail.split_whitespace().next() {
                if let Ok(sec) = tok.parse::<f64>() {
                    if sec.is_finite() && sec >= 0.0 {
                        return Some(sec);
                    }
                }
            }
        }
    }
    None
}

/// Extracts `(node_id, values)` from a CalculiX `.frd` ` -1` data line, supporting both packed
/// fixed-width FORTRAN scientific numbers (no whitespace before `-`) and whitespace-delimited lines.
fn parse_frd_data_line(line: &str) -> Option<(usize, Vec<f64>)> {
    let trimmed_start = line.trim_start();
    let rest_after_tag = trimmed_start.strip_prefix("-1")?;
    let bytes = rest_after_tag.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    let id_start = i;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        i += 1;
    }
    if i == id_start {
        return None;
    }
    let node_id = rest_after_tag[id_start..i].parse::<usize>().ok()?;
    let tail = &rest_after_tag[i..];

    let mut vals = Vec::with_capacity(6);
    let tb = tail.as_bytes();
    let mut p = 0usize;
    while p < tb.len() {
        while p < tb.len() && tb[p].is_ascii_whitespace() {
            p += 1;
        }
        if p >= tb.len() {
            break;
        }
        let start = p;
        if tb[p] == b'+' || tb[p] == b'-' {
            p += 1;
        }
        let mut has_digit = false;
        while p < tb.len() && tb[p].is_ascii_digit() {
            has_digit = true;
            p += 1;
        }
        if p < tb.len() && tb[p] == b'.' {
            p += 1;
            while p < tb.len() && tb[p].is_ascii_digit() {
                has_digit = true;
                p += 1;
            }
        }
        if !has_digit {
            // Reject corrupted FORTRAN/non-finite tokens (`NaN`, `Inf`, `****`) instead of
            // skipping bytes and silently left-shifting all subsequent result columns.
            return None;
        }
        if p < tb.len() && matches!(tb[p], b'e' | b'E' | b'd' | b'D') {
            let exp_mark = p;
            p += 1;
            if p < tb.len() && (tb[p] == b'+' || tb[p] == b'-') {
                p += 1;
            }
            let exp_digits_start = p;
            while p < tb.len() && tb[p].is_ascii_digit() {
                p += 1;
            }
            if p == exp_digits_start {
                p = exp_mark;
            }
        }
        let tok = &tail[start..p];
        let parsed = if tok.contains('D') || tok.contains('d') {
            tok.replace(['D', 'd'], "e").parse::<f64>()
        } else {
            tok.parse::<f64>()
        };
        match parsed {
            Ok(v) if v.is_finite() => vals.push(v),
            _ => return None,
        }
    }
    Some((node_id, vals))
}

fn parse_calculix_dat_max_disp(dat_text: &str) -> f64 {
    let mut in_disp = false;
    let mut max_d = 0.0_f64;
    for line in dat_text.lines() {
        let low = line.to_ascii_lowercase();
        if low.contains("displacements") {
            in_disp = true;
            continue;
        }
        if in_disp {
            let parts: Vec<&str> = line.split_whitespace().collect();
            if parts.len() == 4 {
                if let (Ok(_nid), Ok(ux), Ok(uy), Ok(uz)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<f64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                ) {
                    let mag = (ux * ux + uy * uy + uz * uz).sqrt();
                    if mag.is_finite() && mag > max_d {
                        max_d = mag;
                    }
                }
            } else if !parts.is_empty() && parts[0].starts_with("stresses") {
                in_disp = false;
            }
        }
    }
    max_d
}

fn tail_lines(text: &str, max_lines: usize) -> String {
    let lines: Vec<&str> = text.lines().collect();
    if lines.len() <= max_lines {
        text.trim().to_string()
    } else {
        lines[lines.len() - max_lines..].join("\n")
    }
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

    let inside = solid.classify_points_in_solid(&centers);
    if !inside.iter().any(|&v| v) {
        return Err(CoreError::InvalidDocument(format!(
            "Voxel-Fallback ({nx}x{ny}x{nz}) fand keine inneren Festkoerperzellen fuer das Bauteil; bitte Gmsh installieren oder grid_resolution erhoehen."
        )));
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
        assert!(rep.bolt_pretension_sections >= 1);
        assert!(rep.file_size_bytes > 500);
        let text = std::fs::read_to_string(&tmp_flange).expect("read flange inp");
        let _ = std::fs::remove_file(&tmp_flange);
        for card in [
            "*HEADING",
            "*NODE",
            "*ELEMENT, TYPE=C3D4",
            "*ELEMENT, TYPE=B31",
            "*BEAM SECTION",
            "*MATERIAL",
            "*ELASTIC",
            "*DENSITY",
            "*SOLID SECTION",
            "*SURFACE, TYPE=ELEMENT, NAME=SURF_CONE",
            "*PRE-TENSION SECTION",
            "*BOUNDARY",
            "*STEP, NLGEOM",
            "CENTRIF",
            "*NODE PRINT",
            "*END STEP",
        ] {
            assert!(text.contains(card), "missing CalculiX card '{card}'");
        }
        assert!(
            !text.contains("TYPE=NODE"),
            "single-part deck must never emit invalid TYPE=NODE surfaces"
        );
        assert!(
            !text.contains("*CONTACT PAIR"),
            "single-part deck must not emit fake self-contact *CONTACT PAIR"
        );
        let errs = validate_calculix_inp(&text);
        assert!(
            errs.is_empty(),
            "single-part flange deck failed validation: {:?}",
            errs
        );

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
            assert!(chuck_txt.contains("*ELEMENT, TYPE=B31"));
            assert!(chuck_txt.contains("*PRE-TENSION SECTION"));
            assert!(chuck_txt.contains("*SURFACE, TYPE=ELEMENT"));
            assert!(chuck_txt.contains("CENTRIF"));
            assert!(
                validate_calculix_inp(&chuck_txt).is_empty(),
                "example chuck deck failed validation"
            );
            let def_rep = chuck_rep.defeature_report.expect("defeature report");
            assert!(
                !def_rep.suppressed_feature_ids.is_empty(),
                "expected auto-defeaturing to simplify non-functional features on example chuck"
            );
        }
    }

    #[test]
    fn calculix_single_and_multibody_decks_pass_strict_validator() {
        let tmp_dir =
            std::env::temp_dir().join(format!("hainbuch_ccx_v13_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();

        let lc = ScanLoadCase::default();
        let cfg = CalculixExportConfig {
            grid_resolution: 5,
            ..CalculixExportConfig::default()
        };

        // 1. Single-part deck (sample Hainbuch flange)
        let doc = PartDocument::sample_hainbuch_flange();
        let single_inp = tmp_dir.join("flange_single.inp");
        let rep_single =
            export_calculix_inp(&doc, &lc, &cfg, &single_inp).expect("export single inp");
        assert!(rep_single.bolt_pretension_sections >= 1);
        let single_text = std::fs::read_to_string(&single_inp).expect("read single inp");
        let single_errs = validate_calculix_inp(&single_text);
        assert!(
            single_errs.is_empty(),
            "single-part deck validation errors: {:?}",
            single_errs
        );
        assert!(!single_text.contains("TYPE=NODE"));
        assert!(single_text.contains("*SURFACE, TYPE=ELEMENT, NAME=SURF_CONE"));
        assert!(single_text.contains("*ELEMENT, TYPE=B31"));
        assert!(single_text.contains("*PRE-TENSION SECTION, ELEMENT="));

        // 2. Multi-body assembly deck (sample Hainbuch chuck assembly)
        let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        let asm_inp = tmp_dir.join("chuck_multibody.inp");
        let rep_asm = export_assembly_calculix_inp(&asm, &lc, &cfg, &asm_inp)
            .expect("export multibody assembly inp");
        assert!(rep_asm.node_count > rep_single.node_count / 2);
        assert!(rep_asm.element_count >= 10);
        let asm_text = std::fs::read_to_string(&asm_inp).expect("read assembly inp");
        let asm_errs = validate_calculix_inp(&asm_text);
        assert!(
            asm_errs.is_empty(),
            "multi-body assembly deck validation errors: {:?}",
            asm_errs
        );
        assert!(!asm_text.contains("TYPE=NODE"));
        assert!(asm_text.contains("*SURFACE, TYPE=ELEMENT, NAME=SURF_MASTER_1"));
        assert!(asm_text.contains("*SURFACE, TYPE=ELEMENT, NAME=SURF_SLAVE_2"));
        assert!(asm_text
            .contains("*CONTACT PAIR, INTERACTION=INT_CONE_CONTACT, TYPE=SURFACE TO SURFACE"));
        assert!(asm_text.contains(", 1.0E4"));
        assert!(asm_text.contains("*CONTACT FILE"));

        // 3. Negative validator test: ensure old buggy patterns are caught!
        let bad_deck = "*NODE\n1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n\
                        *ELEMENT, TYPE=C3D4, ELSET=E1\n1,1,2,3,4\n\
                        *SURFACE, TYPE=NODE, NAME=S_BAD\n1\n\
                        *SURFACE INTERACTION, NAME=I1\n\
                        *FRICTION\n0.12\n\
                        *CONTACT PAIR, INTERACTION=I1, TYPE=NODE TO SURFACE\nS_BAD, S_BAD\n\
                        *PRE-TENSION SECTION, SURFACE=S_BAD, NODE=1\n0,1,0\n\
                        *STEP\n*END STEP\n";
        let bad_errs = validate_calculix_inp(bad_deck);
        assert!(
            bad_errs.len() >= 4,
            "validator should catch TYPE=NODE master, 1-arg *FRICTION, TYPE=NODE pretension, and missing boundary: {:?}",
            bad_errs
        );

        // 4. Live native CalculiX (`ccx`) execution on BOTH single-part and multi-body decks!
        if let Some(ccx_bin) =
            resolve_calculix_for_test("calculix_single_and_multibody_decks_pass_strict_validator")
                .unwrap_or_else(|e| panic!("{e}"))
        {
            eprintln!("Running live CalculiX solver at: {}", ccx_bin.display());

            let single_res =
                run_calculix_solver(&single_inp, 120).expect("live ccx single-part solve");
            eprintln!(
                "Single-part ccx result: exit={} converged={} elapsed={:.2}s max_disp={:.6}mm tir={:.3}um vm={:.2}MPa warnings={:?}",
                single_res.exit_code,
                single_res.converged,
                single_res.elapsed_s,
                single_res.max_displacement_mm,
                single_res.max_radial_tir_um,
                single_res.max_von_mises_mpa,
                single_res.warnings
            );
            assert_eq!(
                single_res.exit_code, 0,
                "single-part ccx failed!\nstdout:\n{}\nstderr:\n{}",
                single_res.stdout_tail, single_res.stderr_tail
            );
            assert!(
                single_res.converged,
                "single-part ccx did not converge!\nstdout:\n{}\nstderr:\n{}",
                single_res.stdout_tail, single_res.stderr_tail
            );
            assert!(
                single_res.max_displacement_mm > 0.0,
                "expected non-zero displacement from ccx"
            );
            assert!(
                single_res.max_von_mises_mpa > 0.0,
                "expected non-zero Von Mises stress from ccx"
            );

            let asm_res = run_calculix_solver(&asm_inp, 180).expect("live ccx multi-body solve");
            eprintln!(
                "Multi-body ccx result: exit={} converged={} elapsed={:.2}s max_disp={:.6}mm tir={:.3}um vm={:.2}MPa cpress={:.3}MPa gap={:.3}um warnings={:?}",
                asm_res.exit_code,
                asm_res.converged,
                asm_res.elapsed_s,
                asm_res.max_displacement_mm,
                asm_res.max_radial_tir_um,
                asm_res.max_von_mises_mpa,
                asm_res.max_contact_pressure_mpa,
                asm_res.max_gap_opening_um,
                asm_res.warnings
            );
            if !asm_res.converged {
                let head: String = asm_text.lines().take(25).collect::<Vec<_>>().join("\n");
                eprintln!("ASM INP HEAD:\n{head}");
                let contact_part: String = asm_text
                    .lines()
                    .filter(|l| {
                        l.starts_with('*')
                            || l.starts_with("** Body")
                            || l.starts_with("SURF_")
                            || l.starts_with("N_SLAVE")
                            || l.starts_with("N_SPINDLE")
                    })
                    .collect::<Vec<_>>()
                    .join("\n");
                eprintln!("ASM INP STRUCTURE:\n{contact_part}");
            }
            assert_eq!(
                asm_res.exit_code, 0,
                "multi-body ccx failed!\nstdout:\n{}\nstderr:\n{}",
                asm_res.stdout_tail, asm_res.stderr_tail
            );
            assert!(
                asm_res.converged,
                "multi-body ccx did not converge!\nstdout:\n{}\nstderr:\n{}",
                asm_res.stdout_tail, asm_res.stderr_tail
            );
            assert!(
                asm_res.max_displacement_mm > 0.0,
                "expected non-zero displacement from multi-body ccx"
            );
            assert!(
                asm_res.max_von_mises_mpa > 0.0,
                "expected non-zero Von Mises stress from multi-body ccx"
            );
        }

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn parse_calculix_frd_extracts_disp_von_mises_and_contact() {
        // Realistic CalculiX ASCII .frd fixture including packed FORTRAN negative numbers without spaces
        let frd_fixture = "\
    1Cfixture
    2C                  4                                     1
 -1         1 5.00000E+01 0.00000E+00 0.00000E+00
 -1         2-5.00000E+01 0.00000E+00 0.00000E+00
 -1         3 0.00000E+00 0.00000E+00 5.00000E+01
 -1         4 0.00000E+00 0.00000E+00-5.00000E+01
 -3
    3C                  1                                     1
 -1         1    3    0    0
 -2         1         2         3         4
 -3
    1PSTEP                  1
  100CL  101 1.000000000         4                     0    1
 -4  DISP        4    1
 -5  D1          1    2    1    0
 -5  D2          1    2    2    0
 -5  D3          1    2    3    0
 -5  ALL         1    2    0    0    1ALL
 -1         1 1.20000E-02-3.00000E-03 0.00000E+00
 -1         2-4.00000E-03-3.00000E-03 0.00000E+00
 -1         3 0.00000E+00-3.00000E-03 8.00000E-03
 -1         4 0.00000E+00-3.00000E-03 2.00000E-03
 -3
  100CL  101 1.000000000         4                     0    1
 -4  STRESS      6    1
 -5  SXX         1    4    1    1
 -5  SYY         1    4    2    2
 -5  SZZ         1    4    3    3
 -5  SXY         1    4    1    2
 -5  SYZ         1    4    2    3
 -5  SZX         1    4    3    1
 -1         1 1.00000E+02 0.00000E+00 0.00000E+00 0.00000E+00 0.00000E+00 0.00000E+00
 -1         2 2.50000E+02-5.00000E+01 5.00000E+01 3.00000E+01-1.00000E+01 2.00000E+01
 -3
  100CL  101 1.000000000         2                     0    1
 -4  CONTACT     6    1
 -5  COPEN       1    4    1    1
 -5  CSLIP1      1    4    2    2
 -5  CSLIP2      1    4    3    3
 -5  CPRESS      1    4    1    2
 -5  CSHEAR1     1    4    2    3
 -5  CSHEAR2     1    4    3    1
 -1         1 0.00000E+00 1.00000E-04-2.00000E-04 8.75000E+01 1.05000E+01-4.00000E+00
 -1         2 3.50000E-03 0.00000E+00 0.00000E+00 0.00000E+00 0.00000E+00 0.00000E+00
 -3
";
        let sum = parse_calculix_frd(frd_fixture);
        assert_eq!(sum.node_count, 4);
        assert_eq!(sum.element_count, 1);
        // Node 1 magnitude = sqrt(0.012^2 + 0.003^2) = 0.0123693... mm
        assert!((sum.max_displacement_mm - (0.012_f64.hypot(0.003))).abs() < 1e-6);
        // Radial disps: node1=+0.012, node2=+0.004, node3=+0.008, node4=-0.002 -> TIR = (0.012 - (-0.002))*1000 = 14.0 um
        assert!((sum.max_radial_tir_um - 14.0).abs() < 1e-4);
        // Node 2 Von Mises: sqrt(0.5*((250+50)^2 + (-50-50)^2 + (50-250)^2 + 6*(900+100+400))) = sqrt(0.5*(90000+10000+40000+8400)) = sqrt(74200) = 272.39677 MPa
        let expected_vm = (0.5_f64
            * (300.0_f64.powi(2)
                + (-100.0_f64).powi(2)
                + (-200.0_f64).powi(2)
                + 6.0 * (900.0 + 100.0 + 400.0)))
            .sqrt();
        assert!((sum.max_von_mises_mpa - expected_vm).abs() < 1e-3);
        assert!((sum.max_contact_pressure_mpa - 87.5).abs() < 1e-3);
        assert!((sum.max_gap_opening_um - 3.5).abs() < 1e-3);
    }

    #[test]
    fn infer_scan_params_from_example_chuck_assembly_and_run_scan() {
        let asm_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm");
        assert!(
            asm_path.is_file(),
            "Required example assembly fixture missing at {} — missing fixtures must fail loudly",
            asm_path.display()
        );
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

    #[test]
    fn vdi2230_gap_includes_one_minus_phi_and_step2_preserves_draw_and_locks_bolts() {
        // 1. Exact VDI 2230 post-lift-off gap: g = (F_ext - F_sep) / k_s = -f_res / ((1 - phi) * k_s)
        let mut lc = ScanLoadCase {
            radial_cutting_force_n: 0.0,
            axial_cutting_force_n: 20_000.0, // 5000 N/bolt across 4 bolts
            ..ScanLoadCase::default()
        };
        lc.bolts = vec![BoltPreloadSpec {
            name: "TestRing".into(),
            bolt_size_label: "M10".into(),
            bolt_count: 4,
            bolt_circle_dia_mm: 100.0,
            preload_per_bolt_n: 2_000.0,
            bolt_stiffness_n_per_mm: 200_000.0,
            flange_stiffness_n_per_mm: 200_000.0, // phi = 0.5 -> F_sep = 4000 N -> excess = 1000 N -> g = 5.0 um
            ..BoltPreloadSpec::default()
        }];
        let (sf, gap_um) = evaluate_bolted_joint_gap(&lc);
        assert!((sf - 0.8).abs() < 1e-6, "expected SF=0.8, got {sf}");
        assert!(
            (gap_um - 5.0).abs() < 1e-4,
            "expected VDI 2230 gap = 5.0 um (not 2.5 um), got {gap_um}"
        );

        // 2. NaN cone_half_angle_deg must not propagate NaN into wear work
        let nan_lc = ScanLoadCase {
            cone_half_angle_deg: f64::NAN,
            ..ScanLoadCase::default()
        };
        let nan_rep = run_assembly_tolerance_scan("NaN_Guard", &nan_lc, &[], 32);
        assert!(nan_rep.cone_wear_work_mj_per_cycle.is_finite());
        assert!(nan_rep.elastic_p99_runout_um.is_finite());

        // 3. Multi-ring distinct bolt diameters + Step 2 *BOUNDARY, FIXED + *CLOAD, OP=NEW + NSET=NALL
        let multi_bolt_lc = ScanLoadCase {
            bolts: vec![
                BoltPreloadSpec {
                    bolt_size_label: "M10".into(),
                    bolt_count: 3,
                    ..BoltPreloadSpec::default()
                },
                BoltPreloadSpec {
                    name: "M8_Ring".into(),
                    bolt_size_label: "M8".into(),
                    bolt_count: 3,
                    bolt_circle_dia_mm: 80.0,
                    preload_per_bolt_n: 12_000.0,
                    ..BoltPreloadSpec::default()
                },
            ],
            ..ScanLoadCase::default()
        };
        let doc = PartDocument::sample_hainbuch_flange();
        let cfg = CalculixExportConfig {
            grid_resolution: 5,
            ..CalculixExportConfig::default()
        };
        let tmp =
            std::env::temp_dir().join(format!("hainbuch_ccx_step2_reg_{}.inp", std::process::id()));
        export_calculix_inp(&doc, &multi_bolt_lc, &cfg, &tmp).expect("export multi-bolt inp");
        let txt = std::fs::read_to_string(&tmp).unwrap();
        let _ = std::fs::remove_file(&tmp);
        assert!(txt.contains("ELSET=E_BOLTS_G1"));
        assert!(txt.contains("ELSET=E_BOLTS_G2"));
        assert!(txt.contains("*BOUNDARY, FIXED\nN_PRETENSION_CTRL, 1, 1"));
        assert!(txt.contains("*CLOAD, OP=NEW"));
        assert!(txt.contains("*NODE FILE, NSET=NALL"));
        assert!(
            validate_calculix_inp(&txt).is_empty(),
            "multi-bolt deck failed validation: {:?}",
            validate_calculix_inp(&txt)
        );

        // 4. Validator MUST reject invalid C3D4 face S5 and unknown *ELEMENT types
        let bad_surface_deck = "\
*NODE, NSET=NALL
1, 0.0, 0.0, 0.0
2, 1.0, 0.0, 0.0
3, 0.0, 1.0, 0.0
4, 0.0, 0.0, 1.0
*ELEMENT, TYPE=C3D4, ELSET=EALL
1, 1, 2, 3, 4
*SURFACE, NAME=S_BAD, TYPE=ELEMENT
1, S5
*STEP
*STATIC
*END STEP
";
        let bad_surf_errs = validate_calculix_inp(bad_surface_deck);
        assert!(
            bad_surf_errs
                .iter()
                .any(|e| e.contains("S5") && e.contains("C3D4")),
            "C3D4 with S5 face must be rejected, got: {bad_surf_errs:?}"
        );

        let unknown_elem_deck = "\
*NODE, NSET=NALL
1, 0.0, 0.0, 0.0
2, 1.0, 0.0, 0.0
*ELEMENT, TYPE=FOO99, ELSET=EALL
1, 1, 2
*STEP
*STATIC
*END STEP
";
        let unk_errs = validate_calculix_inp(unknown_elem_deck);
        assert!(
            unk_errs.iter().any(|e| e.contains("FOO99")),
            "Unknown element type FOO99 must be rejected, got: {unk_errs:?}"
        );
    }

    #[test]
    fn calculix_multibody_strict_contact_rejects_separated_bodies_and_couples_3body_stack() {
        let make_block = |name: &str, w: f64, h: f64| -> PartDocument {
            let mut d = PartDocument::empty(name);
            let mut sk = hainbuch_sketch::Sketch2D::new();
            sk.add_rectangle(0.0, 0.0, w, w, false);
            let sid = d.push_feature(
                "Sk",
                FeatureKind::Sketch {
                    plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk,
                },
            );
            d.push_feature(
                "Ext",
                FeatureKind::ExtrudeBoss {
                    sketch_id: sid,
                    depth_mm: h,
                    symmetric: false,
                    reverse: false,
                },
            );
            d
        };

        let cfg = CalculixExportConfig {
            auto_defeature: false,
            grid_resolution: 4,
            include_bolt_pretension: false,
            include_contact_pair: true,
            include_centrifugal: false,
            ..CalculixExportConfig::default()
        };
        let lc = ScanLoadCase::default();

        // 1. Two bodies separated by 25 mm MUST produce ZERO fabricated contact pairs (no unsafe fallback!)
        let mut sep_asm = AssemblyDocument::empty("SeparatedBodies");
        sep_asm.add_part_component(
            "Base",
            "B1",
            make_block("Base", 40.0, 20.0),
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.7, 0.7, 0.7],
        );
        sep_asm.add_part_component(
            "Detached",
            "B2",
            make_block("Detached", 30.0, 15.0),
            [0.0, 45.0, 0.0], // 25 mm air gap above Base (y=20..45)
            [0.0, 0.0, 0.0],
            false,
            [0.6, 0.7, 0.8],
        );
        let tmp_sep =
            std::env::temp_dir().join(format!("hainbuch_ccx_sep_{}.inp", std::process::id()));
        let rep_sep = export_assembly_calculix_inp(&sep_asm, &lc, &cfg, &tmp_sep)
            .expect("export separated assembly");
        let txt_sep = std::fs::read_to_string(&tmp_sep).unwrap();
        let _ = std::fs::remove_file(&tmp_sep);
        assert_eq!(
            rep_sep.contact_pairs_count, 0,
            "Separated bodies must produce ZERO contact pairs, got {}",
            rep_sep.contact_pairs_count
        );
        assert!(
            !txt_sep.contains("*CONTACT PAIR"),
            "No *CONTACT PAIR card may be fabricated for separated bodies"
        );
        assert!(
            !rep_sep.export_warnings.is_empty(),
            "Missing contact must be transparently logged in export_warnings"
        );
        assert!(validate_calculix_inp(&txt_sep).is_empty());

        // 2. Three stacked mating bodies MUST detect 2 strict opposing *CONTACT PAIRs
        //    and classify Body 3 as ContactCoupled (NOT blindly grounded in N_AUX_BODY_FIX!)
        let mut stack_asm = AssemblyDocument::empty("ThreeBodyStack");
        stack_asm.add_part_component(
            "BasePlate",
            "B1",
            make_block("BasePlate", 50.0, 20.0),
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.7, 0.7, 0.7],
        );
        stack_asm.add_part_component(
            "MidSpacer",
            "B2",
            make_block("MidSpacer", 42.0, 18.0),
            [0.0, 20.0, 0.0], // touches BasePlate at y=20
            [0.0, 0.0, 0.0],
            false,
            [0.6, 0.7, 0.8],
        );
        stack_asm.add_part_component(
            "TopCap",
            "B3",
            make_block("TopCap", 34.0, 16.0),
            [0.0, 38.0, 0.0], // touches MidSpacer at y=38
            [0.0, 0.0, 0.0],
            false,
            [0.5, 0.8, 0.6],
        );
        let tmp_stack =
            std::env::temp_dir().join(format!("hainbuch_ccx_3body_{}.inp", std::process::id()));
        let rep_stack = export_assembly_calculix_inp(&stack_asm, &lc, &cfg, &tmp_stack)
            .expect("export 3-body stack");
        let txt_stack = std::fs::read_to_string(&tmp_stack).unwrap();
        assert!(
            rep_stack.contact_pairs_count >= 2,
            "3-body stack must detect at least 2 strict contact pairs, got {} (warnings: {:?})",
            rep_stack.contact_pairs_count,
            rep_stack.export_warnings
        );
        // Analytical contact overlap: Pair 1 (42x42=1764 mm^2) + Pair 2 (34x34=1156 mm^2) = 2920 mm^2
        assert!(
            (rep_stack.contact_overlap_area_mm2 - 2920.0).abs() < 120.0,
            "Expected ~2920 mm^2 total 2D projected contact overlap, got {:.1} mm^2",
            rep_stack.contact_overlap_area_mm2
        );
        assert!(
            rep_stack
                .body_bc_summary
                .iter()
                .any(|s| s.contains("Body 3") && s.contains("ContactCoupled")),
            "Body 3 in contact chain must be ContactCoupled (not grounded): {:?}",
            rep_stack.body_bc_summary
        );
        assert!(
            !txt_stack.contains("N_AUX_BODY_FIX"),
            "Contact-coupled Body 3 must NOT be welded to ground via N_AUX_BODY_FIX"
        );
        assert!(
            validate_calculix_inp(&txt_stack).is_empty(),
            "3-body deck validation errors: {:?}",
            validate_calculix_inp(&txt_stack)
        );
        // Verify the 3-body multi-contact deck solves cleanly with live ccx
        // (mandatory when HAINBUCH_REQUIRE_CCX=1; unmistakable optional skip notice otherwise).
        if resolve_calculix_for_test(
            "calculix_multibody_strict_contact_rejects_separated_bodies_and_couples_3body_stack",
        )
        .unwrap_or_else(|e| panic!("{e}"))
        .is_some()
        {
            let solve = run_calculix_solver(&tmp_stack, 120).expect("run live ccx on 3-body stack");
            assert!(
                solve.converged && solve.exit_code == 0,
                "3-body stack live ccx failed: exit={}, tail={}",
                solve.exit_code,
                solve.stdout_tail
            );
        }
        let _ = std::fs::remove_file(&tmp_stack);
        for ext in ["frd", "dat", "sta", "cvg", "12d", "rout"] {
            let _ = std::fs::remove_file(tmp_stack.with_extension(ext));
        }

        // 3. Horizontally disjoint coplanar blocks separated by only 1.0 mm in X (inside the old
        //    bounding-circle + 2.5 mm pad heuristic, ZERO true 2D polygon intersection) MUST
        //    produce ZERO contact pairs!
        let mut disjoint_asm = AssemblyDocument::empty("HorizontallyDisjointCoplanar");
        disjoint_asm.add_part_component(
            "LeftBlock",
            "B1",
            make_block("LeftBlock", 40.0, 20.0), // X in [-20, 20], Y in [0, 20]
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.7, 0.7, 0.7],
        );
        disjoint_asm.add_part_component(
            "RightOffsetBlock",
            "B2",
            make_block("RightOffsetBlock", 40.0, 20.0), // X in [21, 61], Y in [20, 40] -> 1 mm horizontal gap, 0 vertical gap
            [41.0, 20.0, 0.0],
            [0.0, 0.0, 0.0],
            false,
            [0.6, 0.7, 0.8],
        );
        let tmp_disj =
            std::env::temp_dir().join(format!("hainbuch_ccx_disjoint_{}.inp", std::process::id()));
        let rep_disj = export_assembly_calculix_inp(&disjoint_asm, &lc, &cfg, &tmp_disj)
            .expect("export horizontally disjoint assembly");
        let txt_disj = std::fs::read_to_string(&tmp_disj).unwrap();
        let _ = std::fs::remove_file(&tmp_disj);
        assert_eq!(
            rep_disj.contact_pairs_count, 0,
            "Horizontally disjoint coplanar blocks (1 mm gap in X) must have ZERO 2D polygon overlap contact pairs, got {}",
            rep_disj.contact_pairs_count
        );
        assert_eq!(rep_disj.contact_overlap_area_mm2, 0.0);
        assert!(!txt_disj.contains("*CONTACT PAIR"));

        // 4. Partially overlapping coplanar blocks (half-overlap 20 x 40 = 800 mm^2) MUST detect
        //    exactly 1 contact pair with verified 2D projected overlap area ≈ 800 mm^2!
        let mut partial_asm = AssemblyDocument::empty("HalfOverlapCoplanar");
        partial_asm.add_part_component(
            "LowerBlock",
            "B1",
            make_block("LowerBlock", 40.0, 20.0), // X in [-20, 20], Y in [0, 20]
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.7, 0.7, 0.7],
        );
        partial_asm.add_part_component(
            "HalfShiftedUpper",
            "B2",
            make_block("HalfShiftedUpper", 40.0, 20.0), // X in [0, 40], Y in [20, 40] -> exact 20x40=800 mm^2 overlap
            [20.0, 20.0, 0.0],
            [0.0, 0.0, 0.0],
            false,
            [0.6, 0.7, 0.8],
        );
        let tmp_part =
            std::env::temp_dir().join(format!("hainbuch_ccx_partial_{}.inp", std::process::id()));
        let rep_part = export_assembly_calculix_inp(&partial_asm, &lc, &cfg, &tmp_part)
            .expect("export half-overlap assembly");
        let _ = std::fs::remove_file(&tmp_part);
        assert_eq!(rep_part.contact_pairs_count, 1);
        assert!(
            (rep_part.contact_overlap_area_mm2 - 800.0).abs() < 40.0,
            "Half-overlapping 40x40 blocks must measure ~800 mm^2 2D polygon overlap, got {:.1} mm^2",
            rep_part.contact_overlap_area_mm2
        );
    }

    #[test]
    fn calculix_require_ccx_gate_fails_closed_when_required_and_marks_optional_skip() {
        // 1. Fail-closed when HAINBUCH_REQUIRE_CCX=1 and binary is absent
        let err = evaluate_calculix_test_gate("unit_live_ccx_gate", true, None)
            .expect_err("require_ccx=true with missing ccx MUST fail closed");
        assert!(
            err.contains("HAINBUCH_REQUIRE_CCX=1 set, but CalculiX (ccx) binary was not found"),
            "unexpected fail-closed message: {err}"
        );
        assert!(
            err.contains("independent solver validation CANNOT be skipped"),
            "fail-closed message must explain independent solver validation cannot skip: {err}"
        );
        assert!(
            err.contains("unit_live_ccx_gate"),
            "fail-closed message must identify test name: {err}"
        );

        // 2. Honest optional skip when HAINBUCH_REQUIRE_CCX is disabled and binary is absent
        let opt = evaluate_calculix_test_gate("unit_live_ccx_gate", false, None)
            .expect("require_ccx=false with missing ccx should return Ok(None)");
        assert!(opt.is_none());
        let notice = format_calculix_optional_skip_notice("unit_live_ccx_gate");
        assert!(
            notice.contains("[SKIPPED_OPTIONAL_CCX] unit_live_ccx_gate:"),
            "optional skip notice must use standardized banner: {notice}"
        );
        assert!(
            notice.contains("HAINBUCH_REQUIRE_CCX=1"),
            "optional skip notice must document HAINBUCH_REQUIRE_CCX=1: {notice}"
        );

        // 3. Present binary always resolves to Ok(Some(path)) regardless of require flag
        let sample_bin = PathBuf::from("/opt/homebrew/bin/ccx_2.23");
        assert_eq!(
            evaluate_calculix_test_gate("unit_live_ccx_gate", true, Some(sample_bin.clone())),
            Ok(Some(sample_bin.clone()))
        );
        assert_eq!(
            evaluate_calculix_test_gate("unit_live_ccx_gate", false, Some(sample_bin.clone())),
            Ok(Some(sample_bin))
        );

        // 4. Env flag parsing truth table
        for truthy in ["1", " 1 ", "true", "TRUE", "yes", "Yes"] {
            assert!(
                parse_require_ccx_flag(truthy),
                "expected '{truthy}' to require ccx"
            );
        }
        for falsy in ["", " ", "0", "false", "no", "optional"] {
            assert!(
                !parse_require_ccx_flag(falsy),
                "expected '{falsy}' not to require ccx"
            );
        }
    }

    #[test]
    fn calculix_windows_binary_and_shim_discovery_prefers_exe_over_cmd_and_bat() {
        // Windows executable check accepts native .exe plus conda-forge / wrapper .cmd and .bat shims
        for valid in [
            "ccx.exe",
            "CCX_MT.EXE",
            "ccx_2.21.exe",
            "ccx.cmd",
            "ccx.CMD",
            "ccx.bat",
            "ccx_MT.BAT",
        ] {
            assert!(
                is_windows_calculix_executable_path(Path::new(valid)),
                "expected Windows executable/shim path to be accepted: {valid}"
            );
        }
        for invalid in ["ccx", "ccx.dll", "ccx.txt", "ccx.inp"] {
            assert!(
                !is_windows_calculix_executable_path(Path::new(invalid)),
                "expected non-executable Windows path to be rejected: {invalid}"
            );
        }

        // Candidate filename matching (case-insensitive, excludes unrelated converters)
        for valid in [
            "ccx",
            "ccx.exe",
            "ccx_MT.exe",
            "ccx_2.23",
            "ccx_2.23.exe",
            "ccx-2.22.exe",
            "CCX_2.21.EXE",
            "ccx.cmd",
            "ccx.bat",
        ] {
            assert!(
                is_calculix_candidate_name(valid),
                "expected candidate filename to match: {valid}"
            );
        }
        for invalid in ["ccx2paraview", "gmsh.exe", "not_ccx.exe"] {
            assert!(
                !is_calculix_candidate_name(invalid),
                "expected unrelated filename to be ignored: {invalid}"
            );
        }

        // Priority ordering: native .exe beats .cmd/.bat shims, and higher versions win within class
        let best_exe = select_best_calculix_candidate(vec![
            PathBuf::from("C:/env/Scripts/ccx_2.23.bat"),
            PathBuf::from("C:/env/Scripts/ccx_2.23.cmd"),
            PathBuf::from("C:/env/Library/bin/ccx_2.21.exe"),
            PathBuf::from("C:/env/Library/bin/ccx_2.22.exe"),
        ]);
        assert_eq!(
            best_exe,
            Some(PathBuf::from("C:/env/Library/bin/ccx_2.22.exe"))
        );

        let best_shim = select_best_calculix_candidate(vec![
            PathBuf::from("C:/env/Scripts/ccx.bat"),
            PathBuf::from("C:/env/Scripts/ccx.cmd"),
        ]);
        assert_eq!(best_shim, Some(PathBuf::from("C:/env/Scripts/ccx.cmd")));
    }
}
