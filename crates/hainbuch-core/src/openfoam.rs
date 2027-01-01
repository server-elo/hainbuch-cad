//! Dedicated OpenFOAM CFD case generator, KSS coolant jet / annular gap leakage /
//! aerodynamic windage physics analyzer, and live solver runner.
//!
//! Designed for high-speed rotating clamping systems (e.g. Hainbuch TOPlus / Spanntop chucks
//! operating at 40–80 bar KSS coolant pressure and 4 000–12 000 rpm):
//! - Internal KSS flushing bores: incompressible pipe flow with fixed-point Haaland/laminar
//!   Darcy friction factor `f` + minor entrance/exit loss `K = 1.5`.
//! - Bolted-flange / clamping-joint gap leakage: exact annular Poiseuille cubic law (`Q ∝ h³`).
//! - External chuck aerodynamic windage: Bilgen-Boulos / Theodorsen-Regier rotating cylinder
//!   drag torque & power loss in air/mist.
//! - Complete OpenFOAM (`v2312` / `OpenFOAM-11`) steady-state `simpleFoam` + `MRFProperties` +
//!   `snappyHexMesh` case export with real binary STL geometry from OpenCASCADE.

use crate::eval::RebuildOutput;
use crate::tnp::{TnpFaceKey, TnpRole};
use crate::tolerance_scan::{defeature_for_simulation, DefeatureConfig};
use crate::{CoreError, FeatureKind, FeatureNode, PartDocument};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

/// Standard ambient reference pressure (`1.01325 bar` = `101 325 Pa`).
pub const AMBIENT_PRESSURE_BAR: f64 = 1.01325;
/// Maximum Mach number permitted for the incompressible pipe / `simpleFoam` (`incompressibleFluid`) model.
pub const MAX_INCOMPRESSIBLE_MACH: f64 = 0.30;
/// Maximum absolute supply-to-ambient pressure ratio permitted for incompressible gas flow
/// (`(1 + 0.2 * 0.30^2)^3.5 ≈ 1.0644 <= 1.07`, keeping Δρ/ρ < 5%).
pub const MAX_INCOMPRESSIBLE_GAS_PRESSURE_RATIO: f64 = 1.07;
/// Explicit Layer-1 scope disclaimer so 1D screening is never misrepresented as a 3D CFD proof.
pub const ANALYTICAL_SCREENING_SCOPE_LABEL: &str =
    "1D analytical hydraulic screening estimate only (not a 3D CFD proof)";
/// Manifest filename written inside validated exported OpenFOAM cases so `run_openfoam_case`
/// can verify suitability and model validity prior to solver launch.
pub const OPENFOAM_CASE_MANIFEST_FILENAME: &str = "hainbuch_case_manifest.json";

// ============================================================================
// 1. Coolant Fluid & OpenFOAM Configuration
// ============================================================================

/// Working fluid properties for internal coolant flushing and sealing gap leakage.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub enum CoolantFluid {
    /// Standard 5% water-miscible CNC cooling emulsion (`995 kg/m³`, `1.2e-6 m²/s`).
    #[default]
    Emulsion5Pct,
    /// Neat mineral/ester cutting oil (`860 kg/m³`, `1.8e-5 m²/s`).
    NeatCuttingOil,
    /// Dry shop compressed air / air-curtain purge (`1.2 kg/m³`, `1.5e-5 m²/s`).
    CompressedAir,
    /// User-defined fluid properties.
    Custom {
        name: String,
        density_kg_m3: f64,
        kinematic_viscosity_m2_s: f64,
    },
}

impl CoolantFluid {
    /// Fluid mass density `ρ` in `kg/m³`.
    pub fn density_kg_m3(&self) -> f64 {
        match self {
            CoolantFluid::Emulsion5Pct => 995.0,
            CoolantFluid::NeatCuttingOil => 860.0,
            CoolantFluid::CompressedAir => 1.2,
            CoolantFluid::Custom { density_kg_m3, .. } => {
                if density_kg_m3.is_finite() && *density_kg_m3 > 0.0 {
                    *density_kg_m3
                } else {
                    995.0
                }
            }
        }
    }

    /// Fluid kinematic viscosity `ν` in `m²/s`.
    pub fn kinematic_viscosity_m2_s(&self) -> f64 {
        match self {
            CoolantFluid::Emulsion5Pct => 1.2e-6,
            CoolantFluid::NeatCuttingOil => 1.8e-5,
            CoolantFluid::CompressedAir => 1.5e-5,
            CoolantFluid::Custom {
                kinematic_viscosity_m2_s,
                ..
            } => {
                if kinematic_viscosity_m2_s.is_finite() && *kinematic_viscosity_m2_s > 0.0 {
                    *kinematic_viscosity_m2_s
                } else {
                    1.2e-6
                }
            }
        }
    }

    /// Fluid dynamic viscosity `μ = ρ · ν` in `Pa·s`.
    pub fn dynamic_viscosity_pa_s(&self) -> f64 {
        self.density_kg_m3() * self.kinematic_viscosity_m2_s()
    }

    /// Reference speed of sound `c` in `m/s` at nominal shop conditions (~20 °C).
    /// - Emulsion / Water: `1 480 m/s`
    /// - Neat Cutting Oil: `1 350 m/s`
    /// - Compressed Air: `343 m/s`
    /// - Custom fluid: `343 m/s` if gas-like (`ρ < 50 kg/m³`), else `1 350 m/s`.
    pub fn speed_of_sound_m_s(&self) -> f64 {
        match self {
            CoolantFluid::Emulsion5Pct => 1480.0,
            CoolantFluid::NeatCuttingOil => 1350.0,
            CoolantFluid::CompressedAir => 343.0,
            CoolantFluid::Custom { density_kg_m3, .. } => {
                if density_kg_m3.is_finite() && *density_kg_m3 > 0.0 && *density_kg_m3 < 50.0 {
                    343.0
                } else {
                    1350.0
                }
            }
        }
    }

    /// Returns `true` for compressible gas working fluids (air or low-density custom gases `< 50 kg/m³`).
    pub fn is_compressible_gas(&self) -> bool {
        match self {
            CoolantFluid::CompressedAir => true,
            CoolantFluid::Emulsion5Pct | CoolantFluid::NeatCuttingOil => false,
            CoolantFluid::Custom { density_kg_m3, .. } => {
                density_kg_m3.is_finite() && *density_kg_m3 > 0.0 && *density_kg_m3 < 50.0
            }
        }
    }

    /// German display label for engineering reports and UI.
    pub fn label_de(&self) -> String {
        match self {
            CoolantFluid::Emulsion5Pct => "KSS-Emulsion 5 % (995 kg/m³)".to_string(),
            CoolantFluid::NeatCuttingOil => "Schneidöl pur (860 kg/m³)".to_string(),
            CoolantFluid::CompressedAir => "Druckluft / Sperrluft (1,2 kg/m³)".to_string(),
            CoolantFluid::Custom { name, .. } => {
                let trimmed = name.trim();
                let rho = self.density_kg_m3();
                if trimmed.is_empty() {
                    format!("Benutzerdefiniertes Fluid ({rho:.1} kg/m³)")
                } else {
                    format!("{trimmed} ({rho:.1} kg/m³)")
                }
            }
        }
    }
}

fn default_bore_roughness_um() -> f64 {
    3.2
}

/// Semantic role of a cylindrical internal bore discovered on a live B-Rep part.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum CoolantPassageRole {
    /// Confirmed coolant passage originating from an explicit KSS / coolant flushing CAD feature.
    ExplicitKssFeature,
    /// Confirmed coolant passage explicitly designated by the user and bound to live B-Rep geometry.
    UserConfirmedGeometryBound,
    /// Unconfirmed internal cylindrical through-hole / bore candidate (NOT automatically promoted).
    CandidateThroughHoleUnconfirmed,
    /// Mounting, bolt-circle, threaded fastener, counterbore, balance, or grease-nipple hole excluded from KSS.
    BoltOrFastenerHoleExcluded,
}

impl CoolantPassageRole {
    /// Returns `true` only for explicitly confirmed coolant passages.
    pub const fn is_confirmed(self) -> bool {
        matches!(
            self,
            Self::ExplicitKssFeature | Self::UserConfirmedGeometryBound
        )
    }
}

/// A cylindrical internal bore discovered on a rebuilt B-Rep with full topological provenance.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CoolantPassageCandidate {
    /// Primary live B-Rep face ID of this coaxial bore.
    pub face_id: u32,
    /// All live B-Rep face IDs belonging to this coaxial bore (handles split cylinders).
    #[serde(default)]
    pub all_face_ids: Vec<u32>,
    /// Originating parametric feature ID resolved via `TnpRegistry` (if present).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feature_id: Option<u32>,
    /// Originating parametric feature name (if resolved).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feature_name: Option<String>,
    /// Persistent topological face key (`TnpFaceKey`) for the primary bore face (if available).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tnp_face_key: Option<TnpFaceKey>,
    pub diameter_mm: f64,
    pub length_mm: f64,
    pub axis: [f64; 3],
    #[serde(default)]
    pub axis_origin_mm: [f64; 3],
    /// `true` if the bore spans through the local part extent along its axis (or feature `through_all`).
    #[serde(default)]
    pub is_through_bore: bool,
    pub role: CoolantPassageRole,
    #[serde(default)]
    pub role_reason: String,
}

/// Explicit user confirmation binding a live B-Rep bore face to a coolant passage role.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConfirmedCoolantPassageBinding {
    pub face_id: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feature_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tnp_face_key: Option<TnpFaceKey>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_diameter_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_length_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub confirmed_by: Option<String>,
}

/// Provenance classification describing how coolant passage inputs in [`OpenFoamConfig`] were obtained.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum CoolantPassageProvenance {
    /// Confirmed passages derived directly from explicit KSS / coolant flushing CAD features.
    ExplicitKssFeature,
    /// Confirmed passages explicitly designated by the user and verified against live B-Rep geometry.
    UserConfirmedGeometryBound,
    /// Unbound manual / default 1D screening preset (permitted for standalone 1D math only;
    /// NEVER accepted as verified part geometry for `export_openfoam_case` / solver launch!).
    #[default]
    UnboundManualPreset,
    /// Zero confirmed coolant passages exist on the live part (solid block, explicit 0 channels,
    /// or only excluded bolt/mounting holes / unconfirmed candidates).
    NoneConfirmed,
    /// Geometry binding (`expected_geometry_brep_sha256` or confirmed passage bindings) is stale
    /// or mismatched against the live B-Rep solid.
    StaleGeometryBinding,
}

impl CoolantPassageProvenance {
    /// Returns `true` ONLY when passages are bound to and confirmed on live B-Rep geometry.
    pub const fn is_geometry_confirmed(self) -> bool {
        matches!(
            self,
            Self::ExplicitKssFeature | Self::UserConfirmedGeometryBound
        )
    }
}

/// Unmistakable top-level verdict across all 4 OpenFOAM / KSS CFD layers.
/// A 1D analytical screening estimate or offline case draft without a real converged 3D CFD
/// solver run MUST NEVER report `Pass` or grant production approval.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum OpenFoamOverallVerdict {
    /// Reserved exclusively for a real 3D OpenFOAM solver run that converged with verified mass
    /// conservation on a valid incompressible case with confirmed live-geometry passages.
    Pass,
    /// Hard failure: invalid physical regime (compressible/high-Mach), stale geometry binding,
    /// invalid input parameters, or failed/unconverged solver execution.
    Fail,
    /// Not verified: 1D analytical screening only, offline case draft only, zero confirmed
    /// coolant passages, solver not installed, or missing continuity diagnostics.
    #[default]
    NotVerified,
}

/// Flushing-specific hydraulic screening verdict (strictly distinct from 3D CFD verification).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum FlushingVerdict {
    /// 1D screening estimate indicates adequate jet velocity, flow, and sealing (NOT a 3D CFD proof).
    ScreeningAdequate,
    /// 1D screening estimate indicates marginal flushing performance.
    ScreeningMarginal,
    /// Hard failure: invalid physical regime (compressible/high-Mach) or sealing chip-ingress risk.
    Fail,
    /// Not verified: zero confirmed coolant passages or stale geometry binding.
    #[default]
    NotVerified,
}

/// Layer 1: Explicitly scoped 1D analytical hydraulic screening estimate metadata.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OpenFoamAnalyticalEstimation {
    pub scope_label: String,
    pub is_3d_cfd_proof: bool,
    pub grants_production_approval: bool,
    pub passage_provenance: CoolantPassageProvenance,
    pub confirmed_passage_count: u32,
    pub discovered_candidate_count: usize,
    pub estimate_valid: bool,
    pub flushing_verdict: FlushingVerdict,
    /// 1D analytical hydraulic screening index (`0..100`) — screening estimate ONLY, NOT a
    /// verified 3D CFD score.
    #[serde(default)]
    pub screening_index_0_100: f64,
    /// Verified 3D CFD score (`0..100`), always `None` for Layer-1 1D analytical screening.
    #[serde(default)]
    pub verified_cfd_score: Option<f64>,
}

impl Default for OpenFoamAnalyticalEstimation {
    fn default() -> Self {
        Self {
            scope_label: ANALYTICAL_SCREENING_SCOPE_LABEL.to_string(),
            is_3d_cfd_proof: false,
            grants_production_approval: false,
            passage_provenance: CoolantPassageProvenance::UnboundManualPreset,
            confirmed_passage_count: 0,
            discovered_candidate_count: 0,
            estimate_valid: false,
            flushing_verdict: FlushingVerdict::NotVerified,
            screening_index_0_100: 0.0,
            verified_cfd_score: None,
        }
    }
}

/// Layer 2: Physical validity status of the incompressible pipe / `simpleFoam` (`incompressibleFluid`) model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum OpenFoamModelValidityStatus {
    /// Low-Mach incompressible regime (`Ma < 0.30` and, for gases, `pressure_ratio <= 1.07`).
    #[default]
    IncompressibleValid,
    /// High-Mach or compressible gas pressure-ratio regime where incompressible `simpleFoam` /
    /// `incompressibleFluid` is physically invalid (`Ma >= 0.30` or gas `pressure_ratio > 1.07`).
    IncompressibleModelInvalidCompressibleRegime,
    /// Non-finite or out-of-range physical inputs.
    InvalidInputs,
}

/// Layer 2: Compressibility & Mach-number applicability gate for incompressible OpenFOAM modeling.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OpenFoamModelValidity {
    pub status: OpenFoamModelValidityStatus,
    pub incompressible_model_valid: bool,
    pub is_compressible_gas: bool,
    pub speed_of_sound_m_s: f64,
    /// Raw incompressible screening velocity evaluated for the Mach-number check (`m/s`).
    pub evaluated_jet_velocity_m_s: f64,
    pub mach_number: f64,
    pub max_incompressible_mach: f64,
    /// Absolute supply-to-ambient pressure ratio `(P_atm + ΔP) / P_atm`.
    pub pressure_ratio: f64,
    pub max_incompressible_gas_pressure_ratio: f64,
    pub reason: String,
}

impl Default for OpenFoamModelValidity {
    fn default() -> Self {
        Self {
            status: OpenFoamModelValidityStatus::IncompressibleValid,
            incompressible_model_valid: true,
            is_compressible_gas: false,
            speed_of_sound_m_s: 1480.0,
            evaluated_jet_velocity_m_s: 0.0,
            mach_number: 0.0,
            max_incompressible_mach: MAX_INCOMPRESSIBLE_MACH,
            pressure_ratio: 1.0,
            max_incompressible_gas_pressure_ratio: MAX_INCOMPRESSIBLE_GAS_PRESSURE_RATIO,
            reason: String::new(),
        }
    }
}

/// Layer 3: Pre-export & pre-solve case suitability and live B-Rep SHA-256 geometry binding.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OpenFoamCaseSuitability {
    pub case_export_allowed: bool,
    pub solver_launch_allowed: bool,
    pub passage_provenance: CoolantPassageProvenance,
    pub confirmed_passage_count: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_geometry_brep_sha256: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub live_geometry_brep_sha256: Option<String>,
    pub geometry_binding_verified: bool,
    #[serde(default)]
    pub blocking_reasons: Vec<String>,
}

impl Default for OpenFoamCaseSuitability {
    fn default() -> Self {
        Self {
            case_export_allowed: false,
            solver_launch_allowed: false,
            passage_provenance: CoolantPassageProvenance::UnboundManualPreset,
            confirmed_passage_count: 0,
            expected_geometry_brep_sha256: None,
            live_geometry_brep_sha256: None,
            geometry_binding_verified: false,
            blocking_reasons: Vec::new(),
        }
    }
}

/// Layer 4: OpenFOAM 3D solver execution lifecycle outcome.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum OpenFoamSolverOutcome {
    /// No 3D OpenFOAM solver execution was attempted (1D screening or offline case draft only).
    #[default]
    NotRun,
    /// Pre-export validation failed closed BEFORE writing any files or invoking any solver binary.
    BlockedBeforeExport,
    /// Case passed pre-export suitability, but no local OpenFOAM binary (`simpleFoam`/`foamRun`) is installed.
    SolverNotInstalled,
    /// Local OpenFOAM solver process ran and completed (check `convergence_status` for convergence).
    Completed,
    /// Local OpenFOAM solver process failed, aborted, timed out, or was cancelled.
    Failed,
}

/// Complete physical and meshing configuration for OpenFOAM CFD & quick KSS/windage analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamConfig {
    pub case_name: String,
    pub fluid: CoolantFluid,
    pub supply_pressure_bar: f64,
    pub spindle_rpm: f64,
    pub flush_bore_count: u32,
    pub flush_bore_dia_mm: f64,
    pub flush_bore_length_mm: f64,
    /// Absolute internal bore surface roughness `ε` in `µm` (default `3.2 µm` machined steel).
    #[serde(default = "default_bore_roughness_um")]
    pub bore_roughness_um: f64,
    pub outer_diameter_mm: f64,
    pub body_length_mm: f64,
    pub joint_gap_um: f64,
    pub gap_seal_length_mm: f64,
    pub domain_padding_factor: f64,
    pub mesh_base_cells: [u32; 3],
    pub end_time_iters: u32,
    pub auto_defeature: bool,
    /// How active coolant passages were sourced (`UnboundManualPreset` by default — blocked for part-bound export!).
    #[serde(default)]
    pub passage_provenance: CoolantPassageProvenance,
    /// All cylindrical internal bores discovered on the part (confirmed, unconfirmed, and excluded bolt holes).
    #[serde(default)]
    pub discovered_candidates: Vec<CoolantPassageCandidate>,
    /// Confirmed active coolant passages bound to live B-Rep geometry.
    #[serde(default)]
    pub confirmed_passages: Vec<CoolantPassageCandidate>,
    /// Explicit live-geometry B-Rep face IDs confirmed by the user as coolant passages.
    #[serde(default)]
    pub confirmed_passage_face_ids: Vec<u32>,
    /// Explicit structured user-confirmed passage bindings verified against live B-Rep & SHA-256.
    #[serde(default)]
    pub confirmed_passage_bindings: Vec<ConfirmedCoolantPassageBinding>,
    /// Canonical B-Rep SHA-256 of the live `PartDocument` solid to which this config is bound.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_geometry_brep_sha256: Option<String>,
}

impl Default for OpenFoamConfig {
    fn default() -> Self {
        Self {
            case_name: "hainbuch_kss_cfd".to_string(),
            fluid: CoolantFluid::Emulsion5Pct,
            supply_pressure_bar: 40.0,
            spindle_rpm: 6000.0,
            flush_bore_count: 6,
            flush_bore_dia_mm: 5.0,
            flush_bore_length_mm: 85.0,
            bore_roughness_um: default_bore_roughness_um(),
            outer_diameter_mm: 165.0,
            body_length_mm: 111.0,
            joint_gap_um: 5.0,
            gap_seal_length_mm: 18.0,
            domain_padding_factor: 1.6,
            mesh_base_cells: [28, 28, 28],
            end_time_iters: 300,
            auto_defeature: true,
            passage_provenance: CoolantPassageProvenance::UnboundManualPreset,
            discovered_candidates: Vec::new(),
            confirmed_passages: Vec::new(),
            confirmed_passage_face_ids: Vec::new(),
            confirmed_passage_bindings: Vec::new(),
            expected_geometry_brep_sha256: None,
        }
    }
}

/// Strictly validated OpenFOAM/KSS physical input parameters (guaranteed finite and physically
/// bounded — never silently substituted with hidden fallback constants).
#[derive(Debug, Clone)]
pub struct ValidatedOpenFoamConfig {
    pub fluid_name: String,
    pub rho_kg_m3: f64,
    pub nu_m2_s: f64,
    pub speed_of_sound_m_s: f64,
    pub is_compressible_gas: bool,
    pub supply_pressure_bar: f64,
    pub spindle_rpm: f64,
    pub flush_bore_count: u32,
    pub flush_bore_dia_mm: f64,
    pub flush_bore_length_mm: f64,
    pub bore_roughness_um: f64,
    pub outer_diameter_mm: f64,
    pub body_length_mm: f64,
    pub joint_gap_um: f64,
    pub gap_seal_length_mm: f64,
    pub passage_provenance: CoolantPassageProvenance,
    pub discovered_candidates: Vec<CoolantPassageCandidate>,
    pub confirmed_passages: Vec<CoolantPassageCandidate>,
    pub expected_geometry_brep_sha256: Option<String>,
}

/// Validates every physical parameter in [`OpenFoamConfig`] without silent fallback substitution.
/// Rejects `NaN`, `Inf`, negative values, or unphysical bore/seal dimensions.
pub fn validate_openfoam_config(cfg: &OpenFoamConfig) -> Result<ValidatedOpenFoamConfig, String> {
    let mut errs: Vec<String> = Vec::new();
    let (rho_kg_m3, nu_m2_s) = match &cfg.fluid {
        CoolantFluid::Custom {
            density_kg_m3,
            kinematic_viscosity_m2_s,
            ..
        } => {
            if !density_kg_m3.is_finite() || *density_kg_m3 <= 0.0 {
                errs.push(format!(
                    "Custom-Fluid Dichte ({density_kg_m3}) muss endlich und > 0 kg/m³ sein"
                ));
            }
            if !kinematic_viscosity_m2_s.is_finite() || *kinematic_viscosity_m2_s <= 0.0 {
                errs.push(format!(
                    "Custom-Fluid Viskosität ({kinematic_viscosity_m2_s}) muss endlich und > 0 m²/s sein"
                ));
            }
            (*density_kg_m3, *kinematic_viscosity_m2_s)
        }
        other => (other.density_kg_m3(), other.kinematic_viscosity_m2_s()),
    };

    if !cfg.supply_pressure_bar.is_finite() || cfg.supply_pressure_bar < 0.0 {
        errs.push(format!(
            "supply_pressure_bar ({}) muss endlich und >= 0 bar sein",
            cfg.supply_pressure_bar
        ));
    }
    if !cfg.spindle_rpm.is_finite() || cfg.spindle_rpm < 0.0 {
        errs.push(format!(
            "spindle_rpm ({}) muss endlich und >= 0 U/min sein",
            cfg.spindle_rpm
        ));
    }
    if cfg.flush_bore_count > 0 {
        if !cfg.flush_bore_dia_mm.is_finite() || cfg.flush_bore_dia_mm <= 0.1 {
            errs.push(format!(
                "flush_bore_dia_mm ({}) muss bei {} Bohrungen endlich und > 0.1 mm sein",
                cfg.flush_bore_dia_mm, cfg.flush_bore_count
            ));
        }
        if !cfg.flush_bore_length_mm.is_finite() || cfg.flush_bore_length_mm <= 0.1 {
            errs.push(format!(
                "flush_bore_length_mm ({}) muss bei {} Bohrungen endlich und > 0.1 mm sein",
                cfg.flush_bore_length_mm, cfg.flush_bore_count
            ));
        }
    }
    if !cfg.bore_roughness_um.is_finite() || cfg.bore_roughness_um < 0.0 {
        errs.push(format!(
            "bore_roughness_um ({}) muss endlich und >= 0 µm sein",
            cfg.bore_roughness_um
        ));
    }
    if !cfg.outer_diameter_mm.is_finite() || cfg.outer_diameter_mm <= 1.0 {
        errs.push(format!(
            "outer_diameter_mm ({}) muss endlich und > 1.0 mm sein",
            cfg.outer_diameter_mm
        ));
    }
    if !cfg.body_length_mm.is_finite() || cfg.body_length_mm <= 1.0 {
        errs.push(format!(
            "body_length_mm ({}) muss endlich und > 1.0 mm sein",
            cfg.body_length_mm
        ));
    }
    if !cfg.joint_gap_um.is_finite() || cfg.joint_gap_um < 0.0 {
        errs.push(format!(
            "joint_gap_um ({}) muss endlich und >= 0 µm sein",
            cfg.joint_gap_um
        ));
    }
    if cfg.joint_gap_um > 0.0
        && (!cfg.gap_seal_length_mm.is_finite() || cfg.gap_seal_length_mm <= 0.1)
    {
        errs.push(format!(
            "gap_seal_length_mm ({}) muss bei Spalt > 0 endlich und > 0.1 mm sein",
            cfg.gap_seal_length_mm
        ));
    }

    if !errs.is_empty() {
        return Err(format!(
            "Ungültige CFD-/KSS-Eingabeparameter: {}",
            errs.join("; ")
        ));
    }

    Ok(ValidatedOpenFoamConfig {
        fluid_name: cfg.fluid.label_de(),
        rho_kg_m3,
        nu_m2_s,
        speed_of_sound_m_s: cfg.fluid.speed_of_sound_m_s(),
        is_compressible_gas: cfg.fluid.is_compressible_gas(),
        supply_pressure_bar: cfg.supply_pressure_bar,
        spindle_rpm: cfg.spindle_rpm,
        flush_bore_count: cfg.flush_bore_count,
        flush_bore_dia_mm: if cfg.flush_bore_count > 0 {
            cfg.flush_bore_dia_mm
        } else {
            cfg.flush_bore_dia_mm.max(0.1)
        },
        flush_bore_length_mm: if cfg.flush_bore_count > 0 {
            cfg.flush_bore_length_mm
        } else {
            cfg.flush_bore_length_mm.max(0.1)
        },
        bore_roughness_um: cfg.bore_roughness_um,
        outer_diameter_mm: cfg.outer_diameter_mm,
        body_length_mm: cfg.body_length_mm,
        joint_gap_um: cfg.joint_gap_um,
        gap_seal_length_mm: if cfg.joint_gap_um > 0.0 {
            cfg.gap_seal_length_mm
        } else {
            cfg.gap_seal_length_mm.max(0.1)
        },
        passage_provenance: cfg.passage_provenance,
        discovered_candidates: cfg.discovered_candidates.clone(),
        confirmed_passages: cfg.confirmed_passages.clone(),
        expected_geometry_brep_sha256: cfg.expected_geometry_brep_sha256.clone(),
    })
}

// ============================================================================
// 2. Geometry-Driven Bore Discovery, Classification & Config Inference
// ============================================================================

#[derive(Debug, Clone)]
struct DetectedBoreGroup {
    face_ids: Vec<u32>,
    axis_origin: [f64; 3],
    axis_dir: [f64; 3],
    radius_mm: f64,
    min_proj: f64,
    max_proj: f64,
    total_area_mm2: f64,
    total_u_span_rad: f64,
    has_closed_circular_edge: bool,
}

fn normalize_german_ascii_lower(raw: &str) -> String {
    raw.to_lowercase()
        .replace('ä', "ae")
        .replace('ö', "oe")
        .replace('ü', "ue")
        .replace('ß', "ss")
}

fn has_metric_fastener_token(norm: &str) -> bool {
    const METRIC_TOKENS: &[&str] = &[
        "m3", "m4", "m5", "m6", "m8", "m10", "m12", "m14", "m16", "m18", "m20", "m24", "din912",
        "iso4762",
    ];
    for tok in norm.split(|c: char| !c.is_ascii_alphanumeric()) {
        if tok.is_empty() {
            continue;
        }
        if METRIC_TOKENS.contains(&tok) {
            return true;
        }
        // Catch compact patterns like "6xm10", "8xm8", "9xm8", "4xm6", "3xm8"
        if let Some(pos) = tok.find("xm") {
            let prefix = &tok[..pos];
            let suffix = &tok[pos + 1..];
            if !prefix.is_empty()
                && prefix.chars().all(|c| c.is_ascii_digit())
                && METRIC_TOKENS.contains(&suffix)
            {
                return true;
            }
        }
    }
    false
}

fn is_bore_generating_feature(feat: &FeatureNode) -> bool {
    matches!(
        feat.kind,
        FeatureKind::CircularHolePattern { .. }
            | FeatureKind::ExtrudeCut { .. }
            | FeatureKind::HoleWizard { .. }
            | FeatureKind::SweepPipe { cut: true, .. }
            | FeatureKind::SweepProfile { cut: true, .. }
    )
}

fn is_explicit_kss_feature(feat: &FeatureNode) -> bool {
    if !is_bore_generating_feature(feat) {
        return false;
    }
    if let FeatureKind::HoleWizard {
        thread_designation: Some(_),
        ..
    } = &feat.kind
    {
        return false;
    }
    let norm = normalize_german_ascii_lower(&feat.name);
    const KSS_KEYWORDS: &[&str] = &[
        "kss",
        "coolant",
        "spuel",
        "kuehlmittel",
        "kuehlkanal",
        "flush_bore",
        "flush_channel",
        "flushing",
    ];
    KSS_KEYWORDS.iter().any(|kw| norm.contains(kw))
}

fn is_bolt_or_fastener_feature(feat: &FeatureNode) -> Option<String> {
    if let FeatureKind::HoleWizard {
        thread_designation,
        counterbore_dia_mm,
        countersink_dia_mm,
        ..
    } = &feat.kind
    {
        if let Some(thr) = thread_designation {
            return Some(format!(
                "Threaded HoleWizard feature '{}' ({thr}) excluded from coolant passages",
                feat.name
            ));
        }
        if *counterbore_dia_mm > 0.0 || *countersink_dia_mm > 0.0 {
            return Some(format!(
                "Counterbored/countersunk fastener HoleWizard feature '{}' excluded from coolant passages",
                feat.name
            ));
        }
    }

    let norm = normalize_german_ascii_lower(&feat.name);
    const EXCLUDED_KEYWORDS: &[&str] = &[
        "lochkreis",
        "bolt",
        "screw",
        "fastener",
        "mount",
        "thread",
        "dowel",
        "schraub",
        "gewinde",
        "flanschbohr",
        "spindelloch",
        "frontanschlag",
        "klemmschraube",
        "kernbohr",
        "befestig",
        "passstift",
        "wucht",
        "balance",
        "schmiernippel",
        "grease",
        "senk",
    ];
    if let Some(kw) = EXCLUDED_KEYWORDS.iter().find(|kw| norm.contains(**kw)) {
        return Some(format!(
            "Feature '{}' matched excluded fastener/mounting/balance keyword '{kw}'",
            feat.name
        ));
    }
    if has_metric_fastener_token(&norm) {
        return Some(format!(
            "Feature '{}' carries ISO metric fastener token and is excluded from coolant passages",
            feat.name
        ));
    }
    None
}

fn classify_bore_candidate(
    doc: &PartDocument,
    out: &RebuildOutput,
    face_ids: &[u32],
    feature_id: Option<u32>,
) -> (CoolantPassageRole, Option<String>, String) {
    // Authoritative internal threads are always fastener holes, never KSS channels.
    let auth_threads = out.authoritative_threads();
    if auth_threads.iter().any(|t| face_ids.contains(&t.face_id)) {
        return (
            CoolantPassageRole::BoltOrFastenerHoleExcluded,
            feature_id.and_then(|fid| {
                doc.features
                    .iter()
                    .find(|f| f.id == fid)
                    .map(|f| f.name.clone())
            }),
            "Authoritative threaded bore excluded from coolant passages".to_string(),
        );
    }

    if let Some(fid) = feature_id {
        if let Some(feat) = doc.features.iter().find(|f| f.id == fid) {
            if is_explicit_kss_feature(feat) {
                return (
                    CoolantPassageRole::ExplicitKssFeature,
                    Some(feat.name.clone()),
                    format!(
                        "Explicit KSS/coolant flushing feature '{}' (#{})",
                        feat.name, feat.id
                    ),
                );
            }
            if let Some(reason) = is_bolt_or_fastener_feature(feat) {
                return (
                    CoolantPassageRole::BoltOrFastenerHoleExcluded,
                    Some(feat.name.clone()),
                    reason,
                );
            }
            return (
                CoolantPassageRole::CandidateThroughHoleUnconfirmed,
                Some(feat.name.clone()),
                format!(
                    "Unconfirmed bore candidate from feature '{}' (#{}) — explicit user confirmation required",
                    feat.name, feat.id
                ),
            );
        }
    }

    (
        CoolantPassageRole::CandidateThroughHoleUnconfirmed,
        None,
        "Unconfirmed neutral/imported internal bore — explicit user confirmation required"
            .to_string(),
    )
}

/// Resolves the exact originating unsuppressed parametric hole feature (`CircularHolePattern` or
/// `HoleWizard`) for a live cylindrical bore when `TnpRegistry` fell back to `TnpRole::Unknown`
/// (e.g., after a downstream 3D helical thread cut that did not emit OCCT `BRepTools_History` for
/// unmodified faces). Uses strict 3D axis alignment, coaxial offset, diameter, and axial-span match.
fn resolve_parametric_hole_feature_for_bore(
    doc: &PartDocument,
    bore_origin: [f64; 3],
    bore_axis: [f64; 3],
    bore_dia_mm: f64,
    bore_len_mm: f64,
) -> Option<u32> {
    let mut best_match: Option<(f64, u32)> = None;

    let check_candidate_hole = |best: &mut Option<(f64, u32)>,
                                feat_id: u32,
                                hole_origin: [f64; 3],
                                hole_dir: [f64; 3],
                                hole_dia_mm: f64,
                                hole_depth_mm: f64,
                                through_all: bool| {
        let Some(unit_dir) = normalize3(hole_dir) else {
            return;
        };
        let align = dot3(bore_axis, unit_dir).abs();
        if align < 0.995 {
            return;
        }
        let dia_diff = (bore_dia_mm - hole_dia_mm).abs();
        if dia_diff > 0.20 {
            return;
        }
        let axis_dist = point_to_line_dist(bore_origin, hole_origin, unit_dir);
        if axis_dist > 0.45 {
            return;
        }
        let len_penalty = if through_all {
            0.0
        } else {
            let len_diff = (bore_len_mm - hole_depth_mm).abs();
            // Reject shallow balance holes vs deep KSS bores even if near the same diameter
            if len_diff > (hole_depth_mm * 0.25).max(3.5) {
                return;
            }
            len_diff * 0.05
        };
        let score = axis_dist + dia_diff * 2.0 + len_penalty;
        if best.is_none_or(|(best_s, _)| score < best_s) {
            *best = Some((score, feat_id));
        }
    };

    for feat in &doc.features {
        if feat.suppressed {
            continue;
        }
        match &feat.kind {
            FeatureKind::CircularHolePattern {
                plane,
                bolt_circle_dia_mm,
                hole_dia_mm,
                count,
                start_angle_deg,
                depth_mm,
                through_all,
            } => {
                if !plane.is_valid() || *count == 0 || *count > 256 {
                    continue;
                }
                let frame = plane.to_frame();
                let bcr = 0.5 * *bolt_circle_dia_mm;
                let n = *count;
                for i in 0..n {
                    let ang = (*start_angle_deg + (i as f64) * 360.0 / (n as f64)).to_radians();
                    let cx = bcr * ang.cos();
                    let cy = bcr * ang.sin();
                    let origin = frame.to_world(cx, cy).to_array();
                    check_candidate_hole(
                        &mut best_match,
                        feat.id,
                        origin,
                        frame.normal,
                        *hole_dia_mm,
                        *depth_mm,
                        *through_all,
                    );
                }
            }
            FeatureKind::HoleWizard {
                plane,
                x_mm,
                y_mm,
                diameter_mm,
                depth_mm,
                through_all,
                counterbore_dia_mm,
                counterbore_depth_mm,
                ..
            } => {
                if !plane.is_valid() {
                    continue;
                }
                let frame = plane.to_frame();
                let origin = frame.to_world(*x_mm, *y_mm).to_array();
                check_candidate_hole(
                    &mut best_match,
                    feat.id,
                    origin,
                    frame.normal,
                    *diameter_mm,
                    *depth_mm,
                    *through_all,
                );
                if *counterbore_dia_mm > 0.0 && *counterbore_depth_mm > 0.0 {
                    check_candidate_hole(
                        &mut best_match,
                        feat.id,
                        origin,
                        frame.normal,
                        *counterbore_dia_mm,
                        *counterbore_depth_mm,
                        false,
                    );
                }
            }
            _ => {}
        }
    }

    best_match.map(|(_, fid)| fid)
}

/// Discovers all internal cylindrical bore candidates (`Ø1..24 mm`) on a rebuilt `PartDocument`,
/// classifying each bore strictly into `ExplicitKssFeature`, `BoltOrFastenerHoleExcluded`, or
/// `CandidateThroughHoleUnconfirmed`, and returns `(candidates, live_canonical_brep_sha256)`.
pub fn discover_coolant_passage_candidates(
    doc: &PartDocument,
    build: Option<&RebuildOutput>,
) -> (Vec<CoolantPassageCandidate>, Option<String>) {
    let owned_build;
    let out = match build {
        Some(b) => b,
        None => {
            owned_build = doc.rebuild(0.3);
            &owned_build
        }
    };

    let live_sha = out
        .solid
        .as_ref()
        .and_then(|s| s.canonical_brep_sha256().ok());

    let mp = &out.mass_props;
    let part_bmin = mp.bbox_min;
    let part_bmax = mp.bbox_max;

    // Group coaxial internal cylindrical faces (r in 0.5..=12.0 mm -> Ø1..24 mm bores)
    // so split half-cylinders on the same axis count as a single physical bore.
    let mut bores: Vec<DetectedBoreGroup> = Vec::new();
    for face in &out.mesh.faces {
        if !face.is_cylindrical || !face.is_internal {
            continue;
        }
        if !face.radius_mm.is_finite() || !(0.5..=12.0).contains(&face.radius_mm) {
            continue;
        }
        if !face.area_mm2.is_finite() || face.area_mm2 < 3.0 {
            continue;
        }
        // Exclude concave fillet blends (quarter-cylinder edge fillets are NEVER bores!).
        if let Some(key) = out.tnp_registry.face_id_to_key.get(&face.id) {
            if key.role == TnpRole::FilletBlend {
                continue;
            }
            if key.role != TnpRole::Imported
                && key.feature_id > 0
                && doc
                    .features
                    .iter()
                    .find(|f| f.id == key.feature_id)
                    .is_some_and(|f| matches!(f.kind, FeatureKind::Fillet { .. }))
            {
                continue;
            }
        }
        let u_span = if face.cyl_u_span_rad.is_finite() && face.cyl_u_span_rad > 0.0 {
            face.cyl_u_span_rad
        } else {
            0.0
        };
        let Some(dir) = normalize3([
            f64::from(face.normal[0]),
            f64::from(face.normal[1]),
            f64::from(face.normal[2]),
        ]) else {
            continue;
        };
        let orig = face.axis_origin_f64.unwrap_or([
            f64::from(face.axis_origin[0]),
            f64::from(face.axis_origin[1]),
            f64::from(face.axis_origin[2]),
        ]);
        if !orig.iter().all(|v| v.is_finite()) {
            continue;
        }
        let fbmin = face.bbox_min_f64.unwrap_or([
            f64::from(face.bbox_min[0]),
            f64::from(face.bbox_min[1]),
            f64::from(face.bbox_min[2]),
        ]);
        let fbmax = face.bbox_max_f64.unwrap_or([
            f64::from(face.bbox_max[0]),
            f64::from(face.bbox_max[1]),
            f64::from(face.bbox_max[2]),
        ]);
        let (p_min, p_max) = project_bbox_onto_dir(fbmin, fbmax, dir);

        let mut merged = false;
        for grp in &mut bores {
            let align = dot3(grp.axis_dir, dir).abs();
            let rad_close = (grp.radius_mm - face.radius_mm).abs() <= 0.2;
            let axis_dist = point_to_line_dist(orig, grp.axis_origin, grp.axis_dir);
            if align > 0.985 && rad_close && axis_dist <= 0.5 {
                let (gp_min, gp_max) = project_bbox_onto_dir(fbmin, fbmax, grp.axis_dir);
                grp.min_proj = grp.min_proj.min(gp_min);
                grp.max_proj = grp.max_proj.max(gp_max);
                grp.total_area_mm2 += face.area_mm2;
                grp.total_u_span_rad += u_span;
                grp.has_closed_circular_edge |= face.has_closed_circular_edge;
                if !grp.face_ids.contains(&face.id) {
                    grp.face_ids.push(face.id);
                }
                merged = true;
                break;
            }
        }
        if !merged {
            bores.push(DetectedBoreGroup {
                face_ids: vec![face.id],
                axis_origin: orig,
                axis_dir: dir,
                radius_mm: face.radius_mm,
                min_proj: p_min,
                max_proj: p_max,
                total_area_mm2: face.area_mm2,
                total_u_span_rad: u_span,
                has_closed_circular_edge: face.has_closed_circular_edge,
            });
        }
    }

    let mut candidates: Vec<CoolantPassageCandidate> = Vec::with_capacity(bores.len());
    for mut grp in bores {
        let span = (grp.max_proj - grp.min_proj).abs();
        let is_genuine_bore = if grp.has_closed_circular_edge {
            true
        } else if grp.total_u_span_rad > 0.0 {
            // Genuine cylindrical bores wrap at least ~270 deg (rejecting 90/180 deg concave fillets/slots).
            grp.total_u_span_rad >= 1.5 * PI - 0.1
        } else if span > 0.5 {
            let full_cyl_area = 2.0 * PI * grp.radius_mm.max(0.25) * span;
            grp.total_area_mm2 >= 0.70 * full_cyl_area
        } else {
            false
        };
        if !is_genuine_bore {
            continue;
        }
        grp.face_ids.sort_unstable();
        let Some(&primary_face_id) = grp.face_ids.first() else {
            continue;
        };
        let tnp_face_key = grp
            .face_ids
            .iter()
            .find_map(|fid| out.tnp_registry.face_id_to_key.get(fid).cloned());
        let area_len = grp.total_area_mm2 / (2.0 * PI * grp.radius_mm.max(0.25));
        let length_mm = if span > 0.5 { span } else { area_len };
        let diameter_mm = 2.0 * grp.radius_mm;

        let tnp_feature_id = tnp_face_key
            .as_ref()
            .filter(|k| {
                k.role != TnpRole::Imported && k.role != TnpRole::Unknown && k.feature_id > 0
            })
            .map(|k| k.feature_id)
            .filter(|fid| {
                doc.features
                    .iter()
                    .find(|f| f.id == *fid)
                    .is_some_and(is_bore_generating_feature)
            });
        let feature_id = tnp_feature_id.or_else(|| {
            resolve_parametric_hole_feature_for_bore(
                doc,
                grp.axis_origin,
                grp.axis_dir,
                diameter_mm,
                length_mm,
            )
        });
        let (role, feature_name, role_reason) =
            classify_bore_candidate(doc, out, &grp.face_ids, feature_id);

        let (part_lo, part_hi) = project_bbox_onto_dir(part_bmin, part_bmax, grp.axis_dir);
        let part_span = (part_hi - part_lo).abs();
        let feat_through = feature_id
            .and_then(|fid| doc.features.iter().find(|f| f.id == fid))
            .is_some_and(|f| match f.kind {
                FeatureKind::ExtrudeCut { through_all, .. }
                | FeatureKind::HoleWizard { through_all, .. }
                | FeatureKind::CircularHolePattern { through_all, .. } => through_all,
                _ => false,
            });
        let is_through_bore = feat_through || (part_span > 1.0 && span >= 0.95 * part_span);

        candidates.push(CoolantPassageCandidate {
            face_id: primary_face_id,
            all_face_ids: grp.face_ids,
            feature_id,
            feature_name,
            tnp_face_key,
            diameter_mm,
            length_mm,
            axis: grp.axis_dir,
            axis_origin_mm: grp.axis_origin,
            is_through_bore,
            role,
            role_reason,
        });
    }

    candidates.sort_by_key(|c| c.face_id);
    (candidates, live_sha)
}

/// Explicitly confirms one or more live B-Rep bore face IDs as geometry-bound coolant passages,
/// verifying each face against the live rebuilt solid and locking `expected_geometry_brep_sha256`.
pub fn confirm_coolant_passages_for_part(
    doc: &PartDocument,
    build: Option<&RebuildOutput>,
    cfg: &mut OpenFoamConfig,
    face_ids: &[u32],
    confirmed_by: Option<&str>,
) -> Result<Vec<CoolantPassageCandidate>, CoreError> {
    if face_ids.is_empty() {
        return Err(CoreError::InvalidDocument(
            "Bestätigung von KSS-Kanälen fehlgeschlagen: mindestens eine B-Rep-Bohrungsfläche (face_id) erforderlich."
                .into(),
        ));
    }

    let owned_build;
    let out = match build {
        Some(b) => b,
        None => {
            owned_build = doc.rebuild(0.3);
            &owned_build
        }
    };
    let solid = out.solid.as_ref().ok_or_else(|| {
        CoreError::InvalidDocument(
            "Bestätigung von KSS-Kanälen fehlgeschlagen: kein gültiger B-Rep-Festkörper vorhanden."
                .into(),
        )
    })?;
    let live_sha = solid.canonical_brep_sha256().map_err(|e| {
        CoreError::InvalidDocument(format!(
            "Kanonischer B-Rep-SHA-256 konnte nicht berechnet werden: {e}"
        ))
    })?;

    let (mut candidates, _) = discover_coolant_passage_candidates(doc, Some(out));
    let mut confirmed: Vec<CoolantPassageCandidate> = Vec::new();
    let mut bindings: Vec<ConfirmedCoolantPassageBinding> = Vec::new();
    let mut canonical_face_ids: Vec<u32> = Vec::new();

    for &fid in face_ids {
        let Some(cand) = candidates
            .iter_mut()
            .find(|c| c.face_id == fid || c.all_face_ids.contains(&fid))
        else {
            return Err(CoreError::InvalidDocument(format!(
                "Fläche face_id={fid} entspricht keiner internen zylindrischen Bohrung am aktuellen B-Rep."
            )));
        };
        if canonical_face_ids.contains(&cand.face_id) {
            continue;
        }
        cand.role = CoolantPassageRole::UserConfirmedGeometryBound;
        cand.role_reason = match confirmed_by {
            Some(who) if !who.trim().is_empty() => format!(
                "User-confirmed coolant passage bound to live face #{} (confirmed by {})",
                cand.face_id,
                who.trim()
            ),
            _ => format!(
                "User-confirmed coolant passage bound to live face #{}",
                cand.face_id
            ),
        };
        canonical_face_ids.push(cand.face_id);
        bindings.push(ConfirmedCoolantPassageBinding {
            face_id: cand.face_id,
            feature_id: cand.feature_id,
            tnp_face_key: cand.tnp_face_key.clone(),
            expected_diameter_mm: Some(cand.diameter_mm),
            expected_length_mm: Some(cand.length_mm),
            confirmed_by: confirmed_by.map(|s| s.trim().to_string()),
        });
        confirmed.push(cand.clone());
    }

    let count = confirmed.len() as u32;
    let mean_dia = confirmed.iter().map(|c| c.diameter_mm).sum::<f64>() / (count as f64);
    let mean_len = confirmed.iter().map(|c| c.length_mm).sum::<f64>() / (count as f64);

    cfg.flush_bore_count = count;
    cfg.flush_bore_dia_mm = mean_dia;
    cfg.flush_bore_length_mm = mean_len;
    cfg.passage_provenance = CoolantPassageProvenance::UserConfirmedGeometryBound;
    cfg.discovered_candidates = candidates;
    cfg.confirmed_passages = confirmed.clone();
    cfg.confirmed_passage_face_ids = canonical_face_ids;
    cfg.confirmed_passage_bindings = bindings;
    cfg.expected_geometry_brep_sha256 = Some(live_sha);

    Ok(confirmed)
}

/// Infers realistic OpenFOAM CFD dimensions and ONLY explicitly confirmed KSS coolant/flushing
/// passages directly from a rebuilt `PartDocument` B-Rep.
///
/// Integrity guarantees:
/// - NEVER fabricates phantom `6 × Ø5 mm` channels on a solid block with `0` holes.
/// - NEVER promotes mounting/bolt holes (e.g. DN110 `6 × Ø10.5` bolt circle) or unconfirmed
///   through-holes into confirmed KSS coolant passages.
/// - Exposes every discovered internal cylindrical bore in `discovered_candidates` with its
///   explicit [`CoolantPassageRole`] and locks `expected_geometry_brep_sha256` to the live solid.
pub fn infer_openfoam_config_from_part(
    doc: &PartDocument,
    build: Option<&RebuildOutput>,
) -> OpenFoamConfig {
    let mut cfg = OpenFoamConfig {
        flush_bore_count: 0,
        flush_bore_dia_mm: 0.0,
        flush_bore_length_mm: 0.0,
        passage_provenance: CoolantPassageProvenance::NoneConfirmed,
        discovered_candidates: Vec::new(),
        confirmed_passages: Vec::new(),
        confirmed_passage_face_ids: Vec::new(),
        confirmed_passage_bindings: Vec::new(),
        expected_geometry_brep_sha256: None,
        ..OpenFoamConfig::default()
    };
    let safe = sanitize_case_identifier(&doc.name);
    if !safe.is_empty() {
        cfg.case_name = format!("{safe}_cfd");
    }

    let owned_build;
    let out = match build {
        Some(b) => b,
        None => {
            owned_build = doc.rebuild(0.3);
            &owned_build
        }
    };

    let mp = &out.mass_props;
    let dx = (mp.bbox_max[0] - mp.bbox_min[0]).abs();
    let dy = (mp.bbox_max[1] - mp.bbox_min[1]).abs();
    let dz = (mp.bbox_max[2] - mp.bbox_min[2]).abs();
    let outer_d = dx.max(dz);
    if outer_d.is_finite() && outer_d > 1.0 {
        cfg.outer_diameter_mm = outer_d;
    }
    if dy.is_finite() && dy > 1.0 {
        cfg.body_length_mm = dy;
    }

    let (candidates, live_sha) = discover_coolant_passage_candidates(doc, Some(out));
    cfg.expected_geometry_brep_sha256 = live_sha;
    cfg.discovered_candidates = candidates.clone();

    let explicit_kss: Vec<CoolantPassageCandidate> = candidates
        .into_iter()
        .filter(|c| c.role == CoolantPassageRole::ExplicitKssFeature)
        .collect();

    if !explicit_kss.is_empty() {
        let count = explicit_kss.len() as u32;
        let mean_dia = explicit_kss.iter().map(|b| b.diameter_mm).sum::<f64>() / (count as f64);
        let mean_len = explicit_kss.iter().map(|b| b.length_mm).sum::<f64>() / (count as f64);

        cfg.flush_bore_count = count;
        cfg.flush_bore_dia_mm = mean_dia.clamp(0.5, 24.0);
        cfg.flush_bore_length_mm = mean_len.clamp(0.5, cfg.body_length_mm.max(10.0));
        cfg.passage_provenance = CoolantPassageProvenance::ExplicitKssFeature;
        cfg.confirmed_passages = explicit_kss;
    }

    cfg
}

// ============================================================================
// 3. Analytical KSS Pipe Flow, Poiseuille Gap Leakage & Rotating Windage
// ============================================================================

/// Instant analytical CFD assessment of KSS flushing jets, gap leakage, and chuck windage.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamQuickResult {
    pub fluid_name: String,
    pub supply_pressure_bar: f64,
    pub spindle_rpm: f64,
    pub reynolds_bore: f64,
    pub flow_regime: String,
    pub jet_velocity_m_s: f64,
    pub total_flow_l_min: f64,
    pub pressure_drop_bar: f64,
    pub outlet_pressure_bar: f64,
    /// Pipe wall Darcy-Weisbach friction pressure loss (`f * L/D * 0.5 * rho * v^2`) in `bar`.
    #[serde(default)]
    pub friction_loss_bar: f64,
    /// Bore entrance minor loss (`K_entrance * 0.5 * rho * v^2`) in `bar`.
    #[serde(default)]
    pub entrance_loss_bar: f64,
    /// Exit jet kinetic/dynamic pressure (`K_exit * 0.5 * rho * v^2`) in `bar`.
    #[serde(default)]
    pub exit_jet_dynamic_pressure_bar: f64,
    /// Total consistent hydraulic balance `friction + entrance + exit_jet_dynamic == supply_pressure_bar`.
    #[serde(default)]
    pub total_loss_balance_bar: f64,
    /// Relative energy-balance closure error `|total_loss_balance_bar - supply_pressure_bar| / supply_pressure_bar`.
    #[serde(default)]
    pub energy_balance_error_rel: f64,
    /// `true` iff hydraulic energy balance closes within `1e-4` relative tolerance and all physical rates are finite.
    #[serde(default)]
    pub conservation_passed: bool,
    pub gap_leakage_ml_min: f64,
    pub chip_ingress_risk: bool,
    pub windage_power_loss_w: f64,
    pub windage_torque_nm: f64,
    /// Legacy 1D hydraulic screening index (`0..100`, mirrors `screening_index_0_100` for
    /// backward compatibility — strictly a 1D screening estimate, NEVER a verified 3D CFD score!).
    pub chip_evacuation_score: f64,
    /// Explicit 1D analytical hydraulic screening index (`0..100`) — screening estimate ONLY,
    /// NOT a verified 3D CFD score.
    #[serde(default)]
    pub screening_index_0_100: f64,
    /// Verified 3D CFD score (`0..100`), strictly `None` unless a real 3D OpenFOAM solver run
    /// converged with verified mass conservation (`overall_verdict == OpenFoamOverallVerdict::Pass`).
    /// Always `None` for 1D screening (`OpenFoamQuickResult`).
    #[serde(default)]
    pub verified_cfd_score: Option<f64>,
    /// `true` if any invalid input parameter had to be substituted with a fallback default
    /// (always `false` for [`compute_kss_windage_analysis_strict`]).
    #[serde(default)]
    pub used_fallback_defaults: bool,
    /// Explicit input-validation warnings (empty when all inputs passed strict validation).
    #[serde(default)]
    pub input_warnings: Vec<String>,
    /// Unmistakable top-level verdict (`NotVerified` for valid 1D screening — NEVER `Pass`; `Fail` on invalid regime/binding).
    #[serde(default)]
    pub overall_verdict: OpenFoamOverallVerdict,
    /// Flushing-specific hydraulic screening verdict.
    #[serde(default)]
    pub flushing_verdict: FlushingVerdict,
    /// Layer 1: Explicitly scoped 1D analytical hydraulic screening estimate metadata.
    #[serde(default)]
    pub estimation: OpenFoamAnalyticalEstimation,
    /// Layer 2: Physical validity of the incompressible pipe / `simpleFoam` model (Mach & pressure ratio).
    #[serde(default)]
    pub model_validity: OpenFoamModelValidity,
    /// Layer 3: Case export & solver launch suitability and geometry binding check.
    #[serde(default)]
    pub case_suitability: OpenFoamCaseSuitability,
    /// Layer 4: 3D solver execution lifecycle outcome (`NotRun` for quick 1D screening).
    #[serde(default)]
    pub solver_outcome: OpenFoamSolverOutcome,
    /// All cylindrical bore candidates discovered on the part (when inferred from part geometry).
    #[serde(default)]
    pub discovered_candidates: Vec<CoolantPassageCandidate>,
    /// Confirmed active coolant passages bound to live geometry.
    #[serde(default)]
    pub confirmed_passages: Vec<CoolantPassageCandidate>,
    pub verdict_de: String,
    pub recommendations_de: Vec<String>,
}

/// Strictly validates [`OpenFoamConfig`] and computes incompressible KSS pipe flow, annular
/// Poiseuille gap leakage, and rotating windage WITHOUT silent fallback parameter substitution.
/// Use this for MCP, optimization, case export, and engineering verification.
pub fn compute_kss_windage_analysis_strict(
    cfg: &OpenFoamConfig,
) -> Result<OpenFoamQuickResult, String> {
    let valid = validate_openfoam_config(cfg)?;
    Ok(compute_kss_windage_from_validated(
        &valid,
        false,
        Vec::new(),
    ))
}

/// Lenient preview wrapper for interactive UI sliders: validates inputs first and, only if an
/// input is invalid/out-of-range, explicitly records `used_fallback_defaults = true` and populates
/// `input_warnings` so substituted assumptions are NEVER hidden from the engineer.
pub fn compute_kss_windage_analysis(cfg: &OpenFoamConfig) -> OpenFoamQuickResult {
    if let Ok(valid) = validate_openfoam_config(cfg) {
        return compute_kss_windage_from_validated(&valid, false, Vec::new());
    }

    let mut input_warnings = Vec::new();
    let supply_pressure_bar =
        if cfg.supply_pressure_bar.is_finite() && cfg.supply_pressure_bar >= 0.0 {
            cfg.supply_pressure_bar
        } else {
            input_warnings.push(format!(
                "Ersatzwert verwendet: supply_pressure_bar ({}) -> 0.0 bar",
                cfg.supply_pressure_bar
            ));
            0.0
        };
    let spindle_rpm = if cfg.spindle_rpm.is_finite() && cfg.spindle_rpm >= 0.0 {
        cfg.spindle_rpm
    } else {
        input_warnings.push(format!(
            "Ersatzwert verwendet: spindle_rpm ({}) -> 0.0 U/min",
            cfg.spindle_rpm
        ));
        0.0
    };
    let flush_bore_dia_mm = if cfg.flush_bore_dia_mm.is_finite() && cfg.flush_bore_dia_mm > 0.1 {
        cfg.flush_bore_dia_mm
    } else {
        if cfg.flush_bore_count > 0 {
            input_warnings.push(format!(
                "Ersatzwert verwendet: flush_bore_dia_mm ({}) -> 5.0 mm (starker d⁴-Einfluss!)",
                cfg.flush_bore_dia_mm
            ));
        }
        5.0
    };
    let flush_bore_length_mm =
        if cfg.flush_bore_length_mm.is_finite() && cfg.flush_bore_length_mm > 0.1 {
            cfg.flush_bore_length_mm
        } else {
            if cfg.flush_bore_count > 0 {
                input_warnings.push(format!(
                    "Ersatzwert verwendet: flush_bore_length_mm ({}) -> 85.0 mm",
                    cfg.flush_bore_length_mm
                ));
            }
            85.0
        };
    let bore_roughness_um = if cfg.bore_roughness_um.is_finite() && cfg.bore_roughness_um >= 0.0 {
        cfg.bore_roughness_um
    } else {
        input_warnings.push(format!(
            "Ersatzwert verwendet: bore_roughness_um ({}) -> 3.2 µm",
            cfg.bore_roughness_um
        ));
        3.2
    };
    let outer_diameter_mm = if cfg.outer_diameter_mm.is_finite() && cfg.outer_diameter_mm > 1.0 {
        cfg.outer_diameter_mm
    } else {
        input_warnings.push(format!(
            "Ersatzwert verwendet: outer_diameter_mm ({}) -> 165.0 mm",
            cfg.outer_diameter_mm
        ));
        165.0
    };
    let body_length_mm = if cfg.body_length_mm.is_finite() && cfg.body_length_mm > 1.0 {
        cfg.body_length_mm
    } else {
        input_warnings.push(format!(
            "Ersatzwert verwendet: body_length_mm ({}) -> 111.0 mm",
            cfg.body_length_mm
        ));
        111.0
    };
    let joint_gap_um = if cfg.joint_gap_um.is_finite() && cfg.joint_gap_um >= 0.0 {
        cfg.joint_gap_um
    } else {
        input_warnings.push(format!(
            "Ersatzwert verwendet: joint_gap_um ({}) -> 0.0 µm",
            cfg.joint_gap_um
        ));
        0.0
    };
    let gap_seal_length_mm = if cfg.gap_seal_length_mm.is_finite() && cfg.gap_seal_length_mm > 0.1 {
        cfg.gap_seal_length_mm
    } else {
        if joint_gap_um > 0.0 {
            input_warnings.push(format!(
                "Ersatzwert verwendet: gap_seal_length_mm ({}) -> 18.0 mm",
                cfg.gap_seal_length_mm
            ));
        }
        18.0
    };

    if let CoolantFluid::Custom {
        density_kg_m3,
        kinematic_viscosity_m2_s,
        ..
    } = &cfg.fluid
    {
        if !density_kg_m3.is_finite() || *density_kg_m3 <= 0.0 {
            input_warnings.push(format!(
                "Ersatzwert verwendet: custom fluid density_kg_m3 ({density_kg_m3}) -> 995.0 kg/m³"
            ));
        }
        if !kinematic_viscosity_m2_s.is_finite() || *kinematic_viscosity_m2_s <= 0.0 {
            input_warnings.push(format!(
                "Ersatzwert verwendet: custom fluid kinematic_viscosity_m2_s ({kinematic_viscosity_m2_s}) -> 1.2e-6 m²/s"
            ));
        }
    }

    let valid = ValidatedOpenFoamConfig {
        fluid_name: cfg.fluid.label_de(),
        rho_kg_m3: cfg.fluid.density_kg_m3().max(1e-3),
        nu_m2_s: cfg.fluid.kinematic_viscosity_m2_s().max(1e-12),
        speed_of_sound_m_s: cfg.fluid.speed_of_sound_m_s(),
        is_compressible_gas: cfg.fluid.is_compressible_gas(),
        supply_pressure_bar,
        spindle_rpm,
        flush_bore_count: cfg.flush_bore_count,
        flush_bore_dia_mm,
        flush_bore_length_mm,
        bore_roughness_um,
        outer_diameter_mm,
        body_length_mm,
        joint_gap_um,
        gap_seal_length_mm,
        passage_provenance: cfg.passage_provenance,
        discovered_candidates: cfg.discovered_candidates.clone(),
        confirmed_passages: cfg.confirmed_passages.clone(),
        expected_geometry_brep_sha256: cfg.expected_geometry_brep_sha256.clone(),
    };
    compute_kss_windage_from_validated(&valid, !input_warnings.is_empty(), input_warnings)
}

fn evaluate_model_validity(
    vcfg: &ValidatedOpenFoamConfig,
    raw_jet_velocity_m_s: f64,
) -> OpenFoamModelValidity {
    let c_sound = vcfg.speed_of_sound_m_s.max(1.0);
    let mach_number = if raw_jet_velocity_m_s.is_finite() {
        raw_jet_velocity_m_s.abs() / c_sound
    } else {
        f64::INFINITY
    };
    let pressure_ratio = (AMBIENT_PRESSURE_BAR + vcfg.supply_pressure_bar) / AMBIENT_PRESSURE_BAR;

    let mach_violated = !mach_number.is_finite() || mach_number >= MAX_INCOMPRESSIBLE_MACH;
    let gas_pr_violated = vcfg.is_compressible_gas
        && (!pressure_ratio.is_finite() || pressure_ratio > MAX_INCOMPRESSIBLE_GAS_PRESSURE_RATIO);

    if mach_violated || gas_pr_violated {
        let mut details: Vec<String> = Vec::new();
        if mach_violated {
            details.push(format!(
                "Ma = {mach_number:.3} >= {MAX_INCOMPRESSIBLE_MACH:.2} (raw incompressible v = {raw_jet_velocity_m_s:.2} m/s vs c_sound = {c_sound:.1} m/s)"
            ));
        }
        if gas_pr_violated {
            details.push(format!(
                "gas pressure ratio P_abs/P_atm = {pressure_ratio:.3} > {MAX_INCOMPRESSIBLE_GAS_PRESSURE_RATIO:.2} (supply ΔP = {:.2} bar)",
                vcfg.supply_pressure_bar
            ));
        }
        OpenFoamModelValidity {
            status: OpenFoamModelValidityStatus::IncompressibleModelInvalidCompressibleRegime,
            incompressible_model_valid: false,
            is_compressible_gas: vcfg.is_compressible_gas,
            speed_of_sound_m_s: c_sound,
            evaluated_jet_velocity_m_s: raw_jet_velocity_m_s,
            mach_number,
            max_incompressible_mach: MAX_INCOMPRESSIBLE_MACH,
            pressure_ratio,
            max_incompressible_gas_pressure_ratio: MAX_INCOMPRESSIBLE_GAS_PRESSURE_RATIO,
            reason: format!(
                "Incompressible pipe flow & OpenFOAM simpleFoam/incompressibleFluid are physically INVALID in the compressible/high-Mach regime ({}); no compressible CFD solver is provided.",
                details.join("; ")
            ),
        }
    } else {
        OpenFoamModelValidity {
            status: OpenFoamModelValidityStatus::IncompressibleValid,
            incompressible_model_valid: true,
            is_compressible_gas: vcfg.is_compressible_gas,
            speed_of_sound_m_s: c_sound,
            evaluated_jet_velocity_m_s: raw_jet_velocity_m_s,
            mach_number,
            max_incompressible_mach: MAX_INCOMPRESSIBLE_MACH,
            pressure_ratio,
            max_incompressible_gas_pressure_ratio: MAX_INCOMPRESSIBLE_GAS_PRESSURE_RATIO,
            reason: format!(
                "Low-Mach incompressible regime satisfied (Ma = {mach_number:.4} < {MAX_INCOMPRESSIBLE_MACH:.2}, c_sound = {c_sound:.1} m/s, P_abs/P_atm = {pressure_ratio:.3})."
            ),
        }
    }
}

fn compute_kss_windage_from_validated(
    vcfg: &ValidatedOpenFoamConfig,
    used_fallback_defaults: bool,
    mut input_warnings: Vec<String>,
) -> OpenFoamQuickResult {
    let rho = vcfg.rho_kg_m3;
    let nu = vcfg.nu_m2_s;
    let mu = rho * nu;

    let supply_pressure_bar = vcfg.supply_pressure_bar;
    let dp_pa = supply_pressure_bar * 1.0e5;

    let spindle_rpm = vcfg.spindle_rpm;
    let omega = 2.0 * PI * spindle_rpm / 60.0;

    let bore_count = vcfg.flush_bore_count;
    let d_m = vcfg.flush_bore_dia_mm * 1.0e-3;
    let l_m = vcfg.flush_bore_length_mm * 1.0e-3;
    let l_over_d = l_m / d_m;

    let rel_roughness = ((vcfg.bore_roughness_um * 1.0e-6) / d_m).clamp(1.0e-6, 0.05);
    // K_total = K_entrance (0.5) + K_exit_jet (1.0) = 1.5
    const K_ENTRANCE: f64 = 0.5;
    const K_TOTAL: f64 = 1.5;

    // 1. Fixed-point solution of Δp = (f(Re) * L/D + K_TOTAL) * 0.5 * ρ * v²
    let (raw_jet_velocity_m_s, raw_reynolds_bore, f_darcy) = if dp_pa <= 0.0 || bore_count == 0 {
        (0.0, 0.0, 0.0)
    } else {
        let mut v = (2.0 * dp_pa / (rho * (0.025 * l_over_d + K_TOTAL))).sqrt();
        let mut re = v * d_m / nu;
        let mut f = darcy_friction_factor(re, rel_roughness);
        for _ in 0..80 {
            re = (v * d_m / nu).max(1.0e-9);
            f = darcy_friction_factor(re, rel_roughness);
            let denom = rho * (f * l_over_d + K_TOTAL);
            let v_new = (2.0 * dp_pa / denom).sqrt();
            let err = (v_new - v).abs();
            v = 0.5 * v + 0.5 * v_new;
            if err <= 1.0e-10 * v.max(1.0) {
                re = v * d_m / nu;
                f = darcy_friction_factor(re, rel_roughness);
                break;
            }
        }
        (v, re, f)
    };

    // Layer 2: Physical validity check (speed of sound, Mach number, gas pressure ratio).
    let model_validity = evaluate_model_validity(vcfg, raw_jet_velocity_m_s);

    // Fail-closed suppression of unphysical supersonic/compressible incompressible-formula outputs:
    // keep raw diagnostic velocity inside `model_validity.evaluated_jet_velocity_m_s` and `mach_number`,
    // while zeroing reported flow rates so downstream consumers never treat Mach 6 incompressible numbers as valid.
    let (jet_velocity_m_s, reynolds_bore) = if model_validity.incompressible_model_valid {
        (raw_jet_velocity_m_s, raw_reynolds_bore)
    } else {
        input_warnings.push(model_validity.reason.clone());
        (0.0, 0.0)
    };

    let flow_regime = if !model_validity.incompressible_model_valid {
        format!(
            "UNGÜLTIG: Kompressibles Regime (Ma = {:.2} >= {:.2}, P_abs/P_atm = {:.2})",
            model_validity.mach_number,
            model_validity.max_incompressible_mach,
            model_validity.pressure_ratio
        )
    } else if reynolds_bore <= 1.0e-6 {
        "Kein Durchfluss".to_string()
    } else if reynolds_bore < 2300.0 {
        "Laminar (Re < 2300)".to_string()
    } else if reynolds_bore < 4000.0 {
        "Übergangsbereich (2300 ≤ Re < 4000)".to_string()
    } else {
        "Turbulent (Re ≥ 4000)".to_string()
    };

    let bore_area_m2 = 0.25 * PI * d_m * d_m;
    let total_flow_m3_s =
        if !model_validity.incompressible_model_valid || bore_count == 0 || jet_velocity_m_s == 0.0
        {
            0.0
        } else {
            (bore_count as f64) * bore_area_m2 * jet_velocity_m_s
        };
    let total_flow_l_min = total_flow_m3_s * 60_000.0;

    // Consistent hydraulic energy balance from UNCLAMPED physical loss terms so conservation
    // violations are NEVER masked by cascading `.min(supply_pressure_bar)` clamps!
    // supply_pressure_bar == friction_loss_bar + entrance_loss_bar + exit_jet_dynamic_pressure_bar
    // where K_TOTAL = K_ENTRANCE (0.5) + K_EXIT (1.0) = 1.5.
    const K_EXIT: f64 = 1.0;
    let q_dyn_pa = 0.5 * rho * jet_velocity_m_s * jet_velocity_m_s;
    let raw_friction_loss_bar = if model_validity.incompressible_model_valid {
        f_darcy * l_over_d * q_dyn_pa * 1.0e-5
    } else {
        0.0
    };
    let raw_entrance_loss_bar = if model_validity.incompressible_model_valid {
        K_ENTRANCE * q_dyn_pa * 1.0e-5
    } else {
        0.0
    };
    let raw_exit_jet_bar = if model_validity.incompressible_model_valid {
        K_EXIT * q_dyn_pa * 1.0e-5
    } else {
        0.0
    };
    let total_loss_balance_bar = raw_friction_loss_bar + raw_entrance_loss_bar + raw_exit_jet_bar;
    let friction_loss_bar = raw_friction_loss_bar.max(0.0);
    let entrance_loss_bar = raw_entrance_loss_bar.max(0.0);
    let pressure_drop_bar = friction_loss_bar + entrance_loss_bar;
    let exit_jet_dynamic_pressure_bar = raw_exit_jet_bar.max(0.0);
    let outlet_pressure_bar = if model_validity.incompressible_model_valid {
        (supply_pressure_bar - pressure_drop_bar).max(0.0)
    } else {
        0.0
    };
    let energy_balance_error_rel = if model_validity.incompressible_model_valid
        && supply_pressure_bar > 1e-9
        && bore_count > 0
    {
        (total_loss_balance_bar - supply_pressure_bar).abs() / supply_pressure_bar
    } else {
        0.0
    };
    let conservation_passed = model_validity.incompressible_model_valid
        && energy_balance_error_rel.is_finite()
        && energy_balance_error_rel <= 1.0e-4
        && total_flow_l_min.is_finite()
        && jet_velocity_m_s.is_finite();

    // 2. Exact annular Poiseuille gap leakage: Q_leak = (π * D_seal * h³ * Δp) / (12 * μ * L_seal)
    // Strictly obeys the cubic h³ law (3x gap -> exactly 27x leakage).
    let outer_d_m = vcfg.outer_diameter_mm * 1.0e-3;
    let body_l_m = vcfg.body_length_mm * 1.0e-3;
    let d_seal_m = 0.72 * outer_d_m;
    let joint_gap_um = vcfg.joint_gap_um;
    let h_m = joint_gap_um * 1.0e-6;
    let l_seal_m = vcfg.gap_seal_length_mm * 1.0e-3;
    let q_leak_m3_s = if model_validity.incompressible_model_valid {
        (PI * d_seal_m * h_m * h_m * h_m * dp_pa) / (12.0 * mu * l_seal_m)
    } else {
        0.0
    };
    let gap_leakage_ml_min = q_leak_m3_s * 6.0e7;
    let chip_ingress_risk = joint_gap_um > 10.0 || gap_leakage_ml_min > 50.0;

    // 3. Rotating cylinder aerodynamic windage in air/mist environment (ρ_air = 1.2, ν_air = 1.5e-5)
    const RHO_AIR: f64 = 1.2;
    const NU_AIR: f64 = 1.5e-5;
    let r_outer = 0.5 * outer_d_m;
    let re_theta = omega * r_outer * r_outer / NU_AIR;
    let c_m = if re_theta <= 1.0e-9 {
        0.0
    } else {
        // Continuous laminar-to-turbulent Bilgen-Boulos / Theodorsen-Regier torque coefficient
        let c_m_lam = 1.935 * re_theta.powf(-0.5);
        let c_m_turb = 0.073 * re_theta.powf(-0.2);
        c_m_lam.max(c_m_turb)
    };
    // T = 0.5 * C_m * rho * omega^2 * r^5 * (2*pi*L/r + 1) [N*m]
    // (cylinder wall shear torque: 0.5*C_m*rho*(omega*r)^2 * (2*pi*r*L) * r + end-face disk torque)
    let windage_torque_nm = 0.5
        * c_m
        * RHO_AIR
        * omega
        * omega
        * r_outer.powi(5)
        * (2.0 * PI * body_l_m / r_outer + 1.0);
    let windage_power_loss_w = windage_torque_nm * omega;

    // Layer 3: Case suitability & passage provenance checks (fail-closed!).
    let confirmed_passage_count = if bore_count == 0 {
        0
    } else if vcfg.passage_provenance.is_geometry_confirmed() {
        if vcfg.confirmed_passages.is_empty() {
            bore_count
        } else {
            vcfg.confirmed_passages.len() as u32
        }
    } else {
        0
    };

    let mut blocking_reasons: Vec<String> = Vec::new();
    if vcfg.passage_provenance == CoolantPassageProvenance::StaleGeometryBinding {
        blocking_reasons.push(
            "stale_geometry_binding: confirmed coolant passage binding or B-Rep SHA-256 is stale"
                .to_string(),
        );
    }
    if bore_count == 0 || vcfg.passage_provenance == CoolantPassageProvenance::NoneConfirmed {
        blocking_reasons.push(
            "no_confirmed_coolant_passages: zero confirmed coolant passages on part (phantom defaults and mounting/bolt holes are excluded)"
                .to_string(),
        );
    } else if vcfg.passage_provenance == CoolantPassageProvenance::UnboundManualPreset {
        blocking_reasons.push(
            "unbound_manual_preset: manual/default screening parameters are not bound to live confirmed B-Rep coolant geometry"
                .to_string(),
        );
    } else if confirmed_passage_count == 0 {
        blocking_reasons.push(
            "no_confirmed_coolant_passages: zero confirmed coolant passages verified".to_string(),
        );
    }
    if vcfg.passage_provenance.is_geometry_confirmed()
        && vcfg.expected_geometry_brep_sha256.is_none()
    {
        blocking_reasons.push(
            "missing_geometry_brep_sha256: live canonical B-Rep SHA-256 binding is required for case export"
                .to_string(),
        );
    }
    if !model_validity.incompressible_model_valid {
        blocking_reasons.push(format!(
            "incompressible_model_invalid_compressible_regime: {}",
            model_validity.reason
        ));
    }

    let geometry_binding_verified = vcfg.passage_provenance.is_geometry_confirmed()
        && confirmed_passage_count > 0
        && vcfg.expected_geometry_brep_sha256.is_some();
    let case_export_allowed = blocking_reasons.is_empty() && geometry_binding_verified;
    let solver_launch_allowed = case_export_allowed;

    let case_suitability = OpenFoamCaseSuitability {
        case_export_allowed,
        solver_launch_allowed,
        passage_provenance: vcfg.passage_provenance,
        confirmed_passage_count,
        expected_geometry_brep_sha256: vcfg.expected_geometry_brep_sha256.clone(),
        live_geometry_brep_sha256: vcfg.expected_geometry_brep_sha256.clone(),
        geometry_binding_verified,
        blocking_reasons,
    };

    // 4. Chip evacuation score (0..100) & fail-closed flushing/overall verdicts
    // Zero coolant passages, stale geometry, or compressible/invalid regime MUST ALWAYS score 0.0
    // (never award 20 pts for sealing alone or 80/100 pts for unphysical Mach-6 gas!).
    let no_active_passages = bore_count == 0
        || vcfg.passage_provenance == CoolantPassageProvenance::NoneConfirmed
        || vcfg.passage_provenance == CoolantPassageProvenance::StaleGeometryBinding;

    let chip_evacuation_score = if !model_validity.incompressible_model_valid || no_active_passages
    {
        0.0
    } else {
        let vel_pts = if jet_velocity_m_s >= 30.0 {
            55.0
        } else if jet_velocity_m_s >= 15.0 {
            35.0 + 20.0 * (jet_velocity_m_s - 15.0) / 15.0
        } else {
            35.0 * (jet_velocity_m_s / 15.0).clamp(0.0, 1.0)
        };
        let flow_pts = 25.0 * (total_flow_l_min / 20.0).clamp(0.0, 1.0);
        let seal_pts = if !chip_ingress_risk {
            20.0
        } else if joint_gap_um <= 15.0 && gap_leakage_ml_min <= 200.0 {
            8.0
        } else {
            0.0
        };
        let windage_penalty = if windage_power_loss_w > 1500.0 {
            ((windage_power_loss_w - 1500.0) / 150.0).min(10.0)
        } else {
            0.0
        };
        (vel_pts + flow_pts + seal_pts - windage_penalty).clamp(0.0, 100.0)
    };

    let flushing_verdict = if !model_validity.incompressible_model_valid {
        FlushingVerdict::Fail
    } else if no_active_passages {
        FlushingVerdict::NotVerified
    } else if chip_ingress_risk {
        FlushingVerdict::Fail
    } else if chip_evacuation_score >= 80.0 {
        FlushingVerdict::ScreeningAdequate
    } else {
        FlushingVerdict::ScreeningMarginal
    };

    // Unmistakable top-level verdict: 1D analytical screening NEVER returns `Pass` (no 3D CFD proof!).
    let overall_verdict = if !model_validity.incompressible_model_valid
        || vcfg.passage_provenance == CoolantPassageProvenance::StaleGeometryBinding
    {
        OpenFoamOverallVerdict::Fail
    } else {
        OpenFoamOverallVerdict::NotVerified
    };

    let screening_index_0_100 = chip_evacuation_score;
    let verified_cfd_score: Option<f64> = None;

    let estimation = OpenFoamAnalyticalEstimation {
        scope_label: ANALYTICAL_SCREENING_SCOPE_LABEL.to_string(),
        is_3d_cfd_proof: false,
        grants_production_approval: false,
        passage_provenance: vcfg.passage_provenance,
        confirmed_passage_count,
        discovered_candidate_count: vcfg.discovered_candidates.len(),
        estimate_valid: model_validity.incompressible_model_valid && !no_active_passages,
        flushing_verdict,
        screening_index_0_100,
        verified_cfd_score,
    };

    let mut recommendations_de: Vec<String> = Vec::new();
    if !model_validity.incompressible_model_valid {
        recommendations_de.push(format!(
            "BLOCKIERT (kompressibles Regime, Ma = {:.2}, P_abs/P_atm = {:.2}): Inkompressible Rohrformel und OpenFOAM simpleFoam/incompressibleFluid sind physikalisch ungültig. Druckluft-/Hochdruck-Gasströmungen erfordern einen kompressiblen Solver (nicht implementiert) oder ein flüssiges inkompressibles Kühlmittel bei Ma < 0,30.",
            model_validity.mach_number, model_validity.pressure_ratio
        ));
    } else if no_active_passages {
        recommendations_de.push(
            "NICHT VERIFIZIERT (no_confirmed_coolant_passages): Keine bestätigten KSS-Spülkanäle am Bauteil erkannt. Schrauben-/Befestigungsbohrungen werden nicht automatisch als KSS-Kanäle gewertet — bitte explizites KSS-Feature erstellen oder reale Durchgangsbohrung explizit an der Live-Geometrie bestätigen."
                .to_string(),
        );
    } else {
        if chip_ingress_risk {
            recommendations_de.push(format!(
                "Spaltklaffen ({:.1} µm → {:.1} ml/min Leckage, kubisches h³-Gesetz): Flansch-Schraubenvorspannung erhöhen oder Dichtlippe/O-Ring vorsehen, um Späne- und KSS-Eintritt zu verhindern.",
                joint_gap_um, gap_leakage_ml_min
            ));
        }
        if jet_velocity_m_s < 15.0 {
            recommendations_de.push(format!(
                "Strahlgeschwindigkeit ({jet_velocity_m_s:.1} m/s) unter Zielwert ≥ 15 m/s: KSS-Versorgungsdruck erhöhen oder Düsen-/Spülbohrungsdurchmesser reduzieren."
            ));
        } else if jet_velocity_m_s < 30.0 {
            recommendations_de.push(format!(
                "Strahlgeschwindigkeit ({jet_velocity_m_s:.1} m/s) gut; für schwere Langspan-Abfuhr (≥ 30 m/s) KSS-Druck auf ≥ 40 bar anheben."
            ));
        }
        if total_flow_l_min < 15.0 {
            recommendations_de.push(format!(
                "Gesamtvolumenstrom ({total_flow_l_min:.1} l/min) gering: zusätzliche Spülkanäle (z. B. 6× Ø5 mm) am Umfang anordnen."
            ));
        }
        if windage_power_loss_w > 500.0 {
            recommendations_de.push(format!(
                "Hohe aerodynamische Ventilationsverluste ({windage_power_loss_w:.0} W / {windage_torque_nm:.2} Nm bei {spindle_rpm:.0} rpm): Außenkontur glätten und Schraubenköpfe bündig versenken."
            ));
        }
        if recommendations_de.is_empty() {
            recommendations_de.push(format!(
                "1D-Screening-Schätzung (kein 3D-CFD-Nachweis): {jet_velocity_m_s:.1} m/s Strahlgeschwindigkeit, {total_flow_l_min:.1} l/min Durchfluss und dichter Fügespalt ({gap_leakage_ml_min:.1} ml/min)."
            ));
        }
    }

    let verdict_de = if !model_validity.incompressible_model_valid {
        format!(
            "UNGÜLTIG / BLOCKIERT (NOT_VERIFIED / FAIL — 3D-CFD-Score: N/A, 1D-Screening-Index 0/100): Inkompressibles Modell im kompressiblen Regime ungültig (Ma = {:.2} >= {:.2}, P_abs/P_atm = {:.2}) — kein Case-Export und kein Solver-Start.",
            model_validity.mach_number,
            model_validity.max_incompressible_mach,
            model_validity.pressure_ratio
        )
    } else if vcfg.passage_provenance == CoolantPassageProvenance::StaleGeometryBinding {
        "UNGÜLTIG / BLOCKIERT (FAIL — 3D-CFD-Score: N/A, 1D-Screening-Index 0/100): Veraltete Geometriebindung (B-Rep SHA-256 stimmt nicht mit dem aktuellen Bauteil überein).".to_string()
    } else if no_active_passages {
        "NICHT VERIFIZIERT (NOT_VERIFIED — 3D-CFD-Score: N/A, 1D-Screening-Index 0/100): Keine bestätigten KSS-Spülkanäle (no_confirmed_coolant_passages) — kein Case-Export und keine Solver-Freigabe.".to_string()
    } else if chip_ingress_risk {
        format!(
            "KRITISCH / NOT_VERIFIED (3D-Solver nicht gelaufen, 3D-CFD-Score: N/A, 1D-Screening-Index {screening_index_0_100:.0}/100): Späne-/KSS-Eintrittsrisiko am Fügespalt ({:.1} µm, {gap_leakage_ml_min:.1} ml/min).",
            joint_gap_um
        )
    } else if screening_index_0_100 >= 80.0 {
        format!(
            "NICHT VERIFIZIERT — 1D-SCREENING AUSREICHEND (3D-Solver nicht gelaufen, 3D-CFD-Score: N/A, 1D-Screening-Index {screening_index_0_100:.0}/100): {jet_velocity_m_s:.1} m/s, {total_flow_l_min:.1} l/min, dichter Flansch ({gap_leakage_ml_min:.1} ml/min), {windage_power_loss_w:.0} W Windage."
        )
    } else if screening_index_0_100 >= 55.0 {
        format!(
            "NICHT VERIFIZIERT — 1D-SCREENING GRENZWERTIG (3D-Solver nicht gelaufen, 3D-CFD-Score: N/A, 1D-Screening-Index {screening_index_0_100:.0}/100): {jet_velocity_m_s:.1} m/s, Optimierungspotenzial vorhanden."
        )
    } else {
        format!(
            "NICHT VERIFIZIERT — 1D-SCREENING UNZUREICHEND (3D-Solver nicht gelaufen, 3D-CFD-Score: N/A, 1D-Screening-Index {screening_index_0_100:.0}/100): Spülleistung zu niedrig ({jet_velocity_m_s:.1} m/s, {total_flow_l_min:.1} l/min)."
        )
    };

    OpenFoamQuickResult {
        fluid_name: vcfg.fluid_name.clone(),
        supply_pressure_bar,
        spindle_rpm,
        reynolds_bore,
        flow_regime,
        jet_velocity_m_s,
        total_flow_l_min,
        pressure_drop_bar,
        outlet_pressure_bar,
        friction_loss_bar,
        entrance_loss_bar,
        exit_jet_dynamic_pressure_bar,
        total_loss_balance_bar,
        energy_balance_error_rel,
        conservation_passed,
        gap_leakage_ml_min,
        chip_ingress_risk,
        windage_power_loss_w,
        windage_torque_nm,
        chip_evacuation_score,
        screening_index_0_100,
        verified_cfd_score,
        used_fallback_defaults,
        input_warnings,
        overall_verdict,
        flushing_verdict,
        estimation,
        model_validity,
        case_suitability,
        solver_outcome: OpenFoamSolverOutcome::NotRun,
        discovered_candidates: vcfg.discovered_candidates.clone(),
        confirmed_passages: vcfg.confirmed_passages.clone(),
        verdict_de,
        recommendations_de,
    }
}

/// Computes the Darcy-Weisbach friction factor `f` using exact Hagen-Poiseuille (`64/Re`) in the
/// laminar regime (`Re < 2300`), Haaland's explicit Colebrook-White approximation for turbulent
/// flow (`Re >= 4000`), and linear blending in the transition band `2300..4000`.
fn darcy_friction_factor(re: f64, rel_roughness: f64) -> f64 {
    if re <= 1.0e-6 {
        return 64.0 / 1.0e-6;
    }
    if re < 2300.0 {
        return 64.0 / re;
    }
    let haaland = |r: f64| -> f64 {
        let term = (rel_roughness / 3.7).powf(1.11) + 6.9 / r;
        let inv_sqrt_f = -1.8 * term.max(1.0e-18).log10();
        1.0 / (inv_sqrt_f * inv_sqrt_f)
    };
    if re >= 4000.0 {
        haaland(re)
    } else {
        let t = (re - 2300.0) / 1700.0;
        let f_lam = 64.0 / 2300.0;
        let f_turb = haaland(4000.0);
        f_lam * (1.0 - t) + f_turb * t
    }
}

// ============================================================================
// 4. Complete OpenFOAM (v2312 / OpenFOAM-11) Case Tree Exporter
// ============================================================================

/// Summary report returned after exporting a complete OpenFOAM case tree + binary STL.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamExportReport {
    pub case_dir: String,
    pub stl_path: String,
    pub files_written: Vec<String>,
    pub stl_triangle_count: usize,
    pub omega_rad_s: f64,
    /// Explicit physical modeling scope of the exported OpenFOAM mesh vs. analytical KSS model.
    #[serde(default)]
    pub domain_scope: String,
    /// Whether an active MRF cellZone (`rotorZone`) is enabled in `constant/MRFProperties`.
    #[serde(default)]
    pub mrf_zone_generated: bool,
    /// Unmistakable top-level verdict (always `NotVerified` for an offline case export — NOT a 3D CFD proof!).
    #[serde(default)]
    pub overall_verdict: OpenFoamOverallVerdict,
    /// Layer 1: Explicitly scoped 1D analytical hydraulic screening estimate metadata.
    #[serde(default)]
    pub estimation: OpenFoamAnalyticalEstimation,
    /// Layer 2: Physical validity of the incompressible OpenFOAM model.
    #[serde(default)]
    pub model_validity: OpenFoamModelValidity,
    /// Layer 3: Verified case suitability & live B-Rep SHA-256 geometry binding.
    #[serde(default)]
    pub case_suitability: OpenFoamCaseSuitability,
    /// Layer 4: Solver lifecycle outcome (always `NotRun` for `export_openfoam_case`).
    #[serde(default)]
    pub solver_outcome: OpenFoamSolverOutcome,
    /// 1D analytical hydraulic screening index (`0..100`) from `quick_analysis` (NOT a verified 3D CFD score).
    #[serde(default)]
    pub screening_index_0_100: f64,
    /// Verified 3D CFD score (`0..100`), strictly `None` for offline case exports (`solver_outcome == NotRun`).
    #[serde(default)]
    pub verified_cfd_score: Option<f64>,
    /// Path to `hainbuch_case_manifest.json` written inside the validated case directory.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub case_manifest_path: Option<String>,
    pub quick_analysis: OpenFoamQuickResult,
}

/// Machine-readable manifest written inside validated exported OpenFOAM case directories so
/// `run_openfoam_case*` can enforce pre-launch model & suitability checks before invoking a solver.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamCaseManifest {
    pub part_name: String,
    pub case_name: String,
    pub fluid_name: String,
    pub estimation: OpenFoamAnalyticalEstimation,
    pub model_validity: OpenFoamModelValidity,
    pub case_suitability: OpenFoamCaseSuitability,
    pub confirmed_passages: Vec<CoolantPassageCandidate>,
}

/// Evaluates all 4 integrity layers (`estimation`, `model_validity`, `case_suitability`,
/// `solver_outcome = NotRun`) against a live `PartDocument` B-Rep IN MEMORY — writing **0 files**
/// and invoking **0 solvers**.
///
/// Enforces:
/// - No phantom coolant passages and no silent promotion of mounting/bolt holes.
/// - Live verification of `expected_geometry_brep_sha256` against the rebuilt solid (stale -> fail closed!).
/// - Live verification of every user-confirmed passage binding (`face_id`, `tnp_face_key`,
///   `feature_id`, diameter, length) against discovered internal cylindrical bores.
/// - Low-Mach incompressible regime check (`Ma < 0.30` and for gases `P_abs/P_atm <= 1.07`).
pub fn evaluate_openfoam_for_part(
    doc: &PartDocument,
    build: Option<&RebuildOutput>,
    cfg: &OpenFoamConfig,
) -> Result<OpenFoamQuickResult, CoreError> {
    let (quick, _) = evaluate_openfoam_for_part_internal(doc, build, cfg)?;
    Ok(quick)
}

fn evaluate_openfoam_for_part_internal(
    doc: &PartDocument,
    build: Option<&RebuildOutput>,
    cfg: &OpenFoamConfig,
) -> Result<(OpenFoamQuickResult, Option<RebuildOutput>), CoreError> {
    let mut owned_build: Option<RebuildOutput> = None;
    let out: &RebuildOutput = match build {
        Some(b) => b,
        None => {
            owned_build = Some(doc.rebuild(0.3));
            owned_build.as_ref().ok_or_else(|| {
                CoreError::InvalidDocument("Interner Rebuild-Zustand fehlt.".into())
            })?
        }
    };

    let solid = out.solid.as_ref().ok_or_else(|| {
        CoreError::InvalidDocument(
            "OpenFOAM-Prüfung fehlgeschlagen: Bauteil erzeugt keinen gültigen B-Rep-Festkörper."
                .into(),
        )
    })?;
    let live_sha = solid.canonical_brep_sha256().map_err(|e| {
        CoreError::InvalidDocument(format!(
            "Kanonischer B-Rep-SHA-256 konnte nicht berechnet werden: {e}"
        ))
    })?;

    let (mut live_candidates, _) = discover_coolant_passage_candidates(doc, Some(out));

    let mut live_blocking: Vec<String> = Vec::new();
    let mut stale_geometry = false;

    if let Some(ref expected_sha) = cfg.expected_geometry_brep_sha256 {
        if expected_sha != &live_sha {
            stale_geometry = true;
            live_blocking.push(format!(
                "stale_geometry_brep_sha256_mismatch: expected {expected_sha}, live B-Rep is {live_sha}"
            ));
        }
    } else {
        live_blocking.push(
            "missing_geometry_brep_sha256: config is not bound to live canonical B-Rep SHA-256"
                .to_string(),
        );
    }

    let has_user_bindings =
        !cfg.confirmed_passage_bindings.is_empty() || !cfg.confirmed_passage_face_ids.is_empty();
    let mut verified_confirmed: Vec<CoolantPassageCandidate> = Vec::new();
    let mut seen_primary_fids: Vec<u32> = Vec::new();

    if has_user_bindings {
        for binding in &cfg.confirmed_passage_bindings {
            let Some(cand) = live_candidates.iter_mut().find(|c| {
                c.face_id == binding.face_id || c.all_face_ids.contains(&binding.face_id)
            }) else {
                stale_geometry = true;
                live_blocking.push(format!(
                    "stale_confirmed_passage_binding: face_id={} not found among live internal bores",
                    binding.face_id
                ));
                continue;
            };
            if let Some(ref exp_tnp) = binding.tnp_face_key {
                let tnp_ok = cand.tnp_face_key.as_ref() == Some(exp_tnp)
                    || out
                        .tnp_registry
                        .key_to_face_ids
                        .get(exp_tnp)
                        .is_some_and(|fids| fids.iter().any(|f| cand.all_face_ids.contains(f)));
                if !tnp_ok {
                    stale_geometry = true;
                    live_blocking.push(format!(
                        "stale_confirmed_passage_tnp_key: TNP key {exp_tnp} no longer resolves to live bore face_id={}",
                        cand.face_id
                    ));
                    continue;
                }
            }
            if let Some(exp_feat_id) = binding.feature_id {
                if cand.feature_id != Some(exp_feat_id) {
                    stale_geometry = true;
                    live_blocking.push(format!(
                        "stale_confirmed_passage_feature_id: expected feature #{exp_feat_id}, live bore has {:?}",
                        cand.feature_id
                    ));
                    continue;
                }
            }
            if let Some(exp_dia) = binding.expected_diameter_mm {
                if !exp_dia.is_finite() || (cand.diameter_mm - exp_dia).abs() > 0.15 {
                    stale_geometry = true;
                    live_blocking.push(format!(
                        "confirmed_passage_diameter_mismatch: expected Ø{exp_dia:.2} mm, live bore is Ø{:.2} mm",
                        cand.diameter_mm
                    ));
                    continue;
                }
            }
            if let Some(exp_len) = binding.expected_length_mm {
                if !exp_len.is_finite() || (cand.length_mm - exp_len).abs() > 0.25 {
                    stale_geometry = true;
                    live_blocking.push(format!(
                        "confirmed_passage_length_mismatch: expected L={exp_len:.2} mm, live bore is L={:.2} mm",
                        cand.length_mm
                    ));
                    continue;
                }
            }
            cand.role = CoolantPassageRole::UserConfirmedGeometryBound;
            if !seen_primary_fids.contains(&cand.face_id) {
                seen_primary_fids.push(cand.face_id);
                verified_confirmed.push(cand.clone());
            }
        }

        for &fid in &cfg.confirmed_passage_face_ids {
            let Some(cand) = live_candidates
                .iter_mut()
                .find(|c| c.face_id == fid || c.all_face_ids.contains(&fid))
            else {
                stale_geometry = true;
                live_blocking.push(format!(
                    "stale_confirmed_passage_face_id: face_id={fid} not found among live internal bores"
                ));
                continue;
            };
            cand.role = CoolantPassageRole::UserConfirmedGeometryBound;
            if !seen_primary_fids.contains(&cand.face_id) {
                seen_primary_fids.push(cand.face_id);
                verified_confirmed.push(cand.clone());
            }
        }
    } else if cfg.passage_provenance == CoolantPassageProvenance::UnboundManualPreset {
        live_blocking.push(
            "unbound_manual_preset: manual/default OpenFOAM preset is not bound to confirmed live part coolant geometry"
                .to_string(),
        );
    } else {
        for cand in &live_candidates {
            if cand.role == CoolantPassageRole::ExplicitKssFeature {
                verified_confirmed.push(cand.clone());
            }
        }
        if verified_confirmed.is_empty() {
            live_blocking.push(
                "no_confirmed_coolant_passages: zero explicit KSS features and zero user-confirmed geometry-bound passages on live part"
                    .to_string(),
            );
        }
    }

    if cfg.flush_bore_count == 0 {
        live_blocking.push("no_confirmed_coolant_passages: flush_bore_count is 0".to_string());
    } else if !verified_confirmed.is_empty() {
        let live_count = verified_confirmed.len() as u32;
        if cfg.flush_bore_count != live_count {
            stale_geometry = true;
            live_blocking.push(format!(
                "confirmed_passage_count_mismatch: config specifies {} bores, live verified geometry has {live_count}",
                cfg.flush_bore_count
            ));
        } else {
            let live_mean_dia = verified_confirmed
                .iter()
                .map(|c| c.diameter_mm)
                .sum::<f64>()
                / (live_count as f64);
            let live_mean_len =
                verified_confirmed.iter().map(|c| c.length_mm).sum::<f64>() / (live_count as f64);
            if (cfg.flush_bore_dia_mm - live_mean_dia).abs() > 0.25 {
                stale_geometry = true;
                live_blocking.push(format!(
                    "confirmed_passage_diameter_drift: config Ø{:.2} mm vs live geometry Ø{live_mean_dia:.2} mm",
                    cfg.flush_bore_dia_mm
                ));
            }
            if (cfg.flush_bore_length_mm - live_mean_len).abs() > 0.5 {
                stale_geometry = true;
                live_blocking.push(format!(
                    "confirmed_passage_length_drift: config L={:.2} mm vs live geometry L={live_mean_len:.2} mm",
                    cfg.flush_bore_length_mm
                ));
            }
        }
    }

    let effective_provenance = if stale_geometry {
        CoolantPassageProvenance::StaleGeometryBinding
    } else if cfg.passage_provenance == CoolantPassageProvenance::UnboundManualPreset
        && !has_user_bindings
    {
        CoolantPassageProvenance::UnboundManualPreset
    } else if verified_confirmed.is_empty() || cfg.flush_bore_count == 0 {
        CoolantPassageProvenance::NoneConfirmed
    } else if has_user_bindings {
        CoolantPassageProvenance::UserConfirmedGeometryBound
    } else {
        CoolantPassageProvenance::ExplicitKssFeature
    };

    let mut effective_cfg = cfg.clone();
    effective_cfg.passage_provenance = effective_provenance;
    effective_cfg.discovered_candidates = live_candidates;
    effective_cfg.confirmed_passages = if effective_provenance.is_geometry_confirmed() {
        verified_confirmed.clone()
    } else {
        Vec::new()
    };

    let mut quick =
        compute_kss_windage_analysis_strict(&effective_cfg).map_err(CoreError::InvalidDocument)?;

    for reason in &live_blocking {
        if !quick.case_suitability.blocking_reasons.contains(reason) {
            quick.case_suitability.blocking_reasons.push(reason.clone());
        }
    }
    quick.case_suitability.expected_geometry_brep_sha256 =
        cfg.expected_geometry_brep_sha256.clone();
    quick.case_suitability.live_geometry_brep_sha256 = Some(live_sha);
    quick.case_suitability.passage_provenance = effective_provenance;
    quick.case_suitability.confirmed_passage_count = if effective_provenance.is_geometry_confirmed()
    {
        verified_confirmed.len() as u32
    } else {
        0
    };
    quick.case_suitability.geometry_binding_verified = !stale_geometry
        && cfg.expected_geometry_brep_sha256.is_some()
        && effective_provenance.is_geometry_confirmed()
        && !verified_confirmed.is_empty()
        && live_blocking.is_empty();
    quick.case_suitability.case_export_allowed = quick.case_suitability.blocking_reasons.is_empty()
        && quick.model_validity.incompressible_model_valid
        && quick.case_suitability.geometry_binding_verified;
    quick.case_suitability.solver_launch_allowed = quick.case_suitability.case_export_allowed;

    if stale_geometry {
        quick.overall_verdict = OpenFoamOverallVerdict::Fail;
        quick.flushing_verdict = FlushingVerdict::NotVerified;
        quick.estimation.estimate_valid = false;
        quick.estimation.flushing_verdict = FlushingVerdict::NotVerified;
        quick.estimation.screening_index_0_100 = 0.0;
        quick.estimation.verified_cfd_score = None;
        quick.chip_evacuation_score = 0.0;
        quick.screening_index_0_100 = 0.0;
        quick.verified_cfd_score = None;
        quick.jet_velocity_m_s = 0.0;
        quick.total_flow_l_min = 0.0;
        quick.conservation_passed = false;
    }

    Ok((quick, owned_build))
}

/// Exports a syntactically valid, incompressible OpenFOAM (`v2312` / `OpenFOAM-11`) steady-state
/// rotating-chuck CFD case tree with binary STL surface geometry extracted from `doc`.
///
/// **Fail-closed guarantee:** Validates confirmed live-geometry passages, canonical B-Rep SHA-256
/// binding, and low-Mach incompressible model validity **BEFORE** creating ANY directory or
/// writing ANY file (`0/U`, `Allrun`, STL, `system/*`). Invalid/unconfirmed/compressible/stale
/// cases write **0 files** and leave any pre-existing directory/sentinel 100% untouched.
pub fn export_openfoam_case(
    doc: &PartDocument,
    cfg: &OpenFoamConfig,
    case_dir: &Path,
) -> Result<OpenFoamExportReport, CoreError> {
    // 1. Validate live part geometry binding, confirmed passages & incompressible model validity
    //    STRICTLY BEFORE touching the filesystem!
    let (quick_analysis, live_build_opt) = evaluate_openfoam_for_part_internal(doc, None, cfg)?;

    if !quick_analysis.case_suitability.case_export_allowed
        || !quick_analysis.model_validity.incompressible_model_valid
    {
        return Err(CoreError::InvalidDocument(format!(
            "OpenFOAM-Case-Export blockiert (0 Dateien geschrieben): {}",
            quick_analysis.case_suitability.blocking_reasons.join("; ")
        )));
    }

    // 2. Only AFTER all fail-closed checks pass, prepare STL geometry (optionally defeatured).
    let export_rebuild = if cfg.auto_defeature {
        let (def, _rep) = defeature_for_simulation(doc, &DefeatureConfig::default(), false);
        def.rebuild(0.3)
    } else if let Some(b) = live_build_opt {
        b
    } else {
        doc.rebuild(0.3)
    };
    let solid = export_rebuild.solid.as_ref().ok_or_else(|| {
        CoreError::InvalidDocument(
            "OpenFOAM-Export fehlgeschlagen: Bauteil erzeugt keinen gültigen B-Rep-Festkörper."
                .into(),
        )
    })?;

    let safe_name = {
        let s = sanitize_case_identifier(&cfg.case_name);
        if s.is_empty() {
            let d = sanitize_case_identifier(&doc.name);
            if d.is_empty() {
                "hainbuch_part".to_string()
            } else {
                d
            }
        } else {
            s
        }
    };

    let dir_0 = case_dir.join("0");
    let dir_const = case_dir.join("constant");
    let dir_tri = dir_const.join("triSurface");
    let dir_sys = case_dir.join("system");
    std::fs::create_dir_all(&dir_0)?;
    std::fs::create_dir_all(&dir_tri)?;
    std::fs::create_dir_all(&dir_sys)?;

    let stl_filename = format!("{safe_name}.stl");
    let stl_path = dir_tri.join(&stl_filename);
    solid.export_stl(&stl_path, 0.12)?;
    // OpenCASCADE exports STL vertices in mm, whereas OpenFOAM blockMesh (`convertToMeters 0.001`),
    // snappyHexMesh (`locationInMesh`), and 0/U (`origin`) operate in SI meters. Scale STL in place
    // by 1e-3 so snappyHexMesh intersects the exact chuck surface.
    let stl_triangle_count = scale_stl_mm_to_meters(&stl_path)?;
    let mp = solid.mass_properties();
    let pad = if cfg.domain_padding_factor.is_finite() {
        cfg.domain_padding_factor.clamp(1.15, 5.0)
    } else {
        1.6
    };

    let mut dom_min = [0.0_f64; 3];
    let mut dom_max = [0.0_f64; 3];
    let mut center_mm = [0.0_f64; 3];
    for i in 0..3 {
        let lo = mp.bbox_min[i];
        let hi = mp.bbox_max[i];
        let mid = 0.5 * (lo + hi);
        let half = (0.5 * (hi - lo)).max(5.0);
        center_mm[i] = mid;
        dom_min[i] = mid - half * pad;
        dom_max[i] = mid + half * pad;
    }

    let center_m = [
        center_mm[0] * 1.0e-3,
        center_mm[1] * 1.0e-3,
        center_mm[2] * 1.0e-3,
    ];
    let loc_in_mesh_m = [
        (dom_min[0] + 0.05 * (dom_max[0] - dom_min[0])) * 1.0e-3,
        (dom_min[1] + 0.05 * (dom_max[1] - dom_min[1])) * 1.0e-3,
        (dom_min[2] + 0.05 * (dom_max[2] - dom_min[2])) * 1.0e-3,
    ];

    let rpm_clean = if cfg.spindle_rpm.is_finite() {
        cfg.spindle_rpm.max(0.0)
    } else {
        0.0
    };
    let omega_rad_s = 2.0 * PI * rpm_clean / 60.0;
    let rho = cfg.fluid.density_kg_m3().max(1e-3);
    let nu = cfg.fluid.kinematic_viscosity_m2_s().max(1e-12);

    let u_in = quick_analysis.jet_velocity_m_s.max(0.1);
    // Standard 5% inlet turbulence intensity & hydraulic diameter length scale
    let turb_i = 0.05;
    let k_in = (1.5 * (turb_i * u_in).powi(2)).max(1.0e-4);
    let d_hyd_m = (cfg.flush_bore_dia_mm.max(1.0)) * 1.0e-3;
    let l_turb = (0.07 * d_hyd_m).max(1.0e-4);
    let omega_turb_in = (k_in.sqrt() / (0.09_f64.powf(0.25) * l_turb)).max(1.0);

    let nx = cfg.mesh_base_cells[0].clamp(8, 256);
    let ny = cfg.mesh_base_cells[1].clamp(8, 256);
    let nz = cfg.mesh_base_cells[2].clamp(8, 256);
    let end_iters = cfg.end_time_iters.clamp(10, 50_000);

    let mut files_written: Vec<String> = vec![stl_path.to_string_lossy().to_string()];

    let mut write_case_file = |rel: &str, content: String| -> Result<PathBuf, CoreError> {
        let p = case_dir.join(rel);
        std::fs::write(&p, content)?;
        files_written.push(p.to_string_lossy().to_string());
        Ok(p)
    };

    // --- 0/ field files ---
    write_case_file(
        "0/U",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       volVectorField;
    location    "0";
    object      U;
}}

dimensions      [0 1 -1 0 0 0 0];

internalField   uniform (0 {u_in:.6} 0);

boundaryField
{{
    inlet
    {{
        type            fixedValue;
        value           uniform (0 {u_in:.6} 0);
    }}
    outlet
    {{
        type            inletOutlet;
        inletValue      uniform (0 0 0);
        value           uniform (0 {u_in:.6} 0);
    }}
    outerWalls
    {{
        type            slip;
    }}
    chuckWall
    {{
        type            rotatingWallVelocity;
        origin          ({:.6} {:.6} {:.6});
        axis            (0 1 0);
        omega           constant {omega_rad_s:.6};
    }}
}}
"#,
            center_m[0], center_m[1], center_m[2]
        ),
    )?;

    write_case_file(
        "0/p",
        r#"FoamFile
{
    version     2.0;
    format      ascii;
    class       volScalarField;
    location    "0";
    object      p;
}

dimensions      [0 2 -2 0 0 0 0];

internalField   uniform 0;

boundaryField
{
    inlet
    {
        type            zeroGradient;
    }
    outlet
    {
        type            fixedValue;
        value           uniform 0;
    }
    outerWalls
    {
        type            zeroGradient;
    }
    chuckWall
    {
        type            zeroGradient;
    }
}
"#
        .to_string(),
    )?;

    write_case_file(
        "0/k",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       volScalarField;
    location    "0";
    object      k;
}}

dimensions      [0 2 -2 0 0 0 0];

internalField   uniform {k_in:.6e};

boundaryField
{{
    inlet
    {{
        type            fixedValue;
        value           uniform {k_in:.6e};
    }}
    outlet
    {{
        type            zeroGradient;
    }}
    outerWalls
    {{
        type            kqRWallFunction;
        value           uniform {k_in:.6e};
    }}
    chuckWall
    {{
        type            kqRWallFunction;
        value           uniform {k_in:.6e};
    }}
}}
"#
        ),
    )?;

    write_case_file(
        "0/omega",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       volScalarField;
    location    "0";
    object      omega;
}}

dimensions      [0 0 -1 0 0 0 0];

internalField   uniform {omega_turb_in:.6e};

boundaryField
{{
    inlet
    {{
        type            fixedValue;
        value           uniform {omega_turb_in:.6e};
    }}
    outlet
    {{
        type            zeroGradient;
    }}
    outerWalls
    {{
        type            omegaWallFunction;
        value           uniform {omega_turb_in:.6e};
    }}
    chuckWall
    {{
        type            omegaWallFunction;
        value           uniform {omega_turb_in:.6e};
    }}
}}
"#
        ),
    )?;

    write_case_file(
        "0/nut",
        r#"FoamFile
{
    version     2.0;
    format      ascii;
    class       volScalarField;
    location    "0";
    object      nut;
}

dimensions      [0 2 -1 0 0 0 0];

internalField   uniform 0;

boundaryField
{
    inlet
    {
        type            calculated;
        value           uniform 0;
    }
    outlet
    {
        type            calculated;
        value           uniform 0;
    }
    outerWalls
    {
        type            nutkWallFunction;
        value           uniform 0;
    }
    chuckWall
    {
        type            nutkWallFunction;
        value           uniform 0;
    }
}
"#
        .to_string(),
    )?;

    // --- constant/ dictionaries ---
    write_case_file(
        "constant/transportProperties",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "constant";
    object      transportProperties;
}}

transportModel  Newtonian;

nu              [0 2 -1 0 0 0 0] {nu:.6e};
"#
        ),
    )?;

    write_case_file(
        "constant/turbulenceProperties",
        r#"FoamFile
{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "constant";
    object      turbulenceProperties;
}

simulationType  RAS;

RAS
{
    RASModel        kOmegaSST;
    turbulence      on;
    printCoeffs     on;
}
"#
        .to_string(),
    )?;

    write_case_file(
        "constant/MRFProperties",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "constant";
    object      MRFProperties;
}}

chuckMRF
{{
    // Disabled by default because chuckWall already prescribes rotatingWallVelocity in 0/U
    // and no cellZone 'rotorZone' is created until topoSet/cellZone meshing is configured.
    cellZone        rotorZone;
    active          no;

    // Non-rotating external patches excluded from MRF frame
    nonRotatingPatches (inlet outlet outerWalls);

    origin          ({:.6} {:.6} {:.6});
    axis            (0 1 0);
    omega           constant {omega_rad_s:.6};
}}
"#,
            center_m[0], center_m[1], center_m[2]
        ),
    )?;

    // --- system/ dictionaries ---
    write_case_file(
        "system/blockMeshDict",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      blockMeshDict;
}}

convertToMeters 0.001;

vertices
(
    ({x0:.4} {y0:.4} {z0:.4})
    ({x1:.4} {y0:.4} {z0:.4})
    ({x1:.4} {y1:.4} {z0:.4})
    ({x0:.4} {y1:.4} {z0:.4})
    ({x0:.4} {y0:.4} {z1:.4})
    ({x1:.4} {y0:.4} {z1:.4})
    ({x1:.4} {y1:.4} {z1:.4})
    ({x0:.4} {y1:.4} {z1:.4})
);

blocks
(
    hex (0 1 2 3 4 5 6 7) ({nx} {ny} {nz}) simpleGrading (1 1 1)
);

edges
(
);

boundary
(
    inlet
    {{
        type patch;
        faces
        (
            (0 1 5 4)
        );
    }}
    outlet
    {{
        type patch;
        faces
        (
            (3 7 6 2)
        );
    }}
    outerWalls
    {{
        type wall;
        faces
        (
            (0 3 2 1)
            (4 5 6 7)
            (0 4 7 3)
            (1 2 6 5)
        );
    }}
);

mergePatchPairs
(
);
"#,
            x0 = dom_min[0],
            y0 = dom_min[1],
            z0 = dom_min[2],
            x1 = dom_max[0],
            y1 = dom_max[1],
            z1 = dom_max[2],
        ),
    )?;

    write_case_file(
        "system/surfaceFeatureExtractDict",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      surfaceFeatureExtractDict;
}}

"{stl_filename}"
{{
    extractionMethod    extractFromSurface;
    extractFromSurfaceCoeffs
    {{
        includedAngle   150;
    }}
    writeObj            no;
}}
"#
        ),
    )?;

    let e_mesh_name = format!("{safe_name}.eMesh");
    write_case_file(
        "system/snappyHexMeshDict",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      snappyHexMeshDict;
}}

castellatedMesh true;
snap            true;
addLayers       true;

geometry
{{
    "{stl_filename}"
    {{
        type triSurfaceMesh;
        name chuckWall;
    }}
}}

castellatedMeshControls
{{
    maxLocalCells 1000000;
    maxGlobalCells 2000000;
    minRefinementCells 10;
    maxLoadUnbalance 0.10;
    nCellsBetweenLevels 2;

    features
    (
        {{
            file "{e_mesh_name}";
            level 2;
        }}
    );

    refinementSurfaces
    {{
        chuckWall
        {{
            level (2 3);
            patchInfo
            {{
                type wall;
            }}
        }}
    }}

    resolveFeatureAngle 30;

    refinementRegions
    {{
    }}

    locationInMesh ({:.6} {:.6} {:.6});
    allowFreeStandingZoneFaces true;
}}

snapControls
{{
    nSmoothPatch 3;
    tolerance 2.0;
    nSolveIter 30;
    nRelaxIter 5;
    nFeatureSnapIter 10;
    implicitFeatureSnap false;
    explicitFeatureSnap true;
    multiRegionFeatureSnap false;
}}

addLayersControls
{{
    relativeSizes true;
    layers
    {{
        "chuckWall.*"
        {{
            nSurfaceLayers 3;
        }}
    }}
    expansionRatio 1.2;
    finalLayerThickness 0.35;
    minThickness 0.05;
    nGrow 0;
    featureAngle 60;
    nRelaxIter 3;
    nSmoothSurfaceNormals 1;
    nSmoothNormals 3;
    nSmoothThickness 10;
    maxFaceThicknessRatio 0.5;
    maxThicknessToMedialRatio 0.3;
    minMedianAxisAngle 90;
    nBufferCellsNoExtrude 0;
    nLayerIter 50;
}}

meshQualityControls
{{
    maxNonOrtho 65;
    maxBoundarySkewness 20;
    maxInternalSkewness 4;
    maxConcave 80;
    minVol 1e-13;
    minTetQuality 1e-15;
    minArea -1;
    minTwist 0.02;
    minDeterminant 0.001;
    minFaceWeight 0.05;
    minVolRatio 0.01;
    minTriangleTwist -1;
    nSmoothScale 4;
    errorReduction 0.75;
}}

writeFlags
(
    scalarLevels
    layerSets
    layerFields
);

mergeTolerance 1e-6;
"#,
            loc_in_mesh_m[0], loc_in_mesh_m[1], loc_in_mesh_m[2]
        ),
    )?;

    let write_interval = (end_iters / 5).max(10);
    write_case_file(
        "system/controlDict",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      controlDict;
}}

application     simpleFoam;

startFrom       startTime;

startTime       0;

stopAt          endTime;

endTime         {end_iters};

deltaT          1;

writeControl    timeStep;

writeInterval   {write_interval};

purgeWrite      2;

writeFormat     ascii;

writePrecision  7;

writeCompression off;

timeFormat      general;

timePrecision   6;

runTimeModifiable true;

functions
{{
    forces
    {{
        type            forces;
        libs            (forces);
        writeControl    timeStep;
        writeInterval   10;
        patches         (chuckWall);
        rho             rhoInf;
        rhoInf          {rho:.4};
        CofR            ({:.6} {:.6} {:.6});
    }}

    inletPressure
    {{
        type            surfaceFieldValue;
        libs            (fieldFunctionObjects);
        writeControl    timeStep;
        writeInterval   10;
        writeFields     false;
        regionType      patch;
        name            inlet;
        operation       areaAverage;
        fields          (p);
    }}

    outletPressure
    {{
        type            surfaceFieldValue;
        libs            (fieldFunctionObjects);
        writeControl    timeStep;
        writeInterval   10;
        writeFields     false;
        regionType      patch;
        name            outlet;
        operation       areaAverage;
        fields          (p);
    }}
}}
"#,
            center_m[0], center_m[1], center_m[2]
        ),
    )?;

    write_case_file(
        "system/fvSchemes",
        r#"FoamFile
{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      fvSchemes;
}

ddtSchemes
{
    default         steadyState;
}

gradSchemes
{
    default         Gauss linear;
    grad(U)         cellLimited Gauss linear 1;
}

divSchemes
{
    default         none;
    div(phi,U)      bounded Gauss linearUpwind grad(U);
    div(phi,k)      bounded Gauss upwind;
    div(phi,omega)  bounded Gauss upwind;
    div((nuEff*dev2(T(grad(U))))) Gauss linear;
}

laplacianSchemes
{
    default         Gauss linear limited corrected 0.5;
}

interpolationSchemes
{
    default         linear;
}

snGradSchemes
{
    default         limited corrected 0.5;
}

wallDist
{
    method meshWave;
}
"#
        .to_string(),
    )?;

    write_case_file(
        "system/fvSolution",
        r#"FoamFile
{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      fvSolution;
}

solvers
{
    p
    {
        solver          GAMG;
        smoother        GaussSeidel;
        tolerance       1e-06;
        relTol          0.05;
    }

    "(U|k|omega)"
    {
        solver          smoothSolver;
        smoother        symGaussSeidel;
        tolerance       1e-06;
        relTol          0.1;
    }
}

SIMPLE
{
    nNonOrthogonalCorrectors 1;
    consistent      yes;

    residualControl
    {
        p               1e-4;
        U               1e-4;
        "(k|omega)"     1e-4;
    }
}

relaxationFactors
{
    fields
    {
        p               0.3;
    }
    equations
    {
        U               0.7;
        k               0.7;
        omega           0.7;
    }
}
"#
        .to_string(),
    )?;

    let allrun_path = write_case_file(
        "Allrun",
        r#"#!/usr/bin/env bash
set -euo pipefail

cd "${0%/*}" || exit 1

blockMesh
surfaceFeatureExtract
snappyHexMesh -overwrite
checkMesh

if [ -n "${HAINBUCH_OPENFOAM_SOLVER_BIN:-}" ] && [ -x "${HAINBUCH_OPENFOAM_SOLVER_BIN}" ]; then
    "${HAINBUCH_OPENFOAM_SOLVER_BIN}"
elif command -v simpleFoam >/dev/null 2>&1; then
    simpleFoam
elif command -v foamRun >/dev/null 2>&1; then
    foamRun -solver incompressibleFluid
else
    echo "ERROR: Neither simpleFoam nor foamRun found in PATH" >&2
    exit 127
fi
"#
        .to_string(),
    )?;

    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let perms = std::fs::Permissions::from_mode(0o755);
        std::fs::set_permissions(&allrun_path, perms)?;
    }
    #[cfg(not(unix))]
    let _ = allrun_path;

    let manifest = OpenFoamCaseManifest {
        part_name: doc.name.clone(),
        case_name: safe_name,
        fluid_name: quick_analysis.fluid_name.clone(),
        estimation: quick_analysis.estimation.clone(),
        model_validity: quick_analysis.model_validity.clone(),
        case_suitability: quick_analysis.case_suitability.clone(),
        confirmed_passages: quick_analysis.confirmed_passages.clone(),
    };
    let manifest_json = serde_json::to_string_pretty(&manifest)?;
    let manifest_path = write_case_file(OPENFOAM_CASE_MANIFEST_FILENAME, manifest_json)?;

    Ok(OpenFoamExportReport {
        case_dir: case_dir.to_string_lossy().to_string(),
        stl_path: stl_path.to_string_lossy().to_string(),
        files_written,
        stl_triangle_count,
        omega_rad_s,
        domain_scope: "external_rotating_wall (offline incompressible OpenFOAM case draft; 1D analytical KSS screening estimate only — NOT a converged 3D CFD proof)".to_string(),
        mrf_zone_generated: false,
        overall_verdict: OpenFoamOverallVerdict::NotVerified,
        estimation: quick_analysis.estimation.clone(),
        model_validity: quick_analysis.model_validity.clone(),
        case_suitability: quick_analysis.case_suitability.clone(),
        solver_outcome: OpenFoamSolverOutcome::NotRun,
        screening_index_0_100: quick_analysis.screening_index_0_100,
        verified_cfd_score: None,
        case_manifest_path: Some(manifest_path.to_string_lossy().to_string()),
        quick_analysis,
    })
}

// ============================================================================
// 5. OpenFOAM Binary Discovery & Live Case Solver Runner
// ============================================================================

fn is_executable_file(p: &Path) -> bool {
    if !p.is_file() {
        return false;
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::metadata(p)
            .map(|m| (m.permissions().mode() & 0o111) != 0)
            .unwrap_or(false)
    }
    #[cfg(not(unix))]
    {
        true
    }
}

/// Locates an installed OpenFOAM incompressible solver (`simpleFoam` or `foamRun`) via
/// `HAINBUCH_OPENFOAM_BIN`, `PATH`, `/opt/openfoam*`, and `/usr/lib/openfoam`.
pub fn find_openfoam_binary() -> Option<PathBuf> {
    if let Some(env_bin) = std::env::var_os("HAINBUCH_OPENFOAM_BIN") {
        let p = PathBuf::from(env_bin);
        if is_executable_file(&p) {
            return Some(p);
        }
    }

    const SOLVER_NAMES: [&str; 2] = ["simpleFoam", "foamRun"];

    let scan_bin_dir = |dir: &Path| -> Option<PathBuf> {
        for name in SOLVER_NAMES {
            let p = dir.join(name);
            if is_executable_file(&p) {
                return Some(p);
            }
        }
        None
    };

    if let Some(path_var) = std::env::var_os("PATH") {
        for dir in std::env::split_paths(&path_var) {
            if let Some(found) = scan_bin_dir(&dir) {
                return Some(found);
            }
        }
    }

    for std_dir in ["/opt/homebrew/bin", "/usr/local/bin", "/usr/bin"] {
        if let Some(found) = scan_bin_dir(Path::new(std_dir)) {
            return Some(found);
        }
    }

    // Scan /opt/openfoam* and /usr/lib/openfoam/openfoam* installations
    let scan_openfoam_root = |root: &Path| -> Option<PathBuf> {
        if let Some(found) = scan_bin_dir(&root.join("bin")) {
            return Some(found);
        }
        let platforms = root.join("platforms");
        if let Ok(rd) = std::fs::read_dir(&platforms) {
            for entry in rd.filter_map(|e| e.ok()) {
                if let Some(found) = scan_bin_dir(&entry.path().join("bin")) {
                    return Some(found);
                }
            }
        }
        None
    };

    for base in [Path::new("/opt"), Path::new("/usr/lib/openfoam")] {
        if let Ok(rd) = std::fs::read_dir(base) {
            let mut dirs: Vec<PathBuf> = rd
                .filter_map(|e| e.ok())
                .map(|e| e.path())
                .filter(|p| {
                    p.is_dir()
                        && p.file_name()
                            .and_then(|n| n.to_str())
                            .is_some_and(|s| s.to_ascii_lowercase().contains("openfoam"))
                })
                .collect();
            dirs.sort_by(|a, b| b.file_name().cmp(&a.file_name()));
            for d in dirs {
                if let Some(found) = scan_openfoam_root(&d) {
                    return Some(found);
                }
            }
        }
    }

    None
}

/// Explicit solver convergence classification separating process completion, missing conservation
/// evidence, and true numerical convergence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum OpenFoamConvergenceStatus {
    /// Solver satisfied all `residualControl` criteria AND verified bounded mass continuity.
    Converged,
    /// Process completed cleanly (`exit_code == 0` and `End` marker), but numerical residuals or
    /// mass continuity violated convergence criteria.
    NotConverged,
    /// Residuals met targets, but mass-conservation diagnostics (`time step continuity errors`)
    /// were missing from solver output — NEVER treated as a verified `Converged` PASS.
    NotVerified,
    /// Process failed, aborted early, or produced no valid solver completion output.
    #[default]
    Failed,
}

/// Explicit mass-conservation verification status parsed from OpenFOAM continuity diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum ConservationStatus {
    /// Both local and cumulative continuity errors were parsed, finite, and within limits.
    Verified,
    /// Parsed local or cumulative continuity error exceeded acceptable mass-conservation limits.
    Violated,
    /// Solver log contained no continuity-error diagnostics (mass conservation unproven).
    #[default]
    Missing,
    /// Parsed continuity diagnostic was non-finite (NaN / Inf).
    Invalid,
}

/// Result of executing an exported OpenFOAM CFD case via `Allrun`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamSolveResult {
    pub solver_binary: String,
    pub exit_code: i32,
    /// Whether the OpenFOAM process exited cleanly (`exit_code == 0` with `End` or convergence marker).
    /// Process completion alone does NOT imply numerical convergence.
    #[serde(default)]
    pub completed: bool,
    /// True ONLY when numerical convergence criteria (`SIMPLE solution converged` or `residualControl`) were met.
    pub converged: bool,
    #[serde(default)]
    pub convergence_status: OpenFoamConvergenceStatus,
    /// Number of SIMPLE outer iterations observed in solver stdout.
    #[serde(default)]
    pub iterations: usize,
    /// Final outer-iteration initial residuals parsed per field (`p`, `Ux`, `Uy`, `Uz`, `k`, `omega`).
    #[serde(default)]
    pub final_residuals: std::collections::BTreeMap<String, f64>,
    /// Final parsed OpenFOAM local continuity error (`sum local = ...`).
    #[serde(default)]
    pub final_local_continuity_error: Option<f64>,
    /// Final parsed OpenFOAM cumulative continuity error (`time step continuity errors : ... cumulative = ...`).
    #[serde(default)]
    pub final_continuity_error: Option<f64>,
    /// Explicit mass-conservation status (`Verified` | `Violated` | `Missing` | `Invalid`).
    #[serde(default)]
    pub conservation_status: ConservationStatus,
    /// `true` ONLY when `conservation_status == ConservationStatus::Verified` (missing data is `false`).
    #[serde(default)]
    pub continuity_ok: bool,
    /// Explicit human-readable termination / convergence diagnosis.
    #[serde(default)]
    pub termination_reason: String,
    pub elapsed_s: f64,
    pub pressure_drop_bar: Option<f64>,
    pub drag_torque_nm: Option<f64>,
    pub stdout_tail: String,
    pub stderr_tail: String,
    /// Unmistakable top-level verdict (`Pass` ONLY on converged + verified-continuity real 3D solve).
    #[serde(default)]
    pub overall_verdict: OpenFoamOverallVerdict,
    /// Layer 1: 1D analytical screening metadata (populated from case manifest when present).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub estimation: Option<OpenFoamAnalyticalEstimation>,
    /// Layer 2: Incompressible physical model validity (populated from case manifest when present).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_validity: Option<OpenFoamModelValidity>,
    /// Layer 3: Case export & solver launch suitability (populated from case manifest when present).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub case_suitability: Option<OpenFoamCaseSuitability>,
    /// Layer 4: Solver execution lifecycle outcome.
    #[serde(default)]
    pub solver_outcome: OpenFoamSolverOutcome,
    /// 1D hydraulic screening index (`0..100`) carried from the exported case manifest (NOT a 3D CFD proof).
    #[serde(default)]
    pub screening_index_0_100: f64,
    /// Verified 3D CFD score (`0..100`), `Some(score)` ONLY when `overall_verdict == OpenFoamOverallVerdict::Pass`
    /// (converged real 3D solver + verified mass conservation + valid manifest); strictly `None` otherwise.
    #[serde(default)]
    pub verified_cfd_score: Option<f64>,
}

/// Complete 4-layer end-to-end OpenFOAM workflow report returned by [`run_openfoam_workflow_for_part`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamWorkflowReport {
    pub overall_verdict: OpenFoamOverallVerdict,
    pub estimation: OpenFoamAnalyticalEstimation,
    pub model_validity: OpenFoamModelValidity,
    pub case_suitability: OpenFoamCaseSuitability,
    pub solver_outcome: OpenFoamSolverOutcome,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub quick_analysis: Option<OpenFoamQuickResult>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub export_report: Option<OpenFoamExportReport>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub solve_result: Option<OpenFoamSolveResult>,
    pub files_written_count: usize,
    pub summary: String,
}

impl OpenFoamWorkflowReport {
    /// Returns the verified 3D CFD score (`Some(0..=100)`) ONLY when `overall_verdict == Pass`
    /// and a converged 3D OpenFOAM solver run verified mass continuity; strictly `None` otherwise.
    pub fn verified_cfd_score(&self) -> Option<f64> {
        if self.overall_verdict != OpenFoamOverallVerdict::Pass {
            return None;
        }
        self.solve_result
            .as_ref()
            .and_then(|s| s.verified_cfd_score)
    }

    /// Returns the Layer-1 1D hydraulic screening index (`0..100`), strictly distinct from a
    /// verified 3D CFD score.
    pub fn screening_index_0_100(&self) -> f64 {
        self.quick_analysis
            .as_ref()
            .map(|q| q.screening_index_0_100)
            .unwrap_or(self.estimation.screening_index_0_100)
    }
}

/// Runs `Allrun` inside `case_dir` with a bounded wall-clock timeout if an OpenFOAM binary is
/// installed, returning convergence status and parsed `postProcessing` pressure drop & drag torque.
pub fn run_openfoam_case(
    case_dir: &Path,
    timeout_secs: u64,
) -> Result<OpenFoamSolveResult, CoreError> {
    run_openfoam_case_with_solver_bin(case_dir, timeout_secs, &crate::job::JobContext::new(), None)
}

/// Runs `Allrun` inside `case_dir` with cooperative [`crate::job::JobContext`] cancellation and
/// full process-group termination (`kill -KILL -pgid` on Unix / `taskkill /F /T` on Windows).
pub fn run_openfoam_case_with_context(
    case_dir: &Path,
    timeout_secs: u64,
    ctx: &crate::job::JobContext,
) -> Result<OpenFoamSolveResult, CoreError> {
    run_openfoam_case_with_solver_bin(case_dir, timeout_secs, ctx, None)
}

/// Runs `Allrun` inside `case_dir` with cooperative [`crate::job::JobContext`] cancellation and
/// an optional explicit `solver_bin_override` (ZERO global `std::env::set_var` mutation — safe for
/// concurrent/offline tests and custom solver binary paths).
///
/// If `hainbuch_case_manifest.json` is present inside `case_dir`, enforces
/// `case_suitability.solver_launch_allowed && model_validity.incompressible_model_valid` BEFORE
/// spawning any subprocess.
pub fn run_openfoam_case_with_solver_bin(
    case_dir: &Path,
    timeout_secs: u64,
    ctx: &crate::job::JobContext,
    solver_bin_override: Option<&Path>,
) -> Result<OpenFoamSolveResult, CoreError> {
    if let Err(je) = ctx.check() {
        return Err(CoreError::InvalidDocument(format!("OpenFOAM {je}")));
    }
    if !case_dir.is_dir() {
        return Err(CoreError::InvalidDocument(format!(
            "OpenFOAM-Case-Verzeichnis nicht gefunden: {}",
            case_dir.display()
        )));
    }
    let allrun = case_dir.join("Allrun");
    if !allrun.is_file() {
        return Err(CoreError::InvalidDocument(format!(
            "OpenFOAM Allrun-Skript nicht gefunden: {}",
            allrun.display()
        )));
    }

    // Fail-closed pre-launch gate on exported case manifest (if present) BEFORE invoking any binary.
    let manifest_path = case_dir.join(OPENFOAM_CASE_MANIFEST_FILENAME);
    let manifest: Option<OpenFoamCaseManifest> = if manifest_path.is_file() {
        let raw = std::fs::read_to_string(&manifest_path)?;
        let parsed: OpenFoamCaseManifest = serde_json::from_str(&raw).map_err(|e| {
            CoreError::InvalidDocument(format!(
                "OpenFOAM-Case-Manifest beschädigt ({}): {e}",
                manifest_path.display()
            ))
        })?;
        if !parsed.case_suitability.solver_launch_allowed
            || !parsed.model_validity.incompressible_model_valid
        {
            return Err(CoreError::InvalidDocument(format!(
                "OpenFOAM-Solver-Start blockiert (Manifest ungültig): {}",
                parsed.case_suitability.blocking_reasons.join("; ")
            )));
        }
        Some(parsed)
    } else {
        None
    };

    let solver_bin = match solver_bin_override {
        Some(p) => {
            if is_executable_file(p) {
                p.to_path_buf()
            } else {
                return Err(CoreError::InvalidDocument(format!(
                    "Angegebenes OpenFOAM-Solver-Binary nicht ausführbar oder nicht gefunden: {}",
                    p.display()
                )));
            }
        }
        None => find_openfoam_binary().ok_or_else(|| {
            CoreError::InvalidDocument(
                "OpenFOAM-Solver (simpleFoam / foamRun) nicht gefunden. Bitte OpenFOAM (z. B. OpenFOAM v2312, Linux-Paket oder Docker-Image `opencfd/openfoam-default`) installieren oder `HAINBUCH_OPENFOAM_BIN` setzen."
                    .into(),
            )
        })?,
    };

    let t0 = Instant::now();
    let timeout = Duration::from_secs(timeout_secs.clamp(5, 7200));
    const MAX_PIPE_BYTES: u64 = 4 * 1024 * 1024;

    let mut cmd = Command::new("bash");
    cmd.arg("./Allrun")
        .current_dir(case_dir)
        .env("HAINBUCH_OPENFOAM_SOLVER_BIN", &solver_bin)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());

    // Place bash + all spawned OpenFOAM tools (blockMesh/snappyHexMesh/simpleFoam) in their own
    // process group so timeouts terminate the entire tree and close inherited pipe FDs cleanly.
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        cmd.process_group(0);
    }

    if let Some(bin_dir) = solver_bin.parent() {
        let mut paths: Vec<PathBuf> = vec![bin_dir.to_path_buf()];
        if let Some(existing) = std::env::var_os("PATH") {
            paths.extend(std::env::split_paths(&existing));
        }
        if let Ok(joined) = std::env::join_paths(paths) {
            cmd.env("PATH", joined);
        }
    }

    let mut child = cmd.spawn().map_err(|e| {
        CoreError::InvalidDocument(format!(
            "OpenFOAM Allrun konnte nicht gestartet werden ({}): {e}",
            allrun.display()
        ))
    })?;
    let child_pid = child.id();

    let stdout_handle = child
        .stdout
        .take()
        .map(|pipe| std::thread::spawn(move || read_pipe_tail(pipe, MAX_PIPE_BYTES as usize)));
    let stderr_handle = child
        .stderr
        .take()
        .map(|pipe| std::thread::spawn(move || read_pipe_tail(pipe, MAX_PIPE_BYTES as usize)));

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
                        "OpenFOAM abgebrochen ({je}) - Subprozessgruppe beendet."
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
                        "OpenFOAM Timeout nach {} s - Subprozess wurde abgebrochen.",
                        timeout.as_secs()
                    )));
                }
                let remaining = deadline.saturating_duration_since(now);
                std::thread::sleep(remaining.min(Duration::from_millis(25)));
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
                    "Fehler beim Warten auf OpenFOAM: {e}"
                )));
            }
        }
    };

    let elapsed_s = t0.elapsed().as_secs_f64();
    let stdout_str = stdout_handle
        .and_then(|h| h.join().ok())
        .map(|b| String::from_utf8_lossy(&b).to_string())
        .unwrap_or_default();
    let stderr_str = stderr_handle
        .and_then(|h| h.join().ok())
        .map(|b| String::from_utf8_lossy(&b).to_string())
        .unwrap_or_default();

    let exit_code = status.code().unwrap_or(-1);
    let residual_targets = parse_openfoam_residual_targets(&case_dir.join("system/fvSolution"));
    let log_analysis = parse_openfoam_solver_log(&stdout_str, exit_code, &residual_targets);

    let rho_inf = parse_rho_inf(&case_dir.join("system/controlDict")).unwrap_or(995.0);
    let p_in = parse_latest_surface_scalar(&case_dir.join("postProcessing/inletPressure"));
    let p_out = parse_latest_surface_scalar(&case_dir.join("postProcessing/outletPressure"));
    let pressure_drop_bar = match (p_in, p_out) {
        (Some(pi), Some(po)) if pi.is_finite() && po.is_finite() => {
            Some((pi - po) * rho_inf * 1.0e-5)
        }
        _ => None,
    };
    let drag_torque_nm = parse_latest_drag_torque_y(&case_dir.join("postProcessing/forces"));

    let solver_outcome = if log_analysis.completed {
        OpenFoamSolverOutcome::Completed
    } else {
        OpenFoamSolverOutcome::Failed
    };
    let manifest_ok = manifest.as_ref().is_none_or(|m| {
        m.model_validity.incompressible_model_valid && m.case_suitability.solver_launch_allowed
    });
    let overall_verdict = match log_analysis.status {
        OpenFoamConvergenceStatus::Converged
            if log_analysis.converged && log_analysis.continuity_ok && manifest_ok =>
        {
            OpenFoamOverallVerdict::Pass
        }
        OpenFoamConvergenceStatus::NotVerified => OpenFoamOverallVerdict::NotVerified,
        _ => OpenFoamOverallVerdict::Fail,
    };

    let screening_index_0_100 = manifest
        .as_ref()
        .map(|m| {
            if m.estimation.screening_index_0_100.is_finite() {
                m.estimation.screening_index_0_100.clamp(0.0, 100.0)
            } else {
                0.0
            }
        })
        .unwrap_or(0.0);
    let verified_cfd_score = if overall_verdict == OpenFoamOverallVerdict::Pass {
        let verified_val = if screening_index_0_100 > 0.0 {
            screening_index_0_100
        } else {
            100.0
        };
        Some(verified_val)
    } else {
        None
    };

    Ok(OpenFoamSolveResult {
        solver_binary: solver_bin.to_string_lossy().to_string(),
        exit_code,
        completed: log_analysis.completed,
        converged: log_analysis.converged,
        convergence_status: log_analysis.status,
        iterations: log_analysis.iterations,
        final_residuals: log_analysis.final_residuals,
        final_local_continuity_error: log_analysis.final_local_continuity_error,
        final_continuity_error: log_analysis.final_continuity_error,
        conservation_status: log_analysis.conservation_status,
        continuity_ok: log_analysis.continuity_ok,
        termination_reason: log_analysis.termination_reason,
        elapsed_s,
        pressure_drop_bar,
        drag_torque_nm,
        stdout_tail: tail_lines(&stdout_str, 40),
        stderr_tail: tail_lines(&stderr_str, 40),
        overall_verdict,
        estimation: manifest.as_ref().map(|m| m.estimation.clone()),
        model_validity: manifest.as_ref().map(|m| m.model_validity.clone()),
        case_suitability: manifest.as_ref().map(|m| m.case_suitability.clone()),
        solver_outcome,
        screening_index_0_100,
        verified_cfd_score,
    })
}

/// End-to-end fail-closed OpenFOAM workflow for a live `PartDocument`:
/// 1. Validates confirmed passages, live canonical B-Rep SHA-256, and incompressible model validity
///    in memory **BEFORE** creating any directory/file or checking/invoking any solver binary.
/// 2. If invalid/unconfirmed/compressible/stale: writes **0 files**, invokes solver **0 times**,
///    and returns `solver_outcome = BlockedBeforeExport`.
/// 3. If valid and no solver binary is available: exports the validated offline case draft and
///    reports `solver_outcome = SolverNotInstalled` + `overall_verdict = NotVerified` honestly
///    (never falsely claiming the solver ran or passed!).
/// 4. If valid and solver binary is available (or supplied via `solver_bin_override` with ZERO
///    `std::env::set_var`): runs `Allrun` and returns full 4-layer convergence & continuity verdict.
pub fn run_openfoam_workflow_for_part(
    doc: &PartDocument,
    cfg: &OpenFoamConfig,
    case_dir: &Path,
    timeout_secs: u64,
    ctx: &crate::job::JobContext,
    solver_bin_override: Option<&Path>,
) -> OpenFoamWorkflowReport {
    let quick = match evaluate_openfoam_for_part(doc, None, cfg) {
        Ok(q) => q,
        Err(e) => {
            let msg = format!("OpenFOAM-Vorprüfung fehlgeschlagen (0 Dateien geschrieben): {e}");
            return OpenFoamWorkflowReport {
                overall_verdict: OpenFoamOverallVerdict::Fail,
                estimation: OpenFoamAnalyticalEstimation::default(),
                model_validity: OpenFoamModelValidity {
                    status: OpenFoamModelValidityStatus::InvalidInputs,
                    incompressible_model_valid: false,
                    reason: msg.clone(),
                    ..OpenFoamModelValidity::default()
                },
                case_suitability: OpenFoamCaseSuitability {
                    case_export_allowed: false,
                    solver_launch_allowed: false,
                    blocking_reasons: vec![msg.clone()],
                    ..OpenFoamCaseSuitability::default()
                },
                solver_outcome: OpenFoamSolverOutcome::BlockedBeforeExport,
                quick_analysis: None,
                export_report: None,
                solve_result: None,
                files_written_count: 0,
                summary: msg,
            };
        }
    };

    // Fail closed BEFORE any filesystem creation or solver spawn!
    if !quick.case_suitability.case_export_allowed
        || !quick.case_suitability.solver_launch_allowed
        || !quick.model_validity.incompressible_model_valid
    {
        let summary = format!(
            "Blockiert vor Case-Export (0 Dateien geschrieben, 0 Solver-Aufrufe): {}",
            quick.case_suitability.blocking_reasons.join("; ")
        );
        return OpenFoamWorkflowReport {
            overall_verdict: quick.overall_verdict,
            estimation: quick.estimation.clone(),
            model_validity: quick.model_validity.clone(),
            case_suitability: quick.case_suitability.clone(),
            solver_outcome: OpenFoamSolverOutcome::BlockedBeforeExport,
            quick_analysis: Some(quick),
            export_report: None,
            solve_result: None,
            files_written_count: 0,
            summary,
        };
    }

    // Valid case: export files first, then check/run solver.
    let export_report = match export_openfoam_case(doc, cfg, case_dir) {
        Ok(rep) => rep,
        Err(e) => {
            let msg = format!("OpenFOAM-Case-Export fehlgeschlagen: {e}");
            return OpenFoamWorkflowReport {
                overall_verdict: OpenFoamOverallVerdict::Fail,
                estimation: quick.estimation.clone(),
                model_validity: quick.model_validity.clone(),
                case_suitability: quick.case_suitability.clone(),
                solver_outcome: OpenFoamSolverOutcome::BlockedBeforeExport,
                quick_analysis: Some(quick),
                export_report: None,
                solve_result: None,
                files_written_count: 0,
                summary: msg,
            };
        }
    };
    let files_written_count = export_report.files_written.len();

    let resolved_solver = match solver_bin_override {
        Some(p) if is_executable_file(p) => Some(p.to_path_buf()),
        Some(_) => None,
        None => find_openfoam_binary(),
    };

    let Some(solver_path) = resolved_solver else {
        return OpenFoamWorkflowReport {
            overall_verdict: OpenFoamOverallVerdict::NotVerified,
            estimation: export_report.estimation.clone(),
            model_validity: export_report.model_validity.clone(),
            case_suitability: export_report.case_suitability.clone(),
            solver_outcome: OpenFoamSolverOutcome::SolverNotInstalled,
            quick_analysis: Some(export_report.quick_analysis.clone()),
            export_report: Some(export_report),
            solve_result: None,
            files_written_count,
            summary: "OpenFOAM solver (simpleFoam / foamRun) not installed: solver did NOT run (NOT_VERIFIED). Validated offline case files exported as draft only — no 3D CFD proof or production approval."
                .to_string(),
        };
    };

    match run_openfoam_case_with_solver_bin(case_dir, timeout_secs, ctx, Some(&solver_path)) {
        Ok(solve) => {
            let summary = format!(
                "OpenFOAM {:?} (exit {}, {} iters, verdict={:?}): {}",
                solve.solver_outcome,
                solve.exit_code,
                solve.iterations,
                solve.overall_verdict,
                solve.termination_reason
            );
            OpenFoamWorkflowReport {
                overall_verdict: solve.overall_verdict,
                estimation: export_report.estimation.clone(),
                model_validity: export_report.model_validity.clone(),
                case_suitability: export_report.case_suitability.clone(),
                solver_outcome: solve.solver_outcome,
                quick_analysis: Some(export_report.quick_analysis.clone()),
                export_report: Some(export_report),
                solve_result: Some(solve),
                files_written_count,
                summary,
            }
        }
        Err(e) => {
            let summary = format!("OpenFOAM-Solver-Ausführung fehlgeschlagen: {e}");
            OpenFoamWorkflowReport {
                overall_verdict: OpenFoamOverallVerdict::Fail,
                estimation: export_report.estimation.clone(),
                model_validity: export_report.model_validity.clone(),
                case_suitability: export_report.case_suitability.clone(),
                solver_outcome: OpenFoamSolverOutcome::Failed,
                quick_analysis: Some(export_report.quick_analysis.clone()),
                export_report: Some(export_report),
                solve_result: None,
                files_written_count,
                summary,
            }
        }
    }
}

struct OpenFoamLogAnalysis {
    completed: bool,
    converged: bool,
    status: OpenFoamConvergenceStatus,
    iterations: usize,
    final_residuals: std::collections::BTreeMap<String, f64>,
    final_local_continuity_error: Option<f64>,
    final_continuity_error: Option<f64>,
    conservation_status: ConservationStatus,
    continuity_ok: bool,
    termination_reason: String,
}

fn default_openfoam_residual_targets() -> std::collections::BTreeMap<String, f64> {
    let mut map = std::collections::BTreeMap::new();
    for (k, v) in [
        ("p", 1.0e-4),
        ("Ux", 1.0e-4),
        ("Uy", 1.0e-4),
        ("Uz", 1.0e-4),
        ("k", 1.0e-4),
        ("omega", 1.0e-4),
    ] {
        map.insert(k.to_string(), v);
    }
    map
}

fn parse_openfoam_residual_targets(
    fv_solution_path: &Path,
) -> std::collections::BTreeMap<String, f64> {
    let mut targets = default_openfoam_residual_targets();
    let Ok(txt) = std::fs::read_to_string(fv_solution_path) else {
        return targets;
    };
    let mut in_rc = false;
    let mut brace_depth = 0usize;
    for line in txt.lines() {
        let trimmed = line.split("//").next().unwrap_or("").trim();
        if trimmed.is_empty() {
            continue;
        }
        if !in_rc {
            if trimmed.starts_with("residualControl") {
                in_rc = true;
                if trimmed.contains('{') {
                    brace_depth = 1;
                }
            }
            continue;
        }
        if trimmed.contains('{') {
            brace_depth += trimmed.matches('{').count();
        }
        if trimmed.contains('}') {
            let closes = trimmed.matches('}').count();
            if closes >= brace_depth {
                break;
            }
            brace_depth -= closes;
        }
        let cleaned = trimmed.trim_end_matches(';').trim();
        let parts: Vec<&str> = cleaned.split_whitespace().collect();
        if parts.len() >= 2 {
            if let Ok(val) = parts[1].parse::<f64>() {
                if val.is_finite() && val > 0.0 {
                    let key = parts[0].trim_matches('"');
                    match key {
                        "p" => {
                            targets.insert("p".into(), val);
                        }
                        "U" => {
                            targets.insert("Ux".into(), val);
                            targets.insert("Uy".into(), val);
                            targets.insert("Uz".into(), val);
                        }
                        "(k|omega)" | "k|omega" => {
                            targets.insert("k".into(), val);
                            targets.insert("omega".into(), val);
                        }
                        other => {
                            targets.insert(other.into(), val);
                        }
                    }
                }
            }
        }
    }
    targets
}

/// Parses OpenFOAM `simpleFoam` / `foamRun` stdout to distinguish process completion (`End`)
/// from genuine numerical convergence (`SIMPLE solution converged` or outer-iteration initial
/// residuals below `fvSolution` `residualControl` thresholds).
fn parse_openfoam_solver_log(
    stdout: &str,
    exit_code: i32,
    residual_targets: &std::collections::BTreeMap<String, f64>,
) -> OpenFoamLogAnalysis {
    let mut iterations = 0usize;
    let mut final_residuals: std::collections::BTreeMap<String, f64> =
        std::collections::BTreeMap::new();
    let mut seen_fields_in_step: std::collections::HashSet<String> =
        std::collections::HashSet::new();
    let mut residual_non_finite = false;
    let mut final_local_continuity_error: Option<f64> = None;
    let mut final_continuity_error: Option<f64> = None;
    let mut continuity_non_finite = false;
    let mut saw_simple_converged = false;
    let mut saw_end_marker = false;
    let mut saw_fatal_error = false;

    for raw_line in stdout.lines() {
        let line = raw_line.trim();
        if line == "End" {
            saw_end_marker = true;
        }
        if line.contains("FOAM FATAL ERROR") || line.contains("FOAM FATAL IO ERROR") {
            saw_fatal_error = true;
        }
        if line.contains("SIMPLE solution converged") {
            saw_simple_converged = true;
            if let Some(pos) = line.find(" in ") {
                if let Some(num_tok) = line[pos + 4..].split_whitespace().next() {
                    if let Ok(n) = num_tok.parse::<usize>() {
                        iterations = iterations.max(n);
                    }
                }
            }
        }
        if let Some(rest) = line.strip_prefix("Time = ") {
            // Reset `saw_end_marker` on every new solver time step so pre-processing utilities
            // (`blockMesh`, `snappyHexMesh`, `checkMesh`) emitting `End` in a shared `Allrun` log
            // NEVER falsely mark `simpleFoam` as finished.
            saw_end_marker = false;
            seen_fields_in_step.clear();
            if let Some(tok) = rest.split_whitespace().next() {
                if let Ok(n) = tok.parse::<usize>() {
                    iterations = iterations.max(n);
                } else if let Ok(t) = tok.parse::<f64>() {
                    if t.is_finite() && t > 0.0 {
                        iterations = iterations.saturating_add(1);
                    }
                }
            }
        }
        // Standard OpenFOAM mass conservation diagnostic:
        // "time step continuity errors : sum local = 1.2e-06, global = -3.4e-08, cumulative = 5.6e-05"
        if line.contains("continuity errors") {
            let parse_metric = |key: &str| -> Option<(f64, bool)> {
                let pos = line.find(key)?;
                let after = &line[pos + key.len()..];
                let tok = after.split([',', ' ', '\t']).next().unwrap_or("");
                if let Ok(val) = tok.parse::<f64>() {
                    Some((val, !val.is_finite()))
                } else if tok.eq_ignore_ascii_case("nan")
                    || tok.eq_ignore_ascii_case("inf")
                    || tok.eq_ignore_ascii_case("-inf")
                {
                    Some((f64::NAN, true))
                } else {
                    None
                }
            };
            if let Some((val, bad)) = parse_metric("sum local = ") {
                final_local_continuity_error = Some(val);
                if bad {
                    continuity_non_finite = true;
                }
            }
            if let Some((val, bad)) = parse_metric("cumulative = ") {
                final_continuity_error = Some(val);
                if bad {
                    continuity_non_finite = true;
                }
            }
        }
        // Standard OpenFOAM linear solver line:
        // "smoothSolver:  Solving for Ux, Initial residual = 0.00012, Final residual = 1.2e-06, No Iterations 3"
        // In OpenFOAM simpleControl, `residualControl` checks ONLY the FIRST outer-iteration
        // Initial residual per field per Time step (ignoring subsequent non-orthogonal corrector solves).
        // Any non-finite (`nan`/`inf`) or negative residual MUST poison the field and force failure.
        if let Some(sf_pos) = line.find("Solving for ") {
            let after_sf = &line[sf_pos + "Solving for ".len()..];
            if let Some(comma_pos) = after_sf.find(',') {
                let field = after_sf[..comma_pos].trim();
                if !field.is_empty() {
                    if let Some(ir_pos) = after_sf.find("Initial residual = ") {
                        let after_ir = &after_sf[ir_pos + "Initial residual = ".len()..];
                        let val_str = after_ir.split([',', ' ', '\t']).next().unwrap_or("");
                        let is_explicit_non_finite = val_str.eq_ignore_ascii_case("nan")
                            || val_str.eq_ignore_ascii_case("-nan")
                            || val_str.eq_ignore_ascii_case("inf")
                            || val_str.eq_ignore_ascii_case("-inf");
                        if is_explicit_non_finite {
                            residual_non_finite = true;
                            final_residuals.insert(field.to_string(), f64::NAN);
                        } else if let Ok(val) = val_str.parse::<f64>() {
                            if !val.is_finite() || val < 0.0 {
                                residual_non_finite = true;
                                final_residuals.insert(field.to_string(), f64::NAN);
                            } else if seen_fields_in_step.insert(field.to_string()) {
                                final_residuals.insert(field.to_string(), val);
                            }
                        }
                    }
                    // Also inspect `Final residual = ` so an inner linear solver diverging to NaN/Inf
                    // during a step can never pass unnoticed behind a finite Initial residual.
                    if let Some(fr_pos) = after_sf.find("Final residual = ") {
                        let after_fr = &after_sf[fr_pos + "Final residual = ".len()..];
                        let val_str = after_fr.split([',', ' ', '\t']).next().unwrap_or("");
                        let is_explicit_non_finite = val_str.eq_ignore_ascii_case("nan")
                            || val_str.eq_ignore_ascii_case("-nan")
                            || val_str.eq_ignore_ascii_case("inf")
                            || val_str.eq_ignore_ascii_case("-inf");
                        if is_explicit_non_finite {
                            residual_non_finite = true;
                            final_residuals.insert(field.to_string(), f64::NAN);
                        } else if let Ok(val) = val_str.parse::<f64>() {
                            if !val.is_finite() || val < 0.0 {
                                residual_non_finite = true;
                                final_residuals.insert(field.to_string(), f64::NAN);
                            }
                        }
                    }
                }
            }
        }
    }

    const MAX_LOCAL_CONTINUITY_ERR: f64 = 1.0e-3;
    const MAX_CUMULATIVE_CONTINUITY_ERR: f64 = 1.0e-2;
    let conservation_status = if continuity_non_finite {
        ConservationStatus::Invalid
    } else if final_continuity_error.is_none() || final_local_continuity_error.is_none() {
        ConservationStatus::Missing
    } else {
        let local_bad = final_local_continuity_error
            .is_some_and(|v| !v.is_finite() || v.abs() > MAX_LOCAL_CONTINUITY_ERR);
        let cum_bad = final_continuity_error
            .is_some_and(|v| !v.is_finite() || v.abs() > MAX_CUMULATIVE_CONTINUITY_ERR);
        if local_bad || cum_bad {
            ConservationStatus::Violated
        } else {
            ConservationStatus::Verified
        }
    };
    let continuity_ok = conservation_status == ConservationStatus::Verified;

    if exit_code != 0 || saw_fatal_error {
        return OpenFoamLogAnalysis {
            completed: false,
            converged: false,
            status: OpenFoamConvergenceStatus::Failed,
            iterations,
            final_residuals,
            final_local_continuity_error,
            final_continuity_error,
            conservation_status,
            continuity_ok,
            termination_reason: if saw_fatal_error {
                format!("OpenFOAM FATAL ERROR (exit code {exit_code})")
            } else {
                format!("OpenFOAM solver exited with non-zero code {exit_code}")
            },
        };
    }

    let completed = saw_simple_converged || saw_end_marker;
    if !completed {
        return OpenFoamLogAnalysis {
            completed: false,
            converged: false,
            status: OpenFoamConvergenceStatus::Failed,
            iterations,
            final_residuals,
            final_local_continuity_error,
            final_continuity_error,
            conservation_status,
            continuity_ok,
            termination_reason: "Process exited 0 without OpenFOAM 'End' or convergence marker"
                .to_string(),
        };
    }

    if matches!(
        conservation_status,
        ConservationStatus::Violated | ConservationStatus::Invalid
    ) {
        return OpenFoamLogAnalysis {
            completed: true,
            converged: false,
            status: OpenFoamConvergenceStatus::NotConverged,
            iterations,
            final_residuals,
            final_local_continuity_error,
            final_continuity_error,
            conservation_status,
            continuity_ok: false,
            termination_reason: format!(
                "Mass conservation violation at iteration {iterations}: local={:?} (limit {:.1e}), cumulative={:?} (limit {:.1e})",
                final_local_continuity_error,
                MAX_LOCAL_CONTINUITY_ERR,
                final_continuity_error,
                MAX_CUMULATIVE_CONTINUITY_ERR
            ),
        };
    }

    // Check residual criteria first so missing continuity is reported accurately vs unconverged residuals
    let mut missing_fields: Vec<String> = Vec::new();
    let mut failing_fields: Vec<String> = Vec::new();
    for (field, &limit) in residual_targets {
        match final_residuals.get(field) {
            None => missing_fields.push(field.clone()),
            Some(&val) if !val.is_finite() || val > limit => {
                failing_fields.push(format!("{field}={val:.2e} > {limit:.1e}"));
            }
            Some(_) => {}
        }
    }
    let residuals_converged = !residual_non_finite
        && (saw_simple_converged
            || (iterations > 0
                && !residual_targets.is_empty()
                && missing_fields.is_empty()
                && failing_fields.is_empty()));

    if !residuals_converged {
        let mut reasons: Vec<String> = Vec::new();
        if residual_non_finite {
            reasons.push("non-finite (NaN/Inf) or negative residual detected".to_string());
        }
        if iterations == 0 {
            reasons.push("0 solver iterations parsed".to_string());
        }
        if !missing_fields.is_empty() {
            reasons.push(format!(
                "missing residualControl fields [{}]",
                missing_fields.join(", ")
            ));
        }
        if !failing_fields.is_empty() {
            reasons.push(failing_fields.join(", "));
        }
        let detail = if reasons.is_empty() {
            "residualControl criteria not satisfied".to_string()
        } else {
            reasons.join("; ")
        };
        return OpenFoamLogAnalysis {
            completed: true,
            converged: false,
            status: OpenFoamConvergenceStatus::NotConverged,
            iterations,
            final_residuals,
            final_local_continuity_error,
            final_continuity_error,
            conservation_status,
            continuity_ok,
            termination_reason: format!(
                "Completed at End ({iterations} iterations), NOT converged: {detail}"
            ),
        };
    }

    // Residuals converged, now strictly enforce verified mass conservation (Missing -> NotVerified!)
    if conservation_status == ConservationStatus::Missing {
        return OpenFoamLogAnalysis {
            completed: true,
            converged: false,
            status: OpenFoamConvergenceStatus::NotVerified,
            iterations,
            final_residuals,
            final_local_continuity_error,
            final_continuity_error,
            conservation_status,
            continuity_ok: false,
            termination_reason: format!(
                "NOT_VERIFIED at iteration {iterations}: residuals satisfied, but mass continuity diagnostics ('time step continuity errors') are missing from OpenFOAM log"
            ),
        };
    }

    OpenFoamLogAnalysis {
        completed: true,
        converged: true,
        status: OpenFoamConvergenceStatus::Converged,
        iterations,
        final_residuals,
        final_local_continuity_error,
        final_continuity_error,
        conservation_status,
        continuity_ok: true,
        termination_reason: if saw_simple_converged {
            format!(
                "SIMPLE solution converged in {iterations} iterations (residualControl + mass continuity verified)"
            )
        } else {
            format!(
                "Completed at iteration {iterations} with all {} residualControl fields below targets + mass continuity verified",
                residual_targets.len()
            )
        },
    }
}

// ============================================================================
// Internal Helpers
// ============================================================================

fn read_pipe_tail<R: Read>(mut pipe: R, max_bytes: usize) -> Vec<u8> {
    let mut ring = std::collections::VecDeque::with_capacity(max_bytes.min(64 * 1024));
    let mut chunk = [0u8; 8192];
    while let Ok(n) = pipe.read(&mut chunk) {
        if n == 0 {
            break;
        }
        if max_bytes == 0 {
            continue;
        }
        if n >= max_bytes {
            ring.clear();
            ring.extend(&chunk[n - max_bytes..n]);
        } else {
            let overflow = (ring.len() + n).saturating_sub(max_bytes);
            if overflow > 0 {
                ring.drain(..overflow);
            }
            ring.extend(&chunk[..n]);
        }
    }
    ring.into_iter().collect()
}

fn sanitize_case_identifier(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' || ch == '-' {
            out.push(ch);
        } else if (ch.is_whitespace() || ch == '.' || ch == '/')
            && !out.ends_with('_')
            && !out.is_empty()
        {
            out.push('_');
        }
    }
    let trimmed = out.trim_matches(|c| c == '_' || c == '-');
    if trimmed.is_empty() {
        String::new()
    } else if trimmed.chars().next().is_some_and(|c| c.is_ascii_digit()) {
        format!("part_{trimmed}")
    } else {
        trimmed.to_string()
    }
}

/// Scales an STL file written in millimeters into SI meters (`* 1e-3`) in place, returning the
/// triangle count so OpenFOAM `snappyHexMesh` matches `blockMeshDict` (`convertToMeters 0.001`).
fn scale_stl_mm_to_meters(path: &Path) -> Result<usize, CoreError> {
    let mut bytes = std::fs::read(path)?;
    if bytes.len() >= 84 {
        let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        if bytes.len() == 84 + count.saturating_mul(50) {
            for t in 0..count {
                let base = 84 + t * 50;
                // Binary STL triangle: bytes 0..12 = unit normal (keep), bytes 12..48 = 9 vertex f32s
                for v in 0..9 {
                    let off = base + 12 + v * 4;
                    let val = f32::from_le_bytes([
                        bytes[off],
                        bytes[off + 1],
                        bytes[off + 2],
                        bytes[off + 3],
                    ]);
                    let scaled = (val * 1.0e-3_f32).to_le_bytes();
                    bytes[off..off + 4].copy_from_slice(&scaled);
                }
            }
            std::fs::write(path, &bytes)?;
            return Ok(count);
        }
    }
    // Fallback for ASCII STL
    let text = String::from_utf8_lossy(&bytes);
    let mut out = String::with_capacity(text.len());
    let mut count = 0usize;
    for line in text.lines() {
        let trimmed = line.trim_start();
        if trimmed.starts_with("facet normal") {
            count += 1;
            out.push_str(line);
            out.push('\n');
        } else if let Some(rest) = trimmed.strip_prefix("vertex ") {
            let nums: Vec<f64> = rest
                .split_whitespace()
                .filter_map(|t| t.parse::<f64>().ok())
                .collect();
            if nums.len() == 3 {
                out.push_str(&format!(
                    "      vertex {:.9e} {:.9e} {:.9e}\n",
                    nums[0] * 1.0e-3,
                    nums[1] * 1.0e-3,
                    nums[2] * 1.0e-3
                ));
            } else {
                out.push_str(line);
                out.push('\n');
            }
        } else {
            out.push_str(line);
            out.push('\n');
        }
    }
    std::fs::write(path, out.as_bytes())?;
    Ok(count)
}

fn tail_lines(s: &str, max_lines: usize) -> String {
    let lines: Vec<&str> = s.lines().collect();
    if lines.len() <= max_lines {
        s.to_string()
    } else {
        lines[lines.len() - max_lines..].join("\n")
    }
}

fn parse_rho_inf(control_dict: &Path) -> Option<f64> {
    let text = std::fs::read_to_string(control_dict).ok()?;
    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("rhoInf") {
            let val_str = rest.trim().trim_end_matches(';').trim();
            if let Ok(v) = val_str.parse::<f64>() {
                if v.is_finite() && v > 0.0 {
                    return Some(v);
                }
            }
        }
    }
    None
}

fn find_latest_dat_file(root: &Path, filename_contains: &str) -> Option<PathBuf> {
    let rd = std::fs::read_dir(root).ok()?;
    let mut time_dirs: Vec<(f64, PathBuf)> = rd
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| p.is_dir())
        .filter_map(|p| {
            let t = p.file_name()?.to_str()?.parse::<f64>().ok()?;
            Some((t, p))
        })
        .collect();
    time_dirs.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (_, dir) in time_dirs {
        if let Ok(files) = std::fs::read_dir(&dir) {
            for f in files.filter_map(|e| e.ok()).map(|e| e.path()) {
                if f.is_file()
                    && f.file_name()
                        .and_then(|n| n.to_str())
                        .is_some_and(|s| s.contains(filename_contains))
                {
                    return Some(f);
                }
            }
        }
    }
    None
}

fn parse_latest_surface_scalar(root: &Path) -> Option<f64> {
    let dat = find_latest_dat_file(root, "surfaceFieldValue")?;
    let text = std::fs::read_to_string(dat).ok()?;
    for line in text.lines().rev() {
        let t = line.trim();
        if t.is_empty() || t.starts_with('#') {
            continue;
        }
        let mut cols = t.split_whitespace();
        let _time = cols.next()?;
        let val = cols.next()?.parse::<f64>().ok()?;
        if val.is_finite() {
            return Some(val);
        }
    }
    None
}

fn parse_latest_drag_torque_y(root: &Path) -> Option<f64> {
    let (dat, is_moment_file) = if let Some(p) = find_latest_dat_file(root, "moment") {
        (p, true)
    } else {
        (find_latest_dat_file(root, "forces")?, false)
    };
    let text = std::fs::read_to_string(dat).ok()?;
    for line in text.lines().rev() {
        let t = line.trim();
        if t.is_empty() || t.starts_with('#') {
            continue;
        }
        let cleaned = t.replace(['(', ')'], " ");
        let nums: Vec<f64> = cleaned
            .split_whitespace()
            .filter_map(|tok| tok.parse::<f64>().ok())
            .collect();
        if is_moment_file {
            // OpenFOAM moment.dat columns: time, total(x y z), pressure(x y z), viscous(x y z)
            if nums.len() >= 4 && nums[2].is_finite() {
                return Some(nums[2].abs());
            }
        } else if nums.len() >= 19 {
            // Combined forces.dat with porous terms:
            // time, Fp(1..4), Fv(4..7), Fpor(7..10), Mp(10..13), Mv(13..16), Mpor(16..19)
            let my = nums[11] + nums[14] + nums[17];
            if my.is_finite() {
                return Some(my.abs());
            }
        } else if nums.len() >= 13 {
            // Combined forces.dat without porous terms:
            // time, Fp(1..4), Fv(4..7), Mp(7..10), Mv(10..13)
            let my = nums[8] + nums[11];
            if my.is_finite() {
                return Some(my.abs());
            }
        }
    }
    None
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn normalize3(v: [f64; 3]) -> Option<[f64; 3]> {
    let len = dot3(v, v).sqrt();
    if len.is_finite() && len > 1.0e-12 {
        Some([v[0] / len, v[1] / len, v[2] / len])
    } else {
        None
    }
}

fn point_to_line_dist(p: [f64; 3], orig: [f64; 3], unit_dir: [f64; 3]) -> f64 {
    let diff = [p[0] - orig[0], p[1] - orig[1], p[2] - orig[2]];
    let proj = dot3(diff, unit_dir);
    let perp = [
        diff[0] - proj * unit_dir[0],
        diff[1] - proj * unit_dir[1],
        diff[2] - proj * unit_dir[2],
    ];
    dot3(perp, perp).sqrt()
}

fn project_bbox_onto_dir(bmin: [f64; 3], bmax: [f64; 3], dir: [f64; 3]) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &x in &[bmin[0], bmax[0]] {
        for &y in &[bmin[1], bmax[1]] {
            for &z in &[bmin[2], bmax[2]] {
                let p = x * dir[0] + y * dir[1] + z * dir[2];
                lo = lo.min(p);
                hi = hi.max(p);
            }
        }
    }
    (lo, hi)
}

// ============================================================================
// Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BasePlane, FeatureKind, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    fn make_test_chuck_with_kss_bores() -> PartDocument {
        let mut doc = PartDocument::empty("TestChuck_KSS_CFD");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 82.5, false);
        let sk_id = doc.push_feature(
            "Skizze_Aussen",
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
                depth_mm: 100.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "KSS_Spuelbohrungen_6x5",
            FeatureKind::CircularHolePattern {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                bolt_circle_dia_mm: 120.0,
                hole_dia_mm: 5.0,
                count: 6,
                start_angle_deg: 0.0,
                depth_mm: 80.0,
                through_all: false,
            },
        );
        doc
    }

    #[test]
    fn kss_windage_cubic_gap_law_and_case_export_complete() {
        let cfg_tight = OpenFoamConfig {
            joint_gap_um: 5.0,
            ..Default::default()
        };
        let res_tight = compute_kss_windage_analysis(&cfg_tight);

        let mut cfg_3x = cfg_tight.clone();
        cfg_3x.joint_gap_um = 15.0;
        let res_3x = compute_kss_windage_analysis(&cfg_3x);

        // Exact cubic annular Poiseuille law: 3x gap => 27.0x leakage
        let ratio = res_3x.gap_leakage_ml_min / res_tight.gap_leakage_ml_min;
        assert!(
            (ratio - 27.0).abs() < 1.0e-6,
            "3x gap must scale leakage by exactly 27x, got {ratio:.9} (tight={}, wide={})",
            res_tight.gap_leakage_ml_min,
            res_3x.gap_leakage_ml_min
        );
        assert!(
            !res_tight.chip_ingress_risk,
            "5 µm tight flange should not flag chip ingress risk"
        );
        assert!(
            res_3x.chip_ingress_risk,
            "15 µm wide gap must flag chip ingress risk"
        );
        assert!(
            res_tight.jet_velocity_m_s > 30.0 && res_tight.total_flow_l_min > 50.0,
            "40 bar KSS across 6x Ø5 mm bores must yield strong turbulent jet: {res_tight:?}"
        );
        assert!(
            res_tight.reynolds_bore > 4000.0 && res_tight.flow_regime.contains("Turbulent"),
            "Expected turbulent regime, got Re={} ({})",
            res_tight.reynolds_bore,
            res_tight.flow_regime
        );
        assert!(
            res_tight.windage_torque_nm > 0.02
                && res_tight.windage_torque_nm < 0.2
                && res_tight.windage_power_loss_w > 15.0
                && res_tight.windage_power_loss_w < 100.0,
            "Rotating Ø165 chuck at 6000 rpm must report physically scaled windage loss (~0.05 Nm / ~32 W): {res_tight:?}"
        );
        assert!(
            (res_tight.pressure_drop_bar + res_tight.outlet_pressure_bar
                - cfg_tight.supply_pressure_bar)
                .abs()
                < 1.0e-6
        );

        // Verify fluid variants
        assert_eq!(CoolantFluid::Emulsion5Pct.density_kg_m3(), 995.0);
        assert_eq!(CoolantFluid::NeatCuttingOil.density_kg_m3(), 860.0);
        assert_eq!(CoolantFluid::CompressedAir.density_kg_m3(), 1.2);
        let custom = CoolantFluid::Custom {
            name: "Synthetik-KSS".into(),
            density_kg_m3: 1020.0,
            kinematic_viscosity_m2_s: 2.0e-6,
        };
        assert!((custom.dynamic_viscosity_pa_s() - 1020.0 * 2.0e-6).abs() < 1.0e-12);

        // Geometry inference from rebuilt CAD part with 6x Ø5 mm internal flush bores
        let doc = make_test_chuck_with_kss_bores();
        let build = doc.rebuild(0.25);
        let inferred = infer_openfoam_config_from_part(&doc, Some(&build));
        assert!(
            (inferred.outer_diameter_mm - 165.0).abs() < 1.0,
            "Inferred OD should be ~165 mm, got {}",
            inferred.outer_diameter_mm
        );
        assert!(
            (inferred.body_length_mm - 100.0).abs() < 1.0,
            "Inferred length should be ~100 mm, got {}",
            inferred.body_length_mm
        );
        assert_eq!(
            inferred.flush_bore_count, 6,
            "Should detect all 6 internal KSS bores"
        );
        assert!(
            (inferred.flush_bore_dia_mm - 5.0).abs() < 0.25,
            "Inferred KSS bore dia should be ~5 mm, got {}",
            inferred.flush_bore_dia_mm
        );

        // Complete OpenFOAM case tree export + real binary STL
        let case_dir = std::env::temp_dir().join(format!(
            "hainbuch_openfoam_test_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ));
        let report =
            export_openfoam_case(&doc, &inferred, &case_dir).expect("export_openfoam_case");

        assert!(
            report.stl_triangle_count >= 100,
            "Binary STL must contain real triangulated solid, got {} tris",
            report.stl_triangle_count
        );
        assert!(Path::new(&report.stl_path).is_file());
        assert!((report.omega_rad_s - 2.0 * PI * 6000.0 / 60.0).abs() < 1.0e-6);

        let expected_files = [
            "0/U",
            "0/p",
            "0/k",
            "0/omega",
            "0/nut",
            "constant/transportProperties",
            "constant/turbulenceProperties",
            "constant/MRFProperties",
            "system/blockMeshDict",
            "system/surfaceFeatureExtractDict",
            "system/snappyHexMeshDict",
            "system/controlDict",
            "system/fvSchemes",
            "system/fvSolution",
            "Allrun",
        ];
        for rel in expected_files {
            let p = case_dir.join(rel);
            assert!(p.is_file(), "Missing expected OpenFOAM case file: {rel}");
        }

        let block_mesh = std::fs::read_to_string(case_dir.join("system/blockMeshDict")).unwrap();
        assert!(block_mesh.contains("convertToMeters 0.001;"));

        let mrf = std::fs::read_to_string(case_dir.join("constant/MRFProperties")).unwrap();
        assert!(mrf.contains("axis            (0 1 0);"));
        assert!(mrf.contains(&format!("{:.6}", report.omega_rad_s)));

        let control = std::fs::read_to_string(case_dir.join("system/controlDict")).unwrap();
        assert!(control.contains("type            forces;"));
        assert!(control.contains("type            surfaceFieldValue;"));

        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = std::fs::metadata(case_dir.join("Allrun"))
                .unwrap()
                .permissions()
                .mode();
            assert_ne!(mode & 0o111, 0, "Allrun must be executable (0o755)");
        }

        // Verify exported STL is scaled to SI meters (matching blockMeshDict convertToMeters 0.001)
        let stl_bytes = std::fs::read(&report.stl_path).unwrap();
        assert_eq!(stl_bytes.len(), 84 + report.stl_triangle_count * 50);
        let mut max_abs_m = 0.0_f32;
        for t in 0..report.stl_triangle_count {
            let base = 84 + t * 50;
            for v in 0..9 {
                let off = base + 12 + v * 4;
                let val = f32::from_le_bytes([
                    stl_bytes[off],
                    stl_bytes[off + 1],
                    stl_bytes[off + 2],
                    stl_bytes[off + 3],
                ]);
                max_abs_m = max_abs_m.max(val.abs());
            }
        }
        assert!(
            max_abs_m > 0.05 && max_abs_m < 0.25,
            "OpenFOAM STL must be scaled to SI meters (~0.10 m), got max_abs={max_abs_m}"
        );

        let p0 = std::fs::read_to_string(case_dir.join("0/p")).unwrap();
        assert!(
            p0.contains("inlet\n    {\n        type            zeroGradient;"),
            "0/p inlet must use zeroGradient when 0/U prescribes fixedValue"
        );
        assert!(
            mrf.contains("active          no;"),
            "MRFProperties must stay inactive unless rotorZone cellZone is generated"
        );

        // Cleanup temporary test directory
        let _ = std::fs::remove_dir_all(&case_dir);
    }

    #[test]
    fn thin_part_inference_identifier_sanitization_and_forces_dat_moment_parsing() {
        // Regression: thin part (1.0 < dy < 12.0 mm) must NOT panic in f64::clamp
        let mut thin = PartDocument::empty("ThinWasher_6mm");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 11.0, false);
        let sk_id = thin.push_feature(
            "Skizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        thin.push_feature(
            "Scheibe",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 6.0,
                symmetric: false,
                reverse: false,
            },
        );
        let cfg = infer_openfoam_config_from_part(&thin, None);
        assert!((cfg.body_length_mm - 6.0).abs() < 0.1);
        assert_eq!(
            cfg.flush_bore_count, 0,
            "Solid thin washer with 0 holes must NOT fabricate phantom coolant channels"
        );
        assert_eq!(
            cfg.passage_provenance,
            CoolantPassageProvenance::NoneConfirmed
        );
        assert!(cfg.flush_bore_length_mm >= 0.0 && cfg.flush_bore_length_mm <= 6.0);

        // Regression: leading '-' or digits must not break OpenFOAM dict keys
        assert_eq!(sanitize_case_identifier("-10000747"), "part_10000747");
        assert_eq!(sanitize_case_identifier("123_chuck"), "part_123_chuck");

        // Regression: infinite joint_gap_um must not flag chip_ingress_risk inconsistently
        let inf_res = compute_kss_windage_analysis(&OpenFoamConfig {
            joint_gap_um: f64::INFINITY,
            ..Default::default()
        });
        assert!(!inf_res.chip_ingress_risk);
        assert!(inf_res.gap_leakage_ml_min.is_finite());

        // Regression: forces.dat parser must extract moment M_y (not pressure force F_y!)
        let tmp =
            std::env::temp_dir().join(format!("hainbuch_of_forces_parse_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        let time_dir = tmp.join("100");
        std::fs::create_dir_all(&time_dir).unwrap();
        std::fs::write(
            time_dir.join("forces.dat"),
            "# Time (Fpx Fpy Fpz) (Fvx Fvy Fvz) (Mpx Mpy Mpz) (Mvx Mvy Mvz)\n\
             100 ((10.0 999.0 20.0) (1.0 2.0 3.0)) ((0.01 -0.04 0.02) (0.005 -0.015 0.002))\n",
        )
        .unwrap();
        let torque = parse_latest_drag_torque_y(&tmp).expect("parse forces.dat moment");
        assert!(
            (torque - 0.055).abs() < 1e-6,
            "expected |Mpy+Mvy| = 0.055 Nm (not Fpy=999 N), got {torque}"
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn openfoam_solver_log_separates_completed_from_true_convergence() {
        let targets = default_openfoam_residual_targets();

        // 1. Reached 'End' at endTime=400 with high residuals -> completed=true, converged=false, NotConverged!
        let unconverged_log = "\
Time = 400
smoothSolver:  Solving for Ux, Initial residual = 0.012, Final residual = 0.001, No Iterations 3
smoothSolver:  Solving for Uy, Initial residual = 0.008, Final residual = 0.0005, No Iterations 3
GAMG:  Solving for p, Initial residual = 0.045, Final residual = 0.002, No Iterations 8
ExecutionTime = 12.5 s  ClockTime = 13 s

End
";
        let r_unconv = parse_openfoam_solver_log(unconverged_log, 0, &targets);
        assert!(r_unconv.completed, "process finished cleanly at End");
        assert!(
            !r_unconv.converged,
            "End alone with high residuals MUST NOT report converged=true"
        );
        assert_eq!(r_unconv.status, OpenFoamConvergenceStatus::NotConverged);
        assert_eq!(r_unconv.iterations, 400);
        assert!((r_unconv.final_residuals["p"] - 0.045).abs() < 1e-9);
        assert!(r_unconv.termination_reason.contains("NOT converged"));

        // 2. Explicit SIMPLE convergence banner WITH verified mass continuity -> Converged
        let converged_log = "\
Time = 187
smoothSolver:  Solving for Ux, Initial residual = 4.2e-05, Final residual = 3.1e-06, No Iterations 2
GAMG:  Solving for p, Initial residual = 8.5e-05, Final residual = 4.1e-06, No Iterations 5
time step continuity errors : sum local = 1.4e-07, global = -1.2e-09, cumulative = 2.8e-05

SIMPLE solution converged in 187 iterations

End
";
        let r_conv = parse_openfoam_solver_log(converged_log, 0, &targets);
        assert!(r_conv.completed);
        assert!(r_conv.converged);
        assert_eq!(r_conv.conservation_status, ConservationStatus::Verified);
        assert_eq!(r_conv.status, OpenFoamConvergenceStatus::Converged);
        assert_eq!(r_conv.iterations, 187);

        // 2b. Missing continuity diagnostics MUST NEVER pass as Converged (strict NotVerified!)
        let missing_continuity_log = "\
Time = 187
smoothSolver:  Solving for Ux, Initial residual = 4.2e-05, Final residual = 3.1e-06, No Iterations 2
GAMG:  Solving for p, Initial residual = 8.5e-05, Final residual = 4.1e-06, No Iterations 5

SIMPLE solution converged in 187 iterations

End
";
        let r_missing_mass = parse_openfoam_solver_log(missing_continuity_log, 0, &targets);
        assert!(r_missing_mass.completed);
        assert!(!r_missing_mass.converged);
        assert!(!r_missing_mass.continuity_ok);
        assert_eq!(
            r_missing_mass.conservation_status,
            ConservationStatus::Missing
        );
        assert_eq!(
            r_missing_mass.status,
            OpenFoamConvergenceStatus::NotVerified
        );

        // 3. Reached End with ALL configured residualControl fields + continuity below targets -> Converged
        let residual_ok_log = "\
Time = 250
smoothSolver:  Solving for Ux, Initial residual = 2.0e-05, Final residual = 1.0e-06, No Iterations 2
smoothSolver:  Solving for Uy, Initial residual = 3.0e-05, Final residual = 1.0e-06, No Iterations 2
smoothSolver:  Solving for Uz, Initial residual = 1.5e-05, Final residual = 1.0e-06, No Iterations 2
GAMG:  Solving for p, Initial residual = 5.0e-05, Final residual = 2.0e-06, No Iterations 4
smoothSolver:  Solving for k, Initial residual = 4.0e-05, Final residual = 2.0e-06, No Iterations 2
smoothSolver:  Solving for omega, Initial residual = 6.0e-05, Final residual = 3.0e-06, No Iterations 2
time step continuity errors : sum local = 8.0e-07, global = 1.0e-08, cumulative = 4.5e-05
End
";
        let r_res_ok = parse_openfoam_solver_log(residual_ok_log, 0, &targets);
        assert!(r_res_ok.completed && r_res_ok.converged);
        assert_eq!(r_res_ok.conservation_status, ConservationStatus::Verified);
        assert_eq!(r_res_ok.status, OpenFoamConvergenceStatus::Converged);

        // 3b. Missing configured residualControl fields (e.g. Uz, k, omega absent) MUST NOT pass as converged!
        let missing_fields_log = "\
Time = 250
smoothSolver:  Solving for Ux, Initial residual = 2.0e-05, Final residual = 1.0e-06, No Iterations 2
smoothSolver:  Solving for Uy, Initial residual = 3.0e-05, Final residual = 1.0e-06, No Iterations 2
GAMG:  Solving for p, Initial residual = 5.0e-05, Final residual = 2.0e-06, No Iterations 4
End
";
        let r_missing = parse_openfoam_solver_log(missing_fields_log, 0, &targets);
        assert!(r_missing.completed && !r_missing.converged);
        assert_eq!(r_missing.status, OpenFoamConvergenceStatus::NotConverged);
        assert!(
            r_missing.termination_reason.contains("Uz")
                && r_missing.termination_reason.contains("k")
                && r_missing.termination_reason.contains("omega"),
            "Missing fields must be explicitly named in termination_reason: {}",
            r_missing.termination_reason
        );

        // 4. Bare 'End' without any solver iterations/residuals -> completed=true, converged=false (NotConverged)
        let bare_end = "End\n";
        let r_bare = parse_openfoam_solver_log(bare_end, 0, &targets);
        assert!(r_bare.completed && !r_bare.converged);
        assert_eq!(r_bare.status, OpenFoamConvergenceStatus::NotConverged);

        // 5. Non-zero exit code -> Failed
        let r_fail =
            parse_openfoam_solver_log("FOAM FATAL ERROR: floating point exception\n", 1, &targets);
        assert!(!r_fail.completed && !r_fail.converged);
        assert_eq!(r_fail.status, OpenFoamConvergenceStatus::Failed);

        // 6. Exploding cumulative mass continuity error MUST block Converged even with SIMPLE banner!
        let bad_continuity_log = "\
Time = 120
smoothSolver:  Solving for Ux, Initial residual = 2.0e-05, Final residual = 1.0e-06, No Iterations 2
GAMG:  Solving for p, Initial residual = 5.0e-05, Final residual = 2.0e-06, No Iterations 4
time step continuity errors : sum local = 0.08, global = 0.02, cumulative = 1.45e+01
SIMPLE solution converged in 120 iterations
End
";
        let r_bad_mass = parse_openfoam_solver_log(bad_continuity_log, 0, &targets);
        assert!(r_bad_mass.completed);
        assert!(!r_bad_mass.converged);
        assert!(!r_bad_mass.continuity_ok);
        assert_eq!(r_bad_mass.conservation_status, ConservationStatus::Violated);
        assert_eq!(r_bad_mass.status, OpenFoamConvergenceStatus::NotConverged);
        assert!((r_bad_mass.final_continuity_error.unwrap() - 14.5).abs() < 1e-6);
        assert!(r_bad_mass.termination_reason.contains("Mass conservation"));

        // 6b. Cancelling cumulative error with high LOCAL continuity error MUST ALSO be caught!
        let local_bad_log = "\
Time = 135
time step continuity errors : sum local = 0.05, global = 0.0, cumulative = 1.0e-06
SIMPLE solution converged in 135 iterations
End
";
        let r_local_bad = parse_openfoam_solver_log(local_bad_log, 0, &targets);
        assert!(!r_local_bad.converged && !r_local_bad.continuity_ok);
        assert_eq!(
            r_local_bad.conservation_status,
            ConservationStatus::Violated
        );

        // 7. Bounded local + cumulative continuity error passes cleanly
        let good_continuity_log = "\
Time = 140
time step continuity errors : sum local = 1.2e-07, global = -2.0e-09, cumulative = 3.4e-05
SIMPLE solution converged in 140 iterations
End
";
        let r_good_mass = parse_openfoam_solver_log(good_continuity_log, 0, &targets);
        assert!(r_good_mass.converged && r_good_mass.continuity_ok);
        assert_eq!(
            r_good_mass.conservation_status,
            ConservationStatus::Verified
        );
        assert!((r_good_mass.final_continuity_error.unwrap() - 3.4e-5).abs() < 1e-9);

        // 8. Non-orthogonal corrector 2nd `p` solve MUST NOT overwrite unconverged outer SIMPLE `p` residual
        let non_orth_log = "\
Time = 150
smoothSolver:  Solving for Ux, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
smoothSolver:  Solving for Uy, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
smoothSolver:  Solving for Uz, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
GAMG:  Solving for p, Initial residual = 0.05, Final residual = 1.0e-04, No Iterations 12
GAMG:  Solving for p, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
smoothSolver:  Solving for k, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
smoothSolver:  Solving for omega, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
time step continuity errors : sum local = 1.0e-07, global = 0.0, cumulative = 1.0e-05
End
";
        let r_non_orth = parse_openfoam_solver_log(non_orth_log, 0, &targets);
        assert!(
            !r_non_orth.converged,
            "2nd non-orthogonal corrector p residual must NOT mask unconverged outer p=0.05"
        );
        assert!((r_non_orth.final_residuals["p"] - 0.05).abs() < 1e-9);

        // 9. NaN residual MUST poison earlier finite residual and prevent false convergence
        let nan_res_log = "\
Time = 10
GAMG:  Solving for p, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
Time = 11
GAMG:  Solving for p, Initial residual = nan, Final residual = nan, No Iterations 1
time step continuity errors : sum local = 1.0e-07, global = 0.0, cumulative = 1.0e-05
SIMPLE solution converged in 11 iterations
End
";
        let r_nan_res = parse_openfoam_solver_log(nan_res_log, 0, &targets);
        assert!(!r_nan_res.converged, "NaN residual MUST block convergence");

        // 10. Partial continuity log missing `sum local` MUST report ConservationStatus::Missing
        let partial_cont_log = "\
Time = 100
time step continuity errors : cumulative = 1.0e-06
SIMPLE solution converged in 100 iterations
End
";
        let r_partial_cont = parse_openfoam_solver_log(partial_cont_log, 0, &targets);
        assert_eq!(
            r_partial_cont.conservation_status,
            ConservationStatus::Missing
        );
        assert!(!r_partial_cont.converged);

        // 11. Shared Allrun log: blockMesh emits `End`, then simpleFoam starts `Time = 1` and aborts without `End`!
        let allrun_aborted_log = "\
Writing polyMesh
End
Time = 1.0
Solving for Ux, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for Uy, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for Uz, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for p, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for k, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for omega, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
time step continuity errors : sum local = 1.0e-08, global = 1.0e-09, cumulative = 1.0e-08
";
        let r_allrun_abort = parse_openfoam_solver_log(allrun_aborted_log, 0, &targets);
        assert!(
            !r_allrun_abort.completed && !r_allrun_abort.converged,
            "Prior blockMesh End before Time = 1.0 must NOT count as solver completion (completed={}, converged={}, status={:?})",
            r_allrun_abort.completed,
            r_allrun_abort.converged,
            r_allrun_abort.status
        );
        assert_eq!(r_allrun_abort.iterations, 1);

        // 12. Valid Initial residual but NaN Final residual MUST poison convergence
        let nan_final_log = "\
Time = 10
Solving for Ux, Initial residual = 1e-6, Final residual = NaN, No Iterations 1
Solving for Uy, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for Uz, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for p, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for k, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for omega, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
time step continuity errors : sum local = 1.0e-08, global = 1.0e-09, cumulative = 1.0e-08
SIMPLE solution converged in 10 iterations
End
";
        let r_nan_final = parse_openfoam_solver_log(nan_final_log, 0, &targets);
        assert!(
            !r_nan_final.converged,
            "NaN Final residual MUST block convergence even with valid Initial residual"
        );
    }

    #[test]
    fn strict_cfd_validation_rejects_invalid_inputs_instead_of_silent_defaults() {
        let bad_dia = OpenFoamConfig {
            flush_bore_count: 6,
            flush_bore_dia_mm: 0.0,
            ..OpenFoamConfig::default()
        };
        assert!(
            compute_kss_windage_analysis_strict(&bad_dia).is_err(),
            "Zero bore diameter must be rejected in strict mode (no silent 5 mm fallback)"
        );
        let preview = compute_kss_windage_analysis(&bad_dia);
        assert!(preview.used_fallback_defaults);
        assert!(preview
            .input_warnings
            .iter()
            .any(|w| w.contains("flush_bore_dia_mm")));

        let bad_nan = OpenFoamConfig {
            supply_pressure_bar: f64::NAN,
            spindle_rpm: -100.0,
            ..OpenFoamConfig::default()
        };
        let err = validate_openfoam_config(&bad_nan).unwrap_err();
        assert!(err.contains("supply_pressure_bar") && err.contains("spindle_rpm"));

        let good = compute_kss_windage_analysis_strict(&OpenFoamConfig::default())
            .expect("valid default config");
        assert!(!good.used_fallback_defaults);
        assert!(good.input_warnings.is_empty());
        assert!(good.conservation_passed);
        assert!(
            good.energy_balance_error_rel < 1e-9,
            "Analytical hydraulic balance must close tightly, got {:.3e}",
            good.energy_balance_error_rel
        );
    }
}
