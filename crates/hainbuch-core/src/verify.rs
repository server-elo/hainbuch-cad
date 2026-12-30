//! Deterministic Engineering Verification & Design Planning Engine for Hainbuch CAD.
//!
//! Provides an independent, non-AI verification layer (`verify_part_engineering`) that rebuilds
//! a [`PartDocument`] from scratch and audits its B-Rep validity, mass properties, dimensional
//! envelope, DFM manufacturability, STEP round-trip fidelity, ISO 286 fits, and optional
//! static/thermal/buckling FEM performance against an explicit [`EngineeringSpec`].
//!
//! Also provides a deterministic engineering planner (`plan_engineering_design`) that validates
//! mechanical design requirements, flags missing or conflicting specifications, computes DIN/ISO
//! defaults, and emits a ready-to-execute [`EngineeringSpec`] for closed-loop AI verification.

use crate::cache::part_content_key;
use crate::fem::{
    run_buckling_analysis_for_document, run_fem_analysis_for_document,
    run_thermal_analysis_for_document, BoundarySide, BucklingFemConfig, FemConfig, FemStatus,
    ThermalFemConfig,
};
use crate::iso286::{evaluate_fit_pair, FitType};
use crate::{FeatureKind, MaterialKind, PartDocument};
use hainbuch_kernel::BrepSolid;
use serde::{Deserialize, Serialize};
use std::sync::atomic::{AtomicU64, Ordering};

static VERIFY_TMP_COUNTER: AtomicU64 = AtomicU64::new(1);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum CheckStatus {
    Pass,
    Warn,
    NotVerified,
    Fail,
}

/// Authoritative typed overall engineering verdict combining deterministic verification checks,
/// optional coupled multi-physics envelope criteria, and optional Evidence Graph / Release Policy
/// gates (`industrial_release`, `safety_critical_production`, etc.).
///
/// Strict fail-closed precedence:
/// 1. `Fail`: at least one check or coupled-envelope criterion explicitly failed.
/// 2. `NotVerified`: no hard failure, but at least one check is `CheckStatus::NotVerified`
///    (indeterminate ISO 14253-1 guard band, unresolved/stale PMI datum or target, or missing PMI
///    when explicitly required).
/// 3. `ReleaseBlocked`: core checks did not fail or remain unverified, but an active Evidence
///    Graph or Validation Policy denied release (`release_allowed == false`).
/// 4. `Pass`: zero failures, zero `NotVerified` checks, and all active evidence/policy gates pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum OverallEngineeringVerdict {
    Pass,
    Fail,
    #[default]
    NotVerified,
    ReleaseBlocked,
}

impl OverallEngineeringVerdict {
    /// Returns `true` ONLY for `OverallEngineeringVerdict::Pass` (strict fail-closed).
    pub const fn is_pass(self) -> bool {
        matches!(self, Self::Pass)
    }

    /// Returns `true` whenever release/export/save artifacts MUST be blocked (`!self.is_pass()`).
    pub const fn blocks_release(self) -> bool {
        !self.is_pass()
    }

    /// Canonical `SCREAMING_SNAKE_CASE` wire label matching serde serialization.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Pass => "PASS",
            Self::Fail => "FAIL",
            Self::NotVerified => "NOT_VERIFIED",
            Self::ReleaseBlocked => "RELEASE_BLOCKED",
        }
    }

    /// Parses a wire string (`PASS`, `FAIL`, `NOT_VERIFIED`, `RELEASE_BLOCKED`, case-insensitive).
    pub fn from_wire_str(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_uppercase().as_str() {
            "PASS" => Some(Self::Pass),
            "FAIL" => Some(Self::Fail),
            "NOT_VERIFIED" => Some(Self::NotVerified),
            "RELEASE_BLOCKED" => Some(Self::ReleaseBlocked),
            _ => None,
        }
    }

    /// Derives the authoritative [`OverallEngineeringVerdict`] strictly from core check verdict,
    /// optional coupled-envelope pass flag, optional Evidence Graph `release_allowed`, and
    /// optional Release Policy `release_allowed`.
    pub fn evaluate(
        core_verdict: CheckStatus,
        coupled_envelope_passed: Option<bool>,
        evidence_release_allowed: Option<bool>,
        policy_release_allowed: Option<bool>,
    ) -> Self {
        if core_verdict == CheckStatus::Fail || coupled_envelope_passed == Some(false) {
            Self::Fail
        } else if core_verdict == CheckStatus::NotVerified {
            Self::NotVerified
        } else if evidence_release_allowed == Some(false) || policy_release_allowed == Some(false) {
            Self::ReleaseBlocked
        } else {
            Self::Pass
        }
    }
}

/// Authoritative shared DFM manufacturability verdict strictly decoupled from the purely
/// advisory score/grade (`score_is_advisory_only == true`).
///
/// Even when `advisory_score` is high (e.g., `85` / grade `"B"`), ANY blocking defect (such as a
/// 3D local minimum wall-thickness violation `t_min < min_wall_mm`) forces
/// `overall_verdict = OverallEngineeringVerdict::Fail`, `blocking_failed = true`, and `passed = false`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DfmVerdictSummary {
    /// Authoritative fail-closed engineering verdict (`PASS` | `FAIL` | `NOT_VERIFIED`).
    pub overall_verdict: OverallEngineeringVerdict,
    /// Convenience mirror of `overall_verdict == OverallEngineeringVerdict::Pass`.
    pub passed: bool,
    /// `true` iff at least one blocking DFM rule failed (independent of advisory score/grade).
    pub blocking_failed: bool,
    /// Explicit list of blocking DFM failure reasons (empty iff `!blocking_failed`).
    #[serde(default)]
    pub blocking_reasons: Vec<String>,
    /// Explicit list of indeterminate/unverified DFM reasons (e.g. `WallThicknessStatus::NotVerified`).
    #[serde(default)]
    pub not_verified_reasons: Vec<String>,
    /// Count of non-blocking informational/advisory DFM warnings.
    #[serde(default)]
    pub advisory_warning_count: usize,
    /// Purely advisory manufacturability score in `0..=100` (NEVER overrides `overall_verdict`!).
    pub advisory_score: u32,
    /// Purely advisory letter grade (`"A"` | `"B"` | `"C"` | `"D"`; NEVER overrides `overall_verdict`!).
    pub advisory_grade: String,
    /// Always `true` — explicit contract flag stating that score/grade are advisory only.
    pub score_is_advisory_only: bool,
    /// Human-readable summary separating blocking engineering verdict from advisory score/grade.
    pub summary: String,
}

impl DfmVerdictSummary {
    /// Maps a clamped `0..=100` advisory DFM score to its purely advisory letter grade.
    pub const fn advisory_grade_for_score(score: u32) -> &'static str {
        match score {
            90..=100 => "A",
            75..=89 => "B",
            60..=74 => "C",
            _ => "D",
        }
    }

    /// Evaluates the authoritative fail-closed DFM verdict strictly from blocking & unverified
    /// reasons, completely decoupled from the advisory score/grade.
    pub fn evaluate(
        raw_score: i32,
        blocking_reasons: Vec<String>,
        not_verified_reasons: Vec<String>,
        advisory_warning_count: usize,
    ) -> Self {
        let advisory_score = raw_score.clamp(0, 100) as u32;
        let advisory_grade = Self::advisory_grade_for_score(advisory_score).to_string();
        let blocking_failed = !blocking_reasons.is_empty();
        let overall_verdict = if blocking_failed {
            OverallEngineeringVerdict::Fail
        } else if !not_verified_reasons.is_empty() {
            OverallEngineeringVerdict::NotVerified
        } else {
            OverallEngineeringVerdict::Pass
        };
        let passed = overall_verdict.is_pass();
        let summary = match overall_verdict {
            OverallEngineeringVerdict::Fail => format!(
                "FAIL [BLOCKING: {} issue(s); advisory score {advisory_score}/100 ({advisory_grade}) is non-gating]: {}",
                blocking_reasons.len(),
                blocking_reasons.join(" | ")
            ),
            OverallEngineeringVerdict::NotVerified => format!(
                "NOT_VERIFIED [{} unverified item(s); advisory score {advisory_score}/100 ({advisory_grade}) is non-gating]: {}",
                not_verified_reasons.len(),
                not_verified_reasons.join(" | ")
            ),
            OverallEngineeringVerdict::Pass => format!(
                "PASS [0 blocking issues, {advisory_warning_count} advisory warning(s); advisory score {advisory_score}/100 ({advisory_grade})]"
            ),
            OverallEngineeringVerdict::ReleaseBlocked => format!(
                "RELEASE_BLOCKED [advisory score {advisory_score}/100 ({advisory_grade}) is non-gating]"
            ),
        };
        Self {
            overall_verdict,
            passed,
            blocking_failed,
            blocking_reasons,
            not_verified_reasons,
            advisory_warning_count,
            advisory_score,
            advisory_grade,
            score_is_advisory_only: true,
            summary,
        }
    }

    /// Evaluates the shared DFM verdict integrating an optional 3D [`crate::wall_thickness::WallThicknessReport`].
    ///
    /// - `WallThicknessStatus::Fail` ALWAYS adds a blocking failure reason -> `overall_verdict = Fail`,
    ///   `blocking_failed = true`, `passed = false` regardless of advisory score/grade!
    /// - `WallThicknessStatus::NotVerified` ALWAYS adds a `not_verified_reason` -> `NotVerified` (unless
    ///   a hard blocking failure already sets `Fail`).
    pub fn evaluate_with_wall_thickness(
        raw_score: i32,
        wall_thickness: Option<&crate::wall_thickness::WallThicknessReport>,
        mut extra_blocking_reasons: Vec<String>,
        mut extra_not_verified_reasons: Vec<String>,
        advisory_warning_count: usize,
    ) -> Self {
        if let Some(wt) = wall_thickness {
            match wt.status {
                crate::wall_thickness::WallThicknessStatus::Fail => {
                    extra_blocking_reasons.push(format!(
                        "Minimum 3D wall thickness violation: t_min={:.5} mm < required {:.2} mm across {} thin region(s) ({:.1}% area).",
                        wt.min_thickness_mm,
                        wt.min_allowed_mm,
                        wt.thin_region_count,
                        wt.thin_area_pct
                    ));
                }
                crate::wall_thickness::WallThicknessStatus::NotVerified => {
                    extra_not_verified_reasons.push(format!(
                        "3D wall-thickness audit NOT_VERIFIED: {}",
                        wt.summary_de
                    ));
                }
                crate::wall_thickness::WallThicknessStatus::Pass => {}
            }
        }
        Self::evaluate(
            raw_score,
            extra_blocking_reasons,
            extra_not_verified_reasons,
            advisory_warning_count,
        )
    }
}

/// Controls how [`EngineeringVerificationReport::apply_drawing_only_gdt_gate`] treats unverified
/// `DrawingOnly` GD&T annotations that exist on a 2D manufacturing drawing without being backed
/// by persistent 3D Model-PMI (`doc.pmi_gdt`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PmiVerificationScope {
    /// Default fail-closed manufacturing scope: ANY unverified `DrawingOnly` GD&T callout demotes
    /// `Pass` -> `CheckStatus::NotVerified` / `OverallEngineeringVerdict::NotVerified` (`overall_passed = false`)
    /// and blocks drawing release (`drawing_release_allowed = false`).
    #[default]
    ModelAndDrawingAnnotations,
    /// Explicit concept-only scope: allows the Model-PMI check result to stay visible as concept-only
    /// while STILL keeping `drawing_release_allowed = false` and transparently reporting
    /// `unverified_drawing_only_gdt_count > 0`.
    ModelPmiOnlyConcept,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Iso286FitRequirement {
    pub nominal_dia_mm: f64,
    pub hole_zone: String,
    pub shaft_zone: String,
    /// Optional expected fit kind: `"clearance"`, `"transition"`, or `"interference"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_fit_kind: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FemStaticRequirement {
    #[serde(default = "default_bottom_side")]
    pub fixed_side: BoundarySide,
    #[serde(default = "default_top_side")]
    pub load_side: BoundarySide,
    pub force_n: [f64; 3],
    #[serde(default = "default_min_sf")]
    pub min_safety_factor: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_displacement_mm: Option<f64>,
    #[serde(default = "default_grid_res")]
    pub grid_resolution: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FemThermalRequirement {
    #[serde(default = "default_bottom_side")]
    pub cold_side: BoundarySide,
    #[serde(default = "default_top_side")]
    pub hot_side: BoundarySide,
    pub cold_temp_c: f64,
    pub hot_temp_c: f64,
    #[serde(default = "default_steel_k")]
    pub conductivity_w_mk: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_allowed_heat_flux_w_m2: Option<f64>,
    #[serde(default = "default_grid_res")]
    pub grid_resolution: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FemBucklingRequirement {
    #[serde(default = "default_bottom_side")]
    pub fixed_side: BoundarySide,
    #[serde(default = "default_top_side")]
    pub load_side: BoundarySide,
    pub force_n: [f64; 3],
    #[serde(default = "default_min_sf")]
    pub min_critical_load_factor: f64,
    #[serde(default = "default_buckling_modes")]
    pub num_modes: usize,
    #[serde(default = "default_grid_res")]
    pub grid_resolution: usize,
}

fn default_bottom_side() -> BoundarySide {
    BoundarySide::BottomY
}
fn default_top_side() -> BoundarySide {
    BoundarySide::TopY
}
fn default_min_sf() -> f64 {
    1.5
}
fn default_grid_res() -> usize {
    8
}
fn default_steel_k() -> f64 {
    42.0
}
fn default_buckling_modes() -> usize {
    2
}
fn default_true() -> bool {
    true
}
fn default_vol_tol_pct() -> f64 {
    1.0
}
fn default_bbox_tol_mm() -> f64 {
    0.5
}
fn default_step_vol_tol_pct() -> f64 {
    0.5
}
fn default_min_wall_mm() -> f64 {
    1.0
}
fn default_mesh_vol_tol_pct() -> f64 {
    1.0
}

/// Deterministic engineering acceptance criteria checked against a [`PartDocument`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EngineeringSpec {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_volume_mm3: Option<f64>,
    #[serde(default = "default_vol_tol_pct")]
    pub volume_tolerance_pct: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_volume_mm3: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_volume_mm3: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_mass_kg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_mass_kg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_bbox_size_mm: Option<[f64; 3]>,
    #[serde(default = "default_bbox_tol_mm")]
    pub bbox_tolerance_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_faces: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_faces: Option<usize>,
    #[serde(default = "default_true")]
    pub require_valid_brep: bool,
    #[serde(default = "default_true")]
    pub require_zero_rebuild_errors: bool,
    #[serde(default = "default_true")]
    pub require_zero_slivers: bool,
    #[serde(default = "default_min_wall_mm")]
    pub min_wall_thickness_mm: f64,
    #[serde(default)]
    pub verify_step_roundtrip: bool,
    #[serde(default = "default_step_vol_tol_pct")]
    pub step_volume_tolerance_pct: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub iso286_fit: Option<Iso286FitRequirement>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fem_static: Option<FemStaticRequirement>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fem_thermal: Option<FemThermalRequirement>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fem_buckling: Option<FemBucklingRequirement>,
    #[serde(default = "default_true")]
    pub require_watertight_mesh: bool,
    #[serde(default = "default_mesh_vol_tol_pct")]
    pub max_mesh_volume_error_pct: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub balancing_rpm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_balancing_grade: Option<crate::metrology::Iso1940Grade>,
    #[serde(default = "default_true")]
    pub verify_pmi_gdt: bool,
    /// When `true`, an empty `doc.pmi_gdt` (0 authored/verifiable PMI GD&T callouts) MUST emit
    /// an explicit `CheckStatus::NotVerified` check and block `OverallEngineeringVerdict::Pass`.
    /// Defaults to `false` so non-PMI geometry/FEM specs built from `EngineeringSpec::default()`
    /// remain valid on unannotated parts while `gdt_metrology.overall_passed` still strictly
    /// reports `false` (`NotVerified`) for 0 GD&T checks.
    #[serde(default)]
    pub require_pmi_gdt_present: bool,
    /// When `true` (strict / industrial release mode), any PMI GD&T check whose target face or
    /// referenced datum relied on an unproven legacy heuristic (`LegacyNoteHeuristic` /
    /// `LegacyPrimaryDatumFallback`) MUST be reported as `CheckStatus::NotVerified` rather than
    /// `CheckStatus::Pass`, blocking `OverallEngineeringVerdict::Pass`.
    /// Defaults to `false` for backward compatibility with legacy unbound `.hcad` fixtures while
    /// still transparently marking heuristic matches on `gdt_metrology` and blocking non-concept
    /// release gates in [`EngineeringVerificationReport::apply_evidence_gates`].
    #[serde(default)]
    pub require_authoritative_gdt_bindings: bool,
}

impl Default for EngineeringSpec {
    fn default() -> Self {
        Self {
            target_volume_mm3: None,
            volume_tolerance_pct: default_vol_tol_pct(),
            min_volume_mm3: None,
            max_volume_mm3: None,
            min_mass_kg: None,
            max_mass_kg: None,
            expected_bbox_size_mm: None,
            bbox_tolerance_mm: default_bbox_tol_mm(),
            min_faces: None,
            max_faces: None,
            require_valid_brep: true,
            require_zero_rebuild_errors: true,
            require_zero_slivers: true,
            min_wall_thickness_mm: default_min_wall_mm(),
            verify_step_roundtrip: false,
            step_volume_tolerance_pct: default_step_vol_tol_pct(),
            iso286_fit: None,
            fem_static: None,
            fem_thermal: None,
            fem_buckling: None,
            require_watertight_mesh: true,
            max_mesh_volume_error_pct: default_mesh_vol_tol_pct(),
            balancing_rpm: None,
            target_balancing_grade: None,
            verify_pmi_gdt: true,
            require_pmi_gdt_present: false,
            require_authoritative_gdt_bindings: false,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VerificationCheckResult {
    pub category: String,
    pub name: String,
    pub status: CheckStatus,
    pub actual: String,
    pub expected: String,
    pub margin: String,
    pub detail: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EngineeringVerificationReport {
    pub part_name: String,
    pub verdict: CheckStatus,
    /// Authoritative typed overall verdict (`PASS` | `FAIL` | `NOT_VERIFIED` | `RELEASE_BLOCKED`).
    /// Legacy JSON payloads missing this field fail closed to `NotVerified`.
    #[serde(default)]
    pub overall_verdict: OverallEngineeringVerdict,
    /// Convenience boolean mirror of `overall_verdict == OverallEngineeringVerdict::Pass`.
    #[serde(default)]
    pub overall_passed: bool,
    pub passed_count: usize,
    pub warn_count: usize,
    #[serde(default)]
    pub not_verified_count: usize,
    pub failed_count: usize,
    pub model_fingerprint_sha256: String,
    /// Full deterministic engineering certificate SHA-256 binding geometry fingerprint,
    /// solver version (`CARGO_PKG_VERSION`), canonical `EngineeringSpec`, verdict, and every check.
    #[serde(default)]
    pub verification_certificate_sha256: String,
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub mass_kg: f64,
    pub bbox_size_mm: [f64; 3],
    pub face_count: usize,
    pub edge_count: usize,
    pub checks: Vec<VerificationCheckResult>,
    pub remediation_hints: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_quality: Option<hainbuch_kernel::MeshQualityReport>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia_kg_mm2: Option<hainbuch_kernel::MassInertiaKgMm2>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub balancing_report: Option<crate::metrology::BalancingReport>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gdt_metrology: Option<crate::metrology::BrepMetrologyReport>,
    /// Active PMI verification scope (`model_and_drawing_annotations` by default).
    #[serde(default)]
    pub pmi_verification_scope: PmiVerificationScope,
    /// Number of drawing-only GD&T callouts present on manufacturing drawings (outside `doc.pmi_gdt`).
    #[serde(default)]
    pub drawing_only_gdt_count: usize,
    /// Number of `DrawingOnly` GD&T callouts that remain unverified against the 3D B-Rep model.
    #[serde(default)]
    pub unverified_drawing_only_gdt_count: usize,
    /// Total manufacturing-facing GD&T callouts (`annotated_model_pmi_count + drawing_only_gdt_count`).
    #[serde(default)]
    pub total_manufacturing_gdt_count: usize,
    /// Explicit drawing/manufacturing release gate (`false` whenever `overall_verdict != Pass` OR
    /// `unverified_drawing_only_gdt_count > 0`!).
    #[serde(default)]
    pub drawing_release_allowed: bool,
    /// Authoritative provenance status of `doc.material` at verification time.
    #[serde(default)]
    pub material_status: crate::MaterialAssignmentStatus,
    /// Verified solid mass in kg (`None` when `material_status == UnassignedUnknown` — NEVER fake Steel!).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub verified_mass_kg: Option<f64>,
    /// Live external linked-CAD source provenance audit (`Some` when document has active linked CAD features).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linked_source_audit: Option<crate::LinkedCadSourceAuditReport>,
}

impl EngineeringVerificationReport {
    /// Evaluates the combined [`OverallEngineeringVerdict`] with optional coupled-envelope,
    /// Evidence Graph, and Validation Policy release gate outcomes.
    pub fn evaluate_overall_verdict(
        &self,
        coupled_envelope_passed: Option<bool>,
        evidence_release_allowed: Option<bool>,
        policy_release_allowed: Option<bool>,
    ) -> OverallEngineeringVerdict {
        OverallEngineeringVerdict::evaluate(
            self.verdict,
            coupled_envelope_passed,
            evidence_release_allowed,
            policy_release_allowed,
        )
    }

    /// Updates `self.overall_verdict` and `self.overall_passed` from external release gates
    /// (`industrial_release` with `release_allowed == false` => `ReleaseBlocked` & `overall_passed = false`).
    pub fn apply_release_gates(
        &mut self,
        coupled_envelope_passed: Option<bool>,
        evidence_release_allowed: Option<bool>,
        policy_release_allowed: Option<bool>,
    ) -> OverallEngineeringVerdict {
        let ov = self.evaluate_overall_verdict(
            coupled_envelope_passed,
            evidence_release_allowed,
            policy_release_allowed,
        );
        self.overall_verdict = ov;
        self.overall_passed = ov.is_pass();
        self.drawing_release_allowed =
            self.overall_passed && self.unverified_drawing_only_gdt_count == 0;
        ov
    }

    /// Applies typed [`crate::evidence::EngineeringEvidenceGraph`] and
    /// [`crate::evidence::ReleaseDecision`] gates directly onto `self.overall_verdict` and `self.overall_passed`.
    ///
    /// For any release-grade policy (`policy_name != "concept_design"`, e.g. `industrial_release`),
    /// unproven legacy-heuristic GD&T bindings (`LegacyNoteHeuristic` / `LegacyPrimaryDatumFallback`)
    /// are transparently flagged in `remediation_hints` and can NEVER achieve
    /// [`OverallEngineeringVerdict::Pass`] (demoted fail-closed to [`OverallEngineeringVerdict::NotVerified`]).
    pub fn apply_evidence_gates(
        &mut self,
        coupled_envelope_passed: Option<bool>,
        evidence_graph: Option<&crate::evidence::EngineeringEvidenceGraph>,
        release_decision: Option<&crate::evidence::ReleaseDecision>,
    ) -> OverallEngineeringVerdict {
        let mut ov = self.apply_release_gates(
            coupled_envelope_passed,
            evidence_graph.map(|g| g.release_allowed),
            release_decision.map(|d| d.release_allowed),
        );
        let release_policy_name = release_decision
            .map(|d| d.policy_report.policy_name.as_str())
            .filter(|name| *name != "concept_design");
        if let Some(policy_name) = release_policy_name {
            if let Some(gdt) = self.gdt_metrology.as_ref() {
                if gdt.has_legacy_heuristic_gdt() {
                    let hint = format!(
                        "GD&T NOT_VERIFIED für Industriefreigabe ({policy_name}): {} von {} GD&T-Prüfungen nutzen ungebundene Legacy-Heuristiken (kein belegter Ziel-/Bezugsflächen-Nachweis — TNP-/Signatur-/FaceID-Bindung erforderlich)",
                        gdt.legacy_heuristic_gdt_count, gdt.evaluated_gdt_count
                    );
                    if !self.remediation_hints.iter().any(|h| h == &hint) {
                        self.remediation_hints.push(hint);
                    }
                    if ov == OverallEngineeringVerdict::Pass {
                        ov = OverallEngineeringVerdict::NotVerified;
                        self.overall_verdict = ov;
                        self.overall_passed = false;
                    }
                }
            }
        }
        self.drawing_release_allowed =
            self.overall_passed && self.unverified_drawing_only_gdt_count == 0;
        ov
    }

    /// Reconciles persistent 3D Model-PMI GD&T counts (`doc.pmi_gdt`) against separate
    /// `DrawingOnly` GD&T annotations without mutating or merging `doc.pmi_gdt`.
    ///
    /// - Always records exact Soll/Ist separation (`drawing_only_gdt_count`,
    ///   `unverified_drawing_only_gdt_count`, `total_manufacturing_gdt_count`).
    /// - When `drawing_only_gdt_count > 0 && verify_pmi_gdt`:
    ///   * ALWAYS sets `drawing_release_allowed = false` and appends an explicit check + hint.
    ///   * Under default [`PmiVerificationScope::ModelAndDrawingAnnotations`]: fail-closed demotes
    ///     `Pass` -> `CheckStatus::NotVerified` / `OverallEngineeringVerdict::NotVerified` (`overall_passed = false`).
    ///   * Under explicit [`PmiVerificationScope::ModelPmiOnlyConcept`]: keeps the concept-only
    ///     Model-PMI verdict visible while STILL keeping `drawing_release_allowed = false` and
    ///     `unverified_drawing_only_gdt_count == drawing_only_gdt_count`.
    /// - When `drawing_only_gdt_count == 0`: sets `drawing_release_allowed = self.overall_verdict.is_pass()`
    ///   and leaves existing report status/verdict untouched.
    pub fn apply_drawing_only_gdt_gate(
        &mut self,
        drawing_only_gdt_count: usize,
        scope: PmiVerificationScope,
        verify_pmi_gdt: bool,
    ) -> OverallEngineeringVerdict {
        const DRAWING_ONLY_CHECK_NAME: &str = "ISO 1101 Drawing-Only GD&T Coverage";

        let annotated_model_pmi_count = self
            .gdt_metrology
            .as_ref()
            .map_or(0, |g| g.annotated_model_pmi_count);
        let evaluated_model_pmi_count = self
            .gdt_metrology
            .as_ref()
            .map_or(0, |g| g.evaluated_gdt_count);

        self.pmi_verification_scope = scope;
        self.drawing_only_gdt_count = drawing_only_gdt_count;
        self.unverified_drawing_only_gdt_count = drawing_only_gdt_count;
        self.total_manufacturing_gdt_count =
            annotated_model_pmi_count.saturating_add(drawing_only_gdt_count);

        // Remove any prior instance of this gate check so repeated invocations remain idempotent
        self.checks
            .retain(|c| !(c.category == "GD&T" && c.name == DRAWING_ONLY_CHECK_NAME));

        if drawing_only_gdt_count == 0 {
            self.recompute_check_counts_preserving_verdict_floor();
            self.drawing_release_allowed = self.overall_verdict.is_pass();
            return self.overall_verdict;
        }

        self.drawing_release_allowed = false;

        if verify_pmi_gdt {
            let check_status = match scope {
                PmiVerificationScope::ModelAndDrawingAnnotations => CheckStatus::NotVerified,
                PmiVerificationScope::ModelPmiOnlyConcept => CheckStatus::Warn,
            };
            let hint = match scope {
                PmiVerificationScope::ModelAndDrawingAnnotations => format!(
                    "GD&T NOT_VERIFIED (DrawingOnly): {drawing_only_gdt_count} zeichnungsgebundene(r) DrawingOnly-GD&T-Eintrag/-Eintraege sind nicht gegen den 3D-B-Rep geprueft (Model-PMI geprueft: {evaluated_model_pmi_count}/{annotated_model_pmi_count}, fertigungsrelevant gesamt: {}) — Zeichnungsfreigabe blockiert; als persistente 3D-Model-PMI mit TNP-Bindung anlegen.",
                    self.total_manufacturing_gdt_count
                ),
                PmiVerificationScope::ModelPmiOnlyConcept => format!(
                    "GD&T Konzept-Modus (ModelPmiOnlyConcept): Model-PMI geprueft ({evaluated_model_pmi_count}/{annotated_model_pmi_count}), aber {drawing_only_gdt_count} DrawingOnly-GD&T-Eintrag/-Eintraege (gesamt {}) sind ungeprueft — Zeichnungs-/Fertigungsfreigabe bleibt blockiert (drawing_release_allowed=false).",
                    self.total_manufacturing_gdt_count
                ),
            };
            if !self.remediation_hints.iter().any(|h| h == &hint) {
                self.remediation_hints.push(hint);
            }
            self.checks.push(VerificationCheckResult {
                category: "GD&T".into(),
                name: DRAWING_ONLY_CHECK_NAME.into(),
                status: check_status,
                actual: format!(
                    "Model-PMI={evaluated_model_pmi_count}/{annotated_model_pmi_count} geprueft, DrawingOnly={drawing_only_gdt_count} ungeprueft (gesamt={})",
                    self.total_manufacturing_gdt_count
                ),
                expected: format!(
                    "0 ungepruefte DrawingOnly-GD&T (alle {} fertigungsrelevanten GD&T-Eintraege 3D-B-Rep-geprueft)",
                    self.total_manufacturing_gdt_count
                ),
                margin: match scope {
                    PmiVerificationScope::ModelAndDrawingAnnotations => "NOT_VERIFIED".into(),
                    PmiVerificationScope::ModelPmiOnlyConcept => "CONCEPT_ONLY_NO_RELEASE".into(),
                },
                detail: match scope {
                    PmiVerificationScope::ModelAndDrawingAnnotations => format!(
                        "Scope=model_and_drawing_annotations: {drawing_only_gdt_count} DrawingOnly-GD&T nicht B-Rep-geprueft (doc.pmi_gdt unveraendert bei {annotated_model_pmi_count}); Zeichnungsfreigabe blockiert."
                    ),
                    PmiVerificationScope::ModelPmiOnlyConcept => format!(
                        "Scope=model_pmi_only_concept: Konzeptpruefung umfasst nur {annotated_model_pmi_count} Model-PMI; {drawing_only_gdt_count} DrawingOnly-GD&T bleiben ungeprueft (drawing_release_allowed=false)."
                    ),
                },
            });

            self.recompute_check_counts_preserving_verdict_floor();
            if scope == PmiVerificationScope::ModelAndDrawingAnnotations {
                if self.verdict != CheckStatus::Fail {
                    self.verdict = CheckStatus::NotVerified;
                }
                if self.overall_verdict == OverallEngineeringVerdict::Pass {
                    self.overall_verdict = OverallEngineeringVerdict::NotVerified;
                }
                self.overall_passed = self.overall_verdict.is_pass();
            }
        }

        self.overall_verdict
    }

    fn recompute_check_counts_preserving_verdict_floor(&mut self) {
        self.passed_count = self
            .checks
            .iter()
            .filter(|c| c.status == CheckStatus::Pass)
            .count();
        self.warn_count = self
            .checks
            .iter()
            .filter(|c| c.status == CheckStatus::Warn)
            .count();
        self.not_verified_count = self
            .checks
            .iter()
            .filter(|c| c.status == CheckStatus::NotVerified)
            .count();
        self.failed_count = self
            .checks
            .iter()
            .filter(|c| c.status == CheckStatus::Fail)
            .count();
    }
}

/// Runs an independent, deterministic engineering verification audit of `doc` against `spec`.
pub fn verify_part_engineering(
    doc: &PartDocument,
    spec: &EngineeringSpec,
    deflection_mm: f64,
) -> EngineeringVerificationReport {
    let fingerprint = part_content_key(doc, deflection_mm);
    let out = doc.rebuild(deflection_mm);
    let mut checks: Vec<VerificationCheckResult> = Vec::new();
    let mut hints: Vec<String> = Vec::new();

    // 1. Rebuild Diagnostics Check
    let err_count = out
        .diagnostics
        .iter()
        .filter(|d| d.severity == crate::Severity::Error)
        .count();
    let warn_diag_count = out
        .diagnostics
        .iter()
        .filter(|d| d.severity == crate::Severity::Warning)
        .count();
    let rebuild_status = if err_count > 0 && spec.require_zero_rebuild_errors {
        hints.push(format!(
            "Fix {err_count} parametric rebuild error(s) before release"
        ));
        CheckStatus::Fail
    } else if warn_diag_count > 0 {
        CheckStatus::Warn
    } else {
        CheckStatus::Pass
    };
    checks.push(VerificationCheckResult {
        category: "Rebuild".into(),
        name: "Parametric Feature Tree Rebuild".into(),
        status: rebuild_status,
        actual: format!("{err_count} errors, {warn_diag_count} warnings"),
        expected: if spec.require_zero_rebuild_errors {
            "0 errors".into()
        } else {
            "diagnostic-only".into()
        },
        margin: if err_count == 0 {
            "OK".into()
        } else {
            format!("-{err_count} err")
        },
        detail: if err_count == 0 {
            format!("Rebuilt {} features cleanly", doc.features.len())
        } else {
            out.diagnostics
                .iter()
                .filter(|d| d.severity == crate::Severity::Error)
                .map(|d| format!("F#{}: {}", d.feature_id, d.message))
                .collect::<Vec<_>>()
                .join("; ")
        },
    });

    let mp = out.mass_props;
    let bbox_size = [
        (mp.bbox_max[0] - mp.bbox_min[0]).abs(),
        (mp.bbox_max[1] - mp.bbox_min[1]).abs(),
        (mp.bbox_max[2] - mp.bbox_min[2]).abs(),
    ];
    let link_audit = doc.audit_linked_cad_sources(Some(&out));
    let has_verified_material =
        doc.has_verified_material() && link_audit.effective_material_verified;
    let effective_material_status = if has_verified_material {
        link_audit.effective_material_status
    } else {
        crate::MaterialAssignmentStatus::UnassignedUnknown
    };
    let verified_mass_kg = if has_verified_material {
        doc.verified_mass_kg(&out)
    } else {
        None
    };
    let mass_kg = verified_mass_kg.unwrap_or(0.0);

    if !has_verified_material {
        let (actual, detail, hint) = if link_audit.drift_detected {
            let reason = link_audit.drift_reason.clone().unwrap_or_else(|| {
                "Linked external CAD source drifted from its recorded cryptographic binding.".into()
            });
            let actual_str = match link_audit.detected_live_material {
                Some(live_mat) => format!(
                    "UnassignedUnknown (linked CAD source drift; live source declares {} — explicit re-confirmation required)",
                    live_mat.name()
                ),
                None => "UnassignedUnknown (linked CAD source drift / unverified provenance)".into(),
            };
            let hint_str = format!(
                "Linked CAD source drift detected: {reason} — explicitly re-confirm refreshed source or assign material before mass, balancing, FEM, or release verification."
            );
            (actual_str, reason, hint_str)
        } else {
            let prov = doc.material_provenance_effective();
            let detail = match prov.sidecar_rejection_reason {
                Some(ref rej) => format!("{} | sidecar_rejected: {rej}", prov.source_detail),
                None => prov.source_detail,
            };
            (
                "UnassignedUnknown (no verified material)".into(),
                detail,
                "Material is UnassignedUnknown — explicitly assign a verified engineering material before mass, balancing, FEM, or release verification."
                    .into(),
            )
        };
        hints.push(hint);
        checks.push(VerificationCheckResult {
            category: "Material".into(),
            name: "Material Provenance".into(),
            status: CheckStatus::NotVerified,
            actual,
            expected:
                "Verified native, user-assigned, ISO 10303 semantic, or sidecar-verified material (with unchanged linked CAD source)"
                    .into(),
            margin: "NOT_VERIFIED".into(),
            detail,
        });
    }

    let linked_source_audit_opt = link_audit.has_linked_sources.then_some(link_audit);

    let Some(solid) = out.solid.as_ref() else {
        checks.push(VerificationCheckResult {
            category: "B-Rep".into(),
            name: "Active 3D Solid Present".into(),
            status: CheckStatus::Fail,
            actual: "None".into(),
            expected: "Valid closed B-Rep solid".into(),
            margin: "missing".into(),
            detail: "Document produced no 3D B-Rep solid".into(),
        });
        hints.push("Add at least one solid-generating feature (ExtrudeBoss, RevolveBoss, Loft, SheetMetal, or ImportedStep)".into());
        return finalize_report(
            doc,
            spec,
            fingerprint,
            mp.volume_mm3,
            mp.surface_area_mm2,
            mass_kg,
            verified_mass_kg,
            effective_material_status,
            linked_source_audit_opt,
            bbox_size,
            0,
            0,
            checks,
            hints,
            None,
            None,
            None,
            None,
        );
    };

    // 2. B-Rep Geometry Audit
    let audit = solid.validate_geometry_report();
    let face_count = audit.face_count as usize;
    let edge_count = audit.edge_count as usize;

    let brep_ok = audit.is_valid
        && audit.solid_count >= 1
        && audit.open_shell_count == 0
        && audit.volume_mm3.is_finite()
        && audit.volume_mm3 > 1e-3;
    let brep_status = if brep_ok {
        CheckStatus::Pass
    } else if spec.require_valid_brep {
        hints.push(
            "Run DeepHeal or inspect boolean/fillet operations causing open shells or invalid B-Rep"
                .into(),
        );
        CheckStatus::Fail
    } else {
        CheckStatus::Warn
    };
    checks.push(VerificationCheckResult {
        category: "B-Rep".into(),
        name: "B-Rep Topology & Watertightness".into(),
        status: brep_status,
        actual: format!(
            "valid={}, solids={}, open_shells={}, faces={}, edges={}",
            audit.is_valid, audit.solid_count, audit.open_shell_count, face_count, edge_count
        ),
        expected: "valid=true, solids>=1, open_shells=0".into(),
        margin: if brep_ok {
            "closed manifold".into()
        } else {
            format!("{} issue(s)", audit.issues.len())
        },
        detail: if audit.issues.is_empty() {
            "OCCT BRepCheck_Analyzer passed with zero topology defects".into()
        } else {
            audit.issues.join("; ")
        },
    });

    // Sliver faces check
    let sliver_count = audit.sliver_face_ids.len();
    let sliver_status = if sliver_count == 0 {
        CheckStatus::Pass
    } else if spec.require_zero_slivers {
        hints.push(format!(
            "Remove or heal {sliver_count} sliver face(s) ({:?})",
            audit.sliver_face_ids
        ));
        CheckStatus::Fail
    } else {
        CheckStatus::Warn
    };
    checks.push(VerificationCheckResult {
        category: "B-Rep".into(),
        name: "Sliver Face Check".into(),
        status: sliver_status,
        actual: format!("{sliver_count} sliver face(s)"),
        expected: "0 sliver faces".into(),
        margin: format!("min_face_area={:.4} mm^2", audit.min_face_area_mm2),
        detail: if sliver_count == 0 {
            "No degenerate sliver faces detected".into()
        } else {
            format!("Sliver face IDs: {:?}", audit.sliver_face_ids)
        },
    });

    // 2b. Tessellated Mesh Quality Audit (Watertightness & Volume Fidelity)
    let mesh_quality = out.mesh.audit_mesh_quality(Some(mp.volume_mm3));
    let mesh_vol_err_opt = mesh_quality.brep_volume_error_pct;
    let mesh_vol_err = mesh_vol_err_opt.unwrap_or(f64::INFINITY);
    let vol_tol_lim =
        if spec.max_mesh_volume_error_pct.is_finite() && spec.max_mesh_volume_error_pct > 0.0 {
            spec.max_mesh_volume_error_pct
        } else {
            default_mesh_vol_tol_pct()
        };
    let mesh_wt_ok = mesh_quality.watertight;
    let mesh_defective = mesh_quality.grade == hainbuch_kernel::MeshQualityGrade::Defective;
    let mesh_vol_missing = mp.volume_mm3 > 1e-9 && mesh_vol_err_opt.is_none();
    let mesh_vol_ok = !mesh_vol_missing && mesh_vol_err <= vol_tol_lim;
    let mesh_status = if mesh_defective
        || (!mesh_wt_ok && spec.require_watertight_mesh)
        || !mesh_vol_ok
    {
        if mesh_defective && mesh_wt_ok {
            hints.push(format!(
                "Tessellated mesh graded Defective: {}",
                mesh_quality.issues.join("; ")
            ));
        }
        if !mesh_wt_ok {
            hints.push(format!(
                "Tessellated mesh is not watertight (boundary_edges={}, non_manifold_edges={})",
                mesh_quality.boundary_edge_count, mesh_quality.non_manifold_edge_count
            ));
        }
        if !mesh_vol_ok {
            hints.push(format!(
                "Mesh volume deviates {:.3}% from exact B-Rep (limit {:.2}%); refine tessellation deflection",
                mesh_vol_err, vol_tol_lim
            ));
        }
        CheckStatus::Fail
    } else if !mesh_wt_ok {
        CheckStatus::Warn
    } else {
        CheckStatus::Pass
    };
    checks.push(VerificationCheckResult {
        category: "Mesh".into(),
        name: "Watertight & Volume Fidelity".into(),
        status: mesh_status,
        actual: format!(
            "watertight={}, vol_err={:.3}%, tris={}, grade={:?}",
            mesh_quality.watertight, mesh_vol_err, mesh_quality.triangle_count, mesh_quality.grade
        ),
        expected: format!(
            "watertight={}, vol_err <= {:.2}%",
            spec.require_watertight_mesh, vol_tol_lim
        ),
        margin: format!("{:+.3}%", vol_tol_lim - mesh_vol_err),
        detail: if mesh_quality.issues.is_empty() {
            format!(
                "Closed manifold mesh ({} welded vertices, min_angle={:.2} deg, max_AR={:.1})",
                mesh_quality.unique_welded_vertices,
                mesh_quality.min_angle_deg,
                mesh_quality.max_aspect_ratio
            )
        } else {
            mesh_quality.issues.join("; ")
        },
    });

    // 2c. Exact Analytical Inertia Tensor & Optional ISO 1940-1 Dynamic Balancing
    let inertia_tensor = solid.inertia_tensor();
    let inertia_kg_mm2_opt = if has_verified_material {
        let ik = inertia_tensor.mass_inertia_kg_mm2(doc.material.density_g_cm3());
        ik.valid.then_some(ik)
    } else {
        None
    };
    let mut balancing_report: Option<crate::metrology::BalancingReport> = None;
    if let Some(rpm) = spec.balancing_rpm {
        if !has_verified_material {
            let target_grade = spec
                .target_balancing_grade
                .unwrap_or(crate::metrology::Iso1940Grade::G2_5);
            hints.push(format!(
                "ISO 1940-1 Rotor Balance NOT_VERIFIED ({} @ {:.0} rpm): material is UnassignedUnknown (cannot evaluate rotor mass/inertia without verified material)",
                target_grade.label(),
                rpm
            ));
            checks.push(VerificationCheckResult {
                category: "Balancing".into(),
                name: format!(
                    "ISO 1940-1 Rotor Balance ({} @ {:.0} rpm)",
                    target_grade.label(),
                    rpm
                ),
                status: CheckStatus::NotVerified,
                actual: "UNKNOWN (unassigned material)".into(),
                expected: format!(
                    "G <= {:.2} mm/s ({}) with verified material",
                    target_grade.max_mm_s(),
                    target_grade.label()
                ),
                margin: "NOT_VERIFIED".into(),
                detail: "Material is UnassignedUnknown — balancing requires verified density/material provenance.".into(),
            });
        } else if rpm.is_finite() && rpm > 0.0 {
            let target_grade = spec
                .target_balancing_grade
                .unwrap_or(crate::metrology::Iso1940Grade::G2_5);
            let bal = crate::metrology::compute_balancing_report(
                &mp,
                &inertia_tensor,
                doc.material.density_g_cm3(),
                crate::metrology::BalancingAxis::Y,
                [0.0, 0.0, 0.0],
                rpm,
                target_grade,
                None,
            );
            let eff_g = bal.g_value_mm_s.max(bal.dynamic_g_value_mm_s);
            if !bal.passed {
                hints.push(format!(
                    "ISO 21940-11 unbalance G_eff={:.3} mm/s (G_stat={:.3}, G_dyn={:.3}) exceeds {} at {:.0} rpm (ecc={:.2} um, C={:.1} g*mm^2; P1 {:.2} g @ {:.1} deg, P2 {:.2} g @ {:.1} deg on R={:.1} mm)",
                    eff_g,
                    bal.g_value_mm_s,
                    bal.dynamic_g_value_mm_s,
                    target_grade.label(),
                    rpm,
                    bal.eccentricity_um,
                    bal.couple_unbalance_g_mm2,
                    bal.plane1_correction_mass_g,
                    bal.plane1_correction_angle_deg,
                    bal.plane2_correction_mass_g,
                    bal.plane2_correction_angle_deg,
                    bal.correction_radius_mm
                ));
            }
            checks.push(VerificationCheckResult {
                category: "Balancing".into(),
                name: format!("ISO 1940-1 Rotor Balance ({} @ {:.0} rpm)", target_grade.label(), rpm),
                status: match bal.status {
                    crate::metrology::MetrologyStatus::Pass => CheckStatus::Pass,
                    crate::metrology::MetrologyStatus::NotVerified => CheckStatus::NotVerified,
                    crate::metrology::MetrologyStatus::Fail => CheckStatus::Fail,
                },
                actual: format!(
                    "G={:.3} mm/s (G_dyn={:.3}, {}), e={:.2} +/- {:.2} um, U={:.2} g*mm",
                    bal.g_value_mm_s,
                    bal.dynamic_g_value_mm_s,
                    bal.achieved_grade,
                    bal.eccentricity_um,
                    bal.numerical_uncertainty_um,
                    bal.static_unbalance_g_mm
                ),
                expected: format!(
                    "G <= {:.2} mm/s ({}, e_per={:.2} um)",
                    target_grade.max_mm_s(),
                    target_grade.label(),
                    bal.permissible_eccentricity_um
                ),
                margin: format!("{:+.3} mm/s", target_grade.max_mm_s() - eff_g),
                detail: format!(
                    "Polar J={:.2} kg*mm^2, C={:.1} g*mm^2, tilt={:.3} deg, F_c={:.2} N, P1={:.3} g@{:.1} deg, P2={:.3} g@{:.1} deg (R={:.1} mm)",
                    bal.polar_inertia_kg_mm2,
                    bal.couple_unbalance_g_mm2,
                    bal.dynamic_principal_axis_tilt_deg,
                    bal.centrifugal_unbalance_force_n,
                    bal.plane1_correction_mass_g,
                    bal.plane1_correction_angle_deg,
                    bal.plane2_correction_mass_g,
                    bal.plane2_correction_angle_deg,
                    bal.correction_radius_mm
                ),
            });
            balancing_report = Some(bal);
        } else {
            hints.push(format!(
                "Invalid balancing_rpm={rpm}: must be finite and > 0 rpm for ISO 1940-1 verification"
            ));
            checks.push(VerificationCheckResult {
                category: "Balancing".into(),
                name: "ISO 1940-1 Rotor Balance".into(),
                status: CheckStatus::NotVerified,
                actual: format!("rpm={rpm}"),
                expected: "finite rpm > 0".into(),
                margin: "NOT_VERIFIED".into(),
                detail: "spec.balancing_rpm must be finite and strictly positive".into(),
            });
        }
    }

    // 2d. 3D B-Rep ISO 1101 GD&T & Rundlauf (TIR) Metrology Audit (TNP-bound + adaptive ISO 14253-1 guard-band)
    let gdt_metrology = crate::metrology::inspect_brep_metrology_adaptive_with_tnp(
        solid,
        &out.mesh,
        &doc.pmi_datums,
        &doc.pmi_gdt,
        None,
        Some(&out.tnp_registry),
    );
    if spec.verify_pmi_gdt {
        if doc.pmi_gdt.is_empty() {
            // Fail closed whenever PMI GD&T presence is explicitly required OR datums exist without
            // any GD&T callouts to verify; never fabricate a PASS check for 0 verifiable PMI items.
            if spec.require_pmi_gdt_present || !doc.pmi_datums.is_empty() {
                let reason = if !doc.pmi_datums.is_empty() {
                    format!(
                        "{} PMI-Bezug/Bezüge vorhanden, aber 0 prüfbare PMI-GD&T-Toleranzen auf dem Modell",
                        doc.pmi_datums.len()
                    )
                } else {
                    "PMI-GD&T-Prüfung explizit angefordert, aber 0 prüfbare PMI-GD&T-Toleranzen vorhanden"
                        .to_string()
                };
                hints.push(format!(
                    "GD&T NOT_VERIFIED: {reason} — mindestens eine gültig gebundene PMI-GD&T-Toleranz anlegen"
                ));
                checks.push(VerificationCheckResult {
                    category: "GD&T".into(),
                    name: "ISO 1101 PMI GD&T Coverage".into(),
                    status: CheckStatus::NotVerified,
                    actual: "0 prüfbare PMI-GD&T-Toleranzen".into(),
                    expected: ">= 1 gültig gebundene PMI-GD&T-Toleranz".into(),
                    margin: "NOT_VERIFIED".into(),
                    detail: reason,
                });
            }
        } else if gdt_metrology.gdt_checks.is_empty() {
            hints.push(
                "GD&T NOT_VERIFIED: PMI-GD&T vorhanden, aber 0 auswertbare GD&T-Prüfergebnisse erzeugt"
                    .into(),
            );
            checks.push(VerificationCheckResult {
                category: "GD&T".into(),
                name: "ISO 1101 PMI GD&T Coverage".into(),
                status: CheckStatus::NotVerified,
                actual: format!("0 / {} ausgewertet", doc.pmi_gdt.len()),
                expected: format!("{} / {} ausgewertet", doc.pmi_gdt.len(), doc.pmi_gdt.len()),
                margin: "NOT_VERIFIED".into(),
                detail: "Keine auswertbaren GD&T-Prüfungen erzeugt".into(),
            });
        } else {
            for item in &gdt_metrology.gdt_checks {
                let effective_status = if spec.require_authoritative_gdt_bindings {
                    item.release_grade_status()
                } else {
                    item.status
                };
                let heuristic_downgraded = effective_status
                    == crate::metrology::MetrologyStatus::NotVerified
                    && item.status == crate::metrology::MetrologyStatus::Pass;
                if heuristic_downgraded {
                    hints.push(format!(
                        "GD&T {} ({}) NOT_VERIFIED (Legacy-Heuristik): Ziel-/Bezugsbindung nicht autoritativ belegt — TNP-/Signatur-/FaceID-Bindung für Industriefreigabe erforderlich",
                        item.symbol.label_de(),
                        item.note
                    ));
                } else if !item.passed {
                    if item.decision_zone == crate::metrology::Iso14253Zone::Indeterminate {
                        hints.push(format!(
                            "GD&T {} ({}) indeterminate per ISO 14253-1: measured {:.4} mm with U(k=2)=+/-{:.1} um overlaps tol {:.4} mm",
                            item.symbol.label_de(),
                            item.note,
                            item.measured_mm,
                            item.expanded_uncertainty_um,
                            item.tolerance_mm
                        ));
                    } else if item.status == crate::metrology::MetrologyStatus::NotVerified {
                        hints.push(format!(
                            "GD&T {} ({}) NOT_VERIFIED: {}",
                            item.symbol.label_de(),
                            item.note,
                            item.detail_de
                        ));
                    } else {
                        hints.push(format!(
                            "GD&T {} ({}) failed: measured {:.4} mm > tol {:.4} mm",
                            item.symbol.label_de(),
                            item.note,
                            item.measured_mm,
                            item.tolerance_mm
                        ));
                    }
                }
                checks.push(VerificationCheckResult {
                    category: "GD&T".into(),
                    name: format!(
                        "ISO 1101 {} ({})",
                        item.symbol.label_de(),
                        if item.note.is_empty() {
                            item.datum.as_str()
                        } else {
                            item.note.as_str()
                        }
                    ),
                    status: match effective_status {
                        crate::metrology::MetrologyStatus::Pass => CheckStatus::Pass,
                        crate::metrology::MetrologyStatus::NotVerified => CheckStatus::NotVerified,
                        crate::metrology::MetrologyStatus::Fail => CheckStatus::Fail,
                    },
                    actual: if heuristic_downgraded {
                        format!(
                            "NOT_VERIFIED (Legacy-Heuristik auf F#{} — {:.4} mm nicht autoritativ an Zielfläche/Bezug gebunden)",
                            item.face_id.unwrap_or(0),
                            item.measured_mm
                        )
                    } else if item.decision_zone == crate::metrology::Iso14253Zone::Indeterminate {
                        format!(
                            "{:.4} mm (INDETERMINATE: U(k=2)=+/-{:.1} um overlaps tol)",
                            item.measured_mm, item.expanded_uncertainty_um
                        )
                    } else if item.status == crate::metrology::MetrologyStatus::NotVerified {
                        format!(
                            "NOT_VERIFIED ({})",
                            item.selection_reason
                                .as_deref()
                                .unwrap_or("nicht auflösbare Ziel-/Bezugsbindung")
                        )
                    } else {
                        format!(
                            "{:.4} mm ({:.1} um, U(k=2)=+/-{:.1} um)",
                            item.measured_mm,
                            item.measured_mm * 1000.0,
                            item.expanded_uncertainty_um
                        )
                    },
                    expected: format!(
                        "<= {:.4} mm (datum {})",
                        item.tolerance_mm,
                        if item.datum.is_empty() {
                            "-"
                        } else {
                            item.datum.as_str()
                        }
                    ),
                    margin: if heuristic_downgraded {
                        "NOT_VERIFIED".into()
                    } else {
                        format!("{:+.4} mm", item.margin_mm)
                    },
                    detail: item.detail_de.clone(),
                });
            }
        }
    }

    // 3. Volume Checks
    if let Some(target_v) = spec.target_volume_mm3 {
        let rel_err_pct = if target_v.abs() > 1e-9 {
            ((mp.volume_mm3 - target_v) / target_v).abs() * 100.0
        } else {
            (mp.volume_mm3 - target_v).abs() * 100.0
        };
        let tol = spec.volume_tolerance_pct.max(1e-6);
        let ok = rel_err_pct <= tol;
        if !ok {
            hints.push(format!(
                "Actual volume {:.2} mm^3 deviates {:.2}% from target {:.2} mm^3 (limit {:.2}%)",
                mp.volume_mm3, rel_err_pct, target_v, tol
            ));
        }
        checks.push(VerificationCheckResult {
            category: "Geometry".into(),
            name: "Target Volume Match".into(),
            status: if ok {
                CheckStatus::Pass
            } else {
                CheckStatus::Fail
            },
            actual: format!("{:.2} mm^3", mp.volume_mm3),
            expected: format!("{target_v:.2} mm^3 +/- {tol:.2}%"),
            margin: format!("{:+.2}% (err {:.3}%)", tol - rel_err_pct, rel_err_pct),
            detail: format!("Delta = {:+.2} mm^3", mp.volume_mm3 - target_v),
        });
    }
    if let Some(min_v) = spec.min_volume_mm3 {
        let ok = mp.volume_mm3 >= min_v;
        if !ok {
            hints.push(format!(
                "Increase solid volume above minimum {min_v:.2} mm^3"
            ));
        }
        checks.push(VerificationCheckResult {
            category: "Geometry".into(),
            name: "Minimum Volume".into(),
            status: if ok {
                CheckStatus::Pass
            } else {
                CheckStatus::Fail
            },
            actual: format!("{:.2} mm^3", mp.volume_mm3),
            expected: format!(">= {min_v:.2} mm^3"),
            margin: format!("{:+.2} mm^3", mp.volume_mm3 - min_v),
            detail: "Lower bound volume envelope".into(),
        });
    }
    if let Some(max_v) = spec.max_volume_mm3 {
        let ok = mp.volume_mm3 <= max_v;
        if !ok {
            hints.push(format!("Reduce solid volume below maximum {max_v:.2} mm^3"));
        }
        checks.push(VerificationCheckResult {
            category: "Geometry".into(),
            name: "Maximum Volume".into(),
            status: if ok {
                CheckStatus::Pass
            } else {
                CheckStatus::Fail
            },
            actual: format!("{:.2} mm^3", mp.volume_mm3),
            expected: format!("<= {max_v:.2} mm^3"),
            margin: format!("{:+.2} mm^3", max_v - mp.volume_mm3),
            detail: "Upper bound volume envelope".into(),
        });
    }

    // 4. Mass Checks
    if let Some(min_m) = spec.min_mass_kg {
        if !has_verified_material {
            hints.push(format!(
                "Minimum mass check (>= {min_m:.4} kg) NOT_VERIFIED: material is UnassignedUnknown"
            ));
            checks.push(VerificationCheckResult {
                category: "Mass".into(),
                name: "Minimum Mass".into(),
                status: CheckStatus::NotVerified,
                actual: "UNKNOWN (unassigned material)".into(),
                expected: format!(">= {min_m:.4} kg"),
                margin: "NOT_VERIFIED".into(),
                detail: "Material is UnassignedUnknown — mass cannot be verified (no silent Steel default).".into(),
            });
        } else {
            let ok = mass_kg >= min_m;
            if !ok {
                hints.push(format!(
                    "Mass {mass_kg:.4} kg is below minimum {min_m:.4} kg"
                ));
            }
            checks.push(VerificationCheckResult {
                category: "Mass".into(),
                name: "Minimum Mass".into(),
                status: if ok {
                    CheckStatus::Pass
                } else {
                    CheckStatus::Fail
                },
                actual: format!("{mass_kg:.4} kg"),
                expected: format!(">= {min_m:.4} kg"),
                margin: format!("{:+.4} kg", mass_kg - min_m),
                detail: format!("Material: {}", doc.material.name()),
            });
        }
    }
    if let Some(max_m) = spec.max_mass_kg {
        if !has_verified_material {
            hints.push(format!(
                "Maximum mass budget check (<= {max_m:.4} kg) NOT_VERIFIED: material is UnassignedUnknown"
            ));
            checks.push(VerificationCheckResult {
                category: "Mass".into(),
                name: "Maximum Mass Budget".into(),
                status: CheckStatus::NotVerified,
                actual: "UNKNOWN (unassigned material)".into(),
                expected: format!("<= {max_m:.4} kg"),
                margin: "NOT_VERIFIED".into(),
                detail: "Material is UnassignedUnknown — mass cannot be verified (no silent Steel default).".into(),
            });
        } else {
            let ok = mass_kg <= max_m;
            if !ok {
                hints.push(format!(
                    "Mass {mass_kg:.4} kg exceeds budget {max_m:.4} kg; consider pocketing or lighter alloy"
                ));
            }
            checks.push(VerificationCheckResult {
                category: "Mass".into(),
                name: "Maximum Mass Budget".into(),
                status: if ok {
                    CheckStatus::Pass
                } else {
                    CheckStatus::Fail
                },
                actual: format!("{mass_kg:.4} kg"),
                expected: format!("<= {max_m:.4} kg"),
                margin: format!("{:+.4} kg", max_m - mass_kg),
                detail: format!("Material: {}", doc.material.name()),
            });
        }
    }

    // 5. Bounding Box Envelope Check
    if let Some(exp_bb) = spec.expected_bbox_size_mm {
        let dx = (bbox_size[0] - exp_bb[0]).abs();
        let dy = (bbox_size[1] - exp_bb[1]).abs();
        let dz = (bbox_size[2] - exp_bb[2]).abs();
        let max_err = dx.max(dy).max(dz);
        let ok = max_err <= spec.bbox_tolerance_mm;
        if !ok {
            hints.push(format!(
                "Overall dimensions [{:.2}, {:.2}, {:.2}] mm deviate by {:.2} mm from expected [{:.2}, {:.2}, {:.2}] mm",
                bbox_size[0], bbox_size[1], bbox_size[2], max_err, exp_bb[0], exp_bb[1], exp_bb[2]
            ));
        }
        checks.push(VerificationCheckResult {
            category: "Geometry".into(),
            name: "Bounding-Box Envelope".into(),
            status: if ok {
                CheckStatus::Pass
            } else {
                CheckStatus::Fail
            },
            actual: format!(
                "[{:.2}, {:.2}, {:.2}] mm",
                bbox_size[0], bbox_size[1], bbox_size[2]
            ),
            expected: format!(
                "[{:.2}, {:.2}, {:.2}] mm +/- {:.2} mm",
                exp_bb[0], exp_bb[1], exp_bb[2], spec.bbox_tolerance_mm
            ),
            margin: format!("max_err={max_err:.3} mm"),
            detail: format!("Axis deltas: dx={dx:.3}, dy={dy:.3}, dz={dz:.3} mm"),
        });
    }

    // 6. Face Count Bounds
    if let Some(min_f) = spec.min_faces {
        let ok = face_count >= min_f;
        checks.push(VerificationCheckResult {
            category: "B-Rep".into(),
            name: "Minimum Face Count".into(),
            status: if ok {
                CheckStatus::Pass
            } else {
                CheckStatus::Fail
            },
            actual: format!("{face_count}"),
            expected: format!(">= {min_f}"),
            margin: format!("{:+}", face_count as isize - min_f as isize),
            detail: "Topology completeness lower bound".into(),
        });
    }
    if let Some(max_f) = spec.max_faces {
        let ok = face_count <= max_f;
        checks.push(VerificationCheckResult {
            category: "B-Rep".into(),
            name: "Maximum Face Count".into(),
            status: if ok {
                CheckStatus::Pass
            } else {
                CheckStatus::Fail
            },
            actual: format!("{face_count}"),
            expected: format!("<= {max_f}"),
            margin: format!("{:+}", max_f as isize - face_count as isize),
            detail: "Topology complexity upper bound".into(),
        });
    }

    // 7. Deterministic DFM Manufacturability Check (minimum wall thickness & deep-hole L/D)
    // Slice to active rollback_count and apply live parameter_bindings so rolled-back features
    // never trigger false warnings and equation-driven thin walls/deep holes are accurately caught.
    let active_limit = doc
        .rollback_count
        .unwrap_or(doc.features.len())
        .min(doc.features.len());
    let mut active_dfm_features: Vec<_> = doc.features[..active_limit].to_vec();
    if !doc.parameter_bindings.is_empty() {
        for b in &doc.parameter_bindings {
            if let Ok(val) = crate::params::eval_expression(&b.expr, &out.resolved_parameters) {
                if let Some(node) = active_dfm_features
                    .iter_mut()
                    .find(|f| f.id == b.feature_id)
                {
                    let _ = crate::document::apply_feature_field(&mut node.kind, &b.field, val);
                }
            }
        }
    }
    let mut blocking_wall_issues: Vec<String> = Vec::new();
    let mut advisory_dfm_issues: Vec<String> = Vec::new();
    for feat in &active_dfm_features {
        if feat.suppressed {
            continue;
        }
        match &feat.kind {
            FeatureKind::Shell {
                thickness_mm,
                face_thickness_overrides,
                ..
            } => {
                if *thickness_mm < spec.min_wall_thickness_mm {
                    blocking_wall_issues.push(format!(
                        "Shell '{}' thickness {:.2} mm < min {:.2} mm",
                        feat.name, thickness_mm, spec.min_wall_thickness_mm
                    ));
                }
                for (fid, ov_t) in face_thickness_overrides {
                    if *ov_t < spec.min_wall_thickness_mm {
                        blocking_wall_issues.push(format!(
                            "Shell '{}' face #{} override thickness {:.2} mm < min {:.2} mm",
                            feat.name, fid, ov_t, spec.min_wall_thickness_mm
                        ));
                    }
                }
            }
            FeatureKind::SheetMetal { part }
                if part.params.thickness_mm < spec.min_wall_thickness_mm =>
            {
                blocking_wall_issues.push(format!(
                    "SheetMetal '{}' thickness {:.2} mm < min {:.2} mm",
                    feat.name, part.params.thickness_mm, spec.min_wall_thickness_mm
                ));
            }
            FeatureKind::SheetBaseFlange { params, .. }
                if params.thickness_mm < spec.min_wall_thickness_mm =>
            {
                blocking_wall_issues.push(format!(
                    "SheetBaseFlange '{}' thickness {:.2} mm < min {:.2} mm",
                    feat.name, params.thickness_mm, spec.min_wall_thickness_mm
                ));
            }
            FeatureKind::ThickenSurface { thickness_mm, .. }
                if thickness_mm.abs() < spec.min_wall_thickness_mm =>
            {
                blocking_wall_issues.push(format!(
                    "ThickenSurface '{}' thickness {:.2} mm < min {:.2} mm",
                    feat.name,
                    thickness_mm.abs(),
                    spec.min_wall_thickness_mm
                ));
            }
            FeatureKind::HoleWizard {
                diameter_mm,
                depth_mm,
                through_all,
                thread_designation,
                modeled_thread_3d,
                ..
            } => {
                if !*through_all && *diameter_mm > 0.0 && (*depth_mm / *diameter_mm) > 10.0 {
                    advisory_dfm_issues.push(format!(
                        "Deep blind hole '{}' L/D = {:.1} (> 10:1 drilling limit)",
                        feat.name,
                        depth_mm / diameter_mm
                    ));
                }
                if *modeled_thread_3d {
                    let pitch = thread_designation
                        .as_deref()
                        .and_then(crate::threads::lookup_thread_spec)
                        .map(|s| s.pitch_mm)
                        .unwrap_or_else(|| (*diameter_mm * 0.15).clamp(0.5, 4.0));
                    let eff_len = if *through_all {
                        out.detected_threads
                            .iter()
                            .find(|t| {
                                matches!(
                                    t.source,
                                    crate::threads::ThreadDetectionSource::Modeled3DHelix
                                        | crate::threads::ThreadDetectionSource::ExplicitFeature
                                ) && t.length_mm > 0.0
                            })
                            .map(|t| t.length_mm)
                            .unwrap_or_else(|| bbox_size[0].max(bbox_size[1]).max(bbox_size[2]))
                    } else {
                        *depth_mm
                    };
                    if pitch > 0.0 && eff_len > 80.0 * pitch {
                        advisory_dfm_issues.push(format!(
                            "3D helical HoleWizard thread '{}' exceeds 80 turns ({:.1} turns, L={:.1} mm, P={:.2} mm)",
                            feat.name,
                            eff_len / pitch,
                            eff_len,
                            pitch
                        ));
                    }
                }
            }
            FeatureKind::Thread {
                pitch_mm,
                length_mm,
                modeled_3d,
                ..
            } if *modeled_3d && *pitch_mm > 0.0 && *length_mm > 80.0 * (*pitch_mm) => {
                advisory_dfm_issues.push(format!(
                    "3D helical Thread '{}' exceeds 80 turns ({:.1} turns, L={:.1} mm, P={:.2} mm)",
                    feat.name,
                    length_mm / pitch_mm,
                    length_mm,
                    pitch_mm
                ));
            }
            _ => {}
        }
    }

    // 7b. 3D Solid Wall-Thickness & Physical Envelope Audit against `spec.min_wall_thickness_mm`.
    // A solid whose bounding-box extent, maximum/mean wall thickness, or majority surface area
    // cannot satisfy `spec.min_wall_thickness_mm` (e.g. `min_wall = 999 mm` or `50 mm` on a
    // `110 x 46 mm` flange, or a thin-walled sleeve/plate) MUST FAIL!
    // Localized sub-feature geometry (< 50% surface area while bbox, max, and mean wall thickness
    // satisfy `min_wall`, such as 3D thread crests, 3D knurls, laser engravings, chamfer bevels, or
    // small sealing steps) is reported transparently in check telemetry without falsely failing
    // heavy industrial chucks; dedicated local ligament audits run via `wall_thickness::analyze_wall_thickness_with_brep`.
    let bbox_max_dim = bbox_size[0].max(bbox_size[1]).max(bbox_size[2]);
    let bbox_min_dim = bbox_size[0].min(bbox_size[1]).min(bbox_size[2]);

    if !spec.min_wall_thickness_mm.is_finite() || spec.min_wall_thickness_mm <= 0.0 {
        let msg = format!(
            "Invalid min_wall_thickness_mm ({}) — must be finite and > 0 mm",
            spec.min_wall_thickness_mm
        );
        blocking_wall_issues.push(msg.clone());
        hints.push(format!("DFM Wall-Thickness: {msg}"));
        checks.push(VerificationCheckResult {
            category: "DFM".into(),
            name: "3D Minimum Wall Thickness".into(),
            status: CheckStatus::Fail,
            actual: format!("invalid ({})", spec.min_wall_thickness_mm),
            expected: "finite min_wall_thickness_mm > 0 mm".into(),
            margin: "FAIL".into(),
            detail: msg,
        });
    } else if spec.min_wall_thickness_mm > bbox_max_dim + 1e-6 {
        let fast_wt =
            crate::wall_thickness::analyze_wall_thickness(&out.mesh, spec.min_wall_thickness_mm);
        let actual_t_min = if fast_wt.measured_triangles > 0 && fast_wt.min_thickness_mm.is_finite()
        {
            fast_wt.min_thickness_mm
        } else {
            bbox_min_dim
        };
        let msg = format!(
            "Physically impossible min_wall_thickness_mm = {:.2} mm exceeds solid max bounding-box extent {:.2} mm (measured t_min = {:.2} mm, bbox = [{:.1}, {:.1}, {:.1}] mm)",
            spec.min_wall_thickness_mm,
            bbox_max_dim,
            actual_t_min,
            bbox_size[0],
            bbox_size[1],
            bbox_size[2]
        );
        blocking_wall_issues.push(msg.clone());
        hints.push(format!("DFM Wall-Thickness: {msg}"));
        checks.push(VerificationCheckResult {
            category: "DFM".into(),
            name: "3D Minimum Wall Thickness".into(),
            status: CheckStatus::Fail,
            actual: format!("t_min={actual_t_min:.2} mm (solid max_dim={bbox_max_dim:.2} mm)"),
            expected: format!(">= {:.2} mm", spec.min_wall_thickness_mm),
            margin: format!("{:+.2} mm", actual_t_min - spec.min_wall_thickness_mm),
            detail: msg,
        });
    } else {
        let wt =
            crate::wall_thickness::analyze_wall_thickness(&out.mesh, spec.min_wall_thickness_mm);
        let bbox_axis_impossible = bbox_min_dim + 1e-3 < spec.min_wall_thickness_mm;
        let max_wall_impossible = wt.measured_triangles > 0
            && wt.max_thickness_mm.is_finite()
            && wt.max_thickness_mm + 1e-3 < spec.min_wall_thickness_mm;
        let mean_wall_below_min = wt.measured_triangles > 0
            && wt.mean_thickness_mm.is_finite()
            && wt.mean_thickness_mm + 1e-3 < spec.min_wall_thickness_mm;
        let majority_area_thin = wt.measured_triangles > 0 && wt.thin_area_pct >= 50.0;
        if bbox_axis_impossible || max_wall_impossible || mean_wall_below_min || majority_area_thin
        {
            let eff_t = if bbox_axis_impossible {
                bbox_min_dim
            } else if wt.measured_triangles > 0 && wt.mean_thickness_mm.is_finite() {
                wt.mean_thickness_mm.min(bbox_min_dim)
            } else {
                bbox_min_dim
            };
            let msg = format!(
                "3D solid wall thickness violation: mean = {:.2} mm, t_min = {:.2} mm, P05 = {:.2} mm vs required min_wall = {:.2} mm (bbox_min = {:.2} mm, thin_area = {:.1}%)",
                wt.mean_thickness_mm,
                wt.min_thickness_mm,
                wt.p05_thickness_mm,
                spec.min_wall_thickness_mm,
                bbox_min_dim,
                wt.thin_area_pct
            );
            blocking_wall_issues.push(msg.clone());
            hints.push(format!("DFM Wall-Thickness: {msg}"));
            checks.push(VerificationCheckResult {
                category: "DFM".into(),
                name: "3D Minimum Wall Thickness".into(),
                status: CheckStatus::Fail,
                actual: format!(
                    "mean={:.2} mm, t_min={:.2} mm, thin_area={:.1}% (bbox_min={bbox_min_dim:.2} mm)",
                    wt.mean_thickness_mm, wt.min_thickness_mm, wt.thin_area_pct
                ),
                expected: format!(">= {:.2} mm", spec.min_wall_thickness_mm),
                margin: format!("{:+.2} mm", eff_t - spec.min_wall_thickness_mm),
                detail: wt.summary_de,
            });
        } else if wt.measured_triangles > 0 {
            let eff_disp = if wt.min_thickness_mm >= spec.min_wall_thickness_mm {
                wt.min_thickness_mm
            } else {
                wt.mean_thickness_mm
            };
            checks.push(VerificationCheckResult {
                category: "DFM".into(),
                name: "3D Minimum Wall Thickness".into(),
                status: CheckStatus::Pass,
                actual: format!(
                    "t_min={:.2} mm, mean={:.2} mm, thin_area={:.1}% (area_cov={:.1}%)",
                    wt.min_thickness_mm,
                    wt.mean_thickness_mm,
                    wt.thin_area_pct,
                    wt.area_coverage_pct
                ),
                expected: format!(">= {:.2} mm", spec.min_wall_thickness_mm),
                margin: format!("{:+.2} mm", eff_disp - spec.min_wall_thickness_mm),
                detail: wt.summary_de,
            });
        } else {
            let msg = format!(
                "3D wall-thickness measurement unavailable (0 measured triangles): {}",
                wt.summary_de
            );
            hints.push(format!("DFM Wall-Thickness: {msg}"));
            checks.push(VerificationCheckResult {
                category: "DFM".into(),
                name: "3D Minimum Wall Thickness".into(),
                status: CheckStatus::NotVerified,
                actual: format!(
                    "unmeasured (0/{} triangles, bbox_min={bbox_min_dim:.2} mm)",
                    wt.total_triangles
                ),
                expected: format!(">= {:.2} mm", spec.min_wall_thickness_mm),
                margin: "NOT_VERIFIED".into(),
                detail: wt.summary_de,
            });
        }
    }

    let mut all_dfm_issues = blocking_wall_issues.clone();
    all_dfm_issues.extend(advisory_dfm_issues.iter().cloned());
    let dfm_status = if !blocking_wall_issues.is_empty() {
        for iss in &advisory_dfm_issues {
            hints.push(format!("DFM: {iss}"));
        }
        CheckStatus::Fail
    } else if !advisory_dfm_issues.is_empty() {
        for iss in &advisory_dfm_issues {
            hints.push(format!("DFM: {iss}"));
        }
        CheckStatus::Warn
    } else {
        CheckStatus::Pass
    };
    checks.push(VerificationCheckResult {
        category: "DFM".into(),
        name: "Manufacturability (Wall Thickness & Hole L/D)".into(),
        status: dfm_status,
        actual: if all_dfm_issues.is_empty() {
            "0 manufacturability warnings".into()
        } else if !blocking_wall_issues.is_empty() {
            format!(
                "{} blocking wall failure(s), {} advisory warning(s)",
                blocking_wall_issues.len(),
                advisory_dfm_issues.len()
            )
        } else {
            format!("{} warning(s)", advisory_dfm_issues.len())
        },
        expected: format!(
            "wall >= {:.2} mm, hole L/D <= 10:1",
            spec.min_wall_thickness_mm
        ),
        margin: if all_dfm_issues.is_empty() {
            "OK".into()
        } else if !blocking_wall_issues.is_empty() {
            "FAIL".into()
        } else {
            "review".into()
        },
        detail: if all_dfm_issues.is_empty() {
            "All active shell, sheet-metal, 3D wall thickness, and hole features satisfy DFM guidelines".into()
        } else {
            all_dfm_issues.join("; ")
        },
    });

    // 8. Optional STEP AP214 Round-Trip Fidelity Check
    if spec.verify_step_roundtrip {
        let tmp_id = VERIFY_TMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let tmp_path = std::env::temp_dir().join(format!(
            "hainbuch_verify_rt_{}_{}.step",
            std::process::id(),
            tmp_id
        ));
        let rt_res: Result<(f64, f64, bool, crate::step_validation::StepValidationStatus), String> =
            solid
                .export_step(&tmp_path)
                .map_err(|e| format!("STEP export failed: {e}"))
                .and_then(|()| {
                    // Embed CAx-IF Geometric Validation Properties before re-import so OCCT
                    // compatibility and CAx-IF volume/area/centroid fidelity are proved end-to-end.
                    let raw_step = std::fs::read_to_string(&tmp_path)
                        .map_err(|e| format!("STEP read failed before CAx-IF injection: {e}"))?;
                    let with_gvp = crate::step_validation::inject_step_validation_properties(
                        &raw_step,
                        mp.volume_mm3,
                        mp.surface_area_mm2,
                        mp.center_of_mass,
                    )
                    .map_err(|e| format!("CAx-IF GVP injection failed: {e}"))?;
                    std::fs::write(&tmp_path, with_gvp)
                        .map_err(|e| format!("STEP write failed after CAx-IF injection: {e}"))?;
                    let reimp = BrepSolid::import_step(&tmp_path)
                        .map_err(|e| format!("STEP re-import failed: {e}"))?;
                    let mp2 = reimp.mass_properties();
                    let audit2 = reimp.validate_geometry_report();
                    let vol_err_pct = if mp.volume_mm3.abs() > 1e-9 {
                        ((mp2.volume_mm3 - mp.volume_mm3) / mp.volume_mm3).abs() * 100.0
                    } else {
                        0.0
                    };
                    let bb2 = [
                        (mp2.bbox_max[0] - mp2.bbox_min[0]).abs(),
                        (mp2.bbox_max[1] - mp2.bbox_min[1]).abs(),
                        (mp2.bbox_max[2] - mp2.bbox_min[2]).abs(),
                    ];
                    let bb_err = (bb2[0] - bbox_size[0])
                        .abs()
                        .max((bb2[1] - bbox_size[1]).abs())
                        .max((bb2[2] - bbox_size[2]).abs());
                    let char_len = bbox_size[0].max(bbox_size[1]).max(bbox_size[2]).max(1.0);
                    let gvp_status = std::fs::read_to_string(&tmp_path)
                        .map(|txt| {
                            crate::step_validation::verify_step_validation_properties(
                                &txt,
                                mp2.volume_mm3,
                                mp2.surface_area_mm2,
                                mp2.center_of_mass,
                                char_len,
                                crate::step_validation::CAXIF_DEFAULT_REL_TOL,
                            )
                            .status
                        })
                        .unwrap_or(crate::step_validation::StepValidationStatus::NotPresent);
                    Ok((vol_err_pct, bb_err, audit2.is_valid, gvp_status))
                });
        let _ = std::fs::remove_file(&tmp_path);
        match rt_res {
            Ok((vol_err_pct, bb_err, valid_reimp, gvp_status)) => {
                let gvp_ok = gvp_status == crate::step_validation::StepValidationStatus::Verified;
                let ok = valid_reimp
                    && gvp_ok
                    && vol_err_pct <= spec.step_volume_tolerance_pct
                    && bb_err <= 0.05;
                if !ok {
                    hints.push(format!(
                        "STEP round-trip drift: vol_err={vol_err_pct:.4}%, bbox_err={bb_err:.4} mm, valid={valid_reimp}, caxif={gvp_status:?}"
                    ));
                }
                checks.push(VerificationCheckResult {
                    category: "STEP Round-Trip".into(),
                    name: "STEP AP214 Export -> Re-Import Fidelity".into(),
                    status: if ok {
                        CheckStatus::Pass
                    } else {
                        CheckStatus::Fail
                    },
                    actual: format!(
                        "vol_err={vol_err_pct:.4}%, bbox_err={bb_err:.4} mm, valid={valid_reimp}, caxif={gvp_status:?}"
                    ),
                    expected: format!(
                        "vol_err <= {:.2}%, bbox_err <= 0.05 mm, valid=true, caxif!=Discrepancy",
                        spec.step_volume_tolerance_pct
                    ),
                    margin: format!("{:+.4}%", spec.step_volume_tolerance_pct - vol_err_pct),
                    detail: "Closed-loop ISO 10303 STEP AP214 + CAx-IF Geometric Validation Properties round-trip check".into(),
                });
            }
            Err(e) => {
                hints.push(format!("STEP round-trip failed: {e}"));
                checks.push(VerificationCheckResult {
                    category: "STEP Round-Trip".into(),
                    name: "STEP AP214 Export -> Re-Import Fidelity".into(),
                    status: CheckStatus::Fail,
                    actual: "error".into(),
                    expected: "lossless STEP round-trip".into(),
                    margin: "failed".into(),
                    detail: e,
                });
            }
        }
    }

    // 9. Optional ISO 286-1:2010 Fit Verification
    if let Some(fit_req) = &spec.iso286_fit {
        match evaluate_fit_pair(
            fit_req.nominal_dia_mm,
            &fit_req.hole_zone,
            &fit_req.shaft_zone,
        ) {
            Ok(fit) => {
                let actual_kind = match fit.fit_type {
                    FitType::Clearance => "clearance",
                    FitType::Transition => "transition",
                    FitType::Interference => "interference",
                };
                let kind_ok = fit_req
                    .expected_fit_kind
                    .as_deref()
                    .map(|exp| exp.eq_ignore_ascii_case(actual_kind))
                    .unwrap_or(true);
                let dia_tol_mm = (0.25_f64).max(
                    (fit.hole
                        .tolerance_um
                        .abs()
                        .max(fit.shaft.tolerance_um.abs()))
                        * 1e-3
                        * 2.5,
                );
                let mut found_cyl_dias: Vec<f64> = out
                    .mesh
                    .faces
                    .iter()
                    .filter(|f| {
                        (f.is_cylindrical
                            || f.surface_type == hainbuch_kernel::SurfaceKind::Cylinder)
                            && f.radius_mm.is_finite()
                            && f.radius_mm > 0.0
                    })
                    .map(|f| 2.0 * f.radius_mm)
                    .collect();
                found_cyl_dias.sort_by(|a, b| a.total_cmp(b));
                found_cyl_dias.dedup_by(|a, b| (*a - *b).abs() < 0.05);
                let has_matching_cyl = found_cyl_dias
                    .iter()
                    .any(|&d| (d - fit_req.nominal_dia_mm).abs() <= dia_tol_mm);
                let ok = kind_ok && has_matching_cyl;
                if !kind_ok {
                    hints.push(format!(
                        "ISO 286 fit Ø{:.1} {}/{} is '{}' (expected '{}')",
                        fit_req.nominal_dia_mm,
                        fit_req.hole_zone,
                        fit_req.shaft_zone,
                        actual_kind,
                        fit_req.expected_fit_kind.as_deref().unwrap_or("")
                    ));
                }
                if !has_matching_cyl {
                    let existing_list = if found_cyl_dias.is_empty() {
                        "none".to_string()
                    } else {
                        found_cyl_dias
                            .iter()
                            .map(|d| format!("Ø{d:.2}"))
                            .collect::<Vec<_>>()
                            .join(", ")
                    };
                    hints.push(format!(
                        "ISO 286 fit nominal diameter Ø{:.2} mm does not match any cylindrical face on the solid (found: {})",
                        fit_req.nominal_dia_mm, existing_list
                    ));
                }
                let detail_msg = if has_matching_cyl {
                    format!(
                        "Nominal Ø{:.2} mm {} ({}) verified on cylindrical B-Rep face",
                        fit_req.nominal_dia_mm,
                        fit.fit_type.label_de(),
                        actual_kind
                    )
                } else {
                    format!(
                        "Nominal Ø{:.2} mm {} ({}) NOT found on solid cylindrical faces",
                        fit_req.nominal_dia_mm,
                        fit.fit_type.label_de(),
                        actual_kind
                    )
                };
                checks.push(VerificationCheckResult {
                    category: "ISO 286".into(),
                    name: format!(
                        "ISO 286 Fit Ø{:.1} {}/{}",
                        fit_req.nominal_dia_mm, fit_req.hole_zone, fit_req.shaft_zone
                    ),
                    status: if ok {
                        CheckStatus::Pass
                    } else {
                        CheckStatus::Fail
                    },
                    actual: format!(
                        "{actual_kind} (clearance [{:+.1}, {:+.1}] um, cyl_match={has_matching_cyl})",
                        fit.min_clearance_mm * 1000.0,
                        fit.max_clearance_mm * 1000.0
                    ),
                    expected: fit_req
                        .expected_fit_kind
                        .clone()
                        .unwrap_or_else(|| "valid ISO 286-1:2010 fit on matching cylinder".into()),
                    margin: format!(
                        "hole [{:+.1}, {:+.1}] / shaft [{:+.1}, {:+.1}] um",
                        fit.hole.lower_um,
                        fit.hole.upper_um,
                        fit.shaft.lower_um,
                        fit.shaft.upper_um
                    ),
                    detail: detail_msg,
                });
            }
            Err(e) => {
                hints.push(format!("Invalid ISO 286 fit specification: {e}"));
                checks.push(VerificationCheckResult {
                    category: "ISO 286".into(),
                    name: "ISO 286 Fit Specification".into(),
                    status: CheckStatus::Fail,
                    actual: "error".into(),
                    expected: "valid ISO 286 tolerance zones".into(),
                    margin: "invalid".into(),
                    detail: e,
                });
            }
        }
    }

    // 10. Optional Linear-Static FEM Check
    if let Some(fem_req) = &spec.fem_static {
        if !has_verified_material {
            hints.push(
                "Static FEM NOT_VERIFIED: material is UnassignedUnknown (cannot run structural FEM with unverified Young's modulus / yield strength)"
                    .into(),
            );
            checks.push(VerificationCheckResult {
                category: "FEM Static".into(),
                name: "Linear-Static Structural Safety Factor".into(),
                status: CheckStatus::NotVerified,
                actual: "NOT_VERIFIED (unassigned material)".into(),
                expected: format!("SF >= {:.2} (verified material)", fem_req.min_safety_factor),
                margin: "NOT_VERIFIED".into(),
                detail: "Material is UnassignedUnknown — static FEM skipped fail-closed (no silent Steel solve).".into(),
            });
        } else {
            let effective_res = fem_req.grid_resolution.clamp(4, 24);
            let res_clamped = effective_res != fem_req.grid_resolution;
            let cfg = FemConfig {
                material: doc.material,
                grid_resolution: effective_res,
                fixed_side: fem_req.fixed_side,
                load_side: fem_req.load_side,
                force_n: fem_req.force_n,
                ..FemConfig::default()
            };
            let job_ctx = crate::job::JobContext::new();
            match run_fem_analysis_for_document(doc, &out, &cfg, &job_ctx) {
                Err(err) => {
                    hints.push(format!("Static FEM pre-solve binding blocked: {err}"));
                    checks.push(VerificationCheckResult {
                        category: "FEM Static".into(),
                        name: "Linear-Static Structural Safety Factor".into(),
                        status: CheckStatus::Fail,
                        actual: "binding_blocked".into(),
                        expected: format!(
                            "SF >= {:.2} (model-bound v2)",
                            fem_req.min_safety_factor
                        ),
                        margin: "blocked".into(),
                        detail: err,
                    });
                }
                Ok(fres) => {
                    let integrity_ok = fres.verify_integrity();
                    let num_ok = fres.verify_numerical_invariants().valid;
                    let phys_ok = !fres.physical_validity.yield_exceeded
                        && !fres
                            .physical_validity
                            .large_deformation_invalidates_linear_theory
                        && !fres.physical_validity.missing_or_invalid_assumptions;
                    let sf_ok = integrity_ok
                        && num_ok
                        && phys_ok
                        && fres.converged
                        && matches!(fres.status, FemStatus::Valid)
                        && fres.min_safety_factor >= fem_req.min_safety_factor;
                    let disp_ok = fem_req
                        .max_displacement_mm
                        .map(|lim| fres.max_displacement_mm <= lim)
                        .unwrap_or(true);
                    let ok = sf_ok && disp_ok;
                    if !ok {
                        hints.push(format!(
                        "Static FEM failed criteria: status={:?}, physical_validity={:?}, integrity={}, num_eq={}, SF={:.2} (min {:.2}), disp={:.4} mm (disp/L_char={:.4})",
                        fres.status,
                        fres.physical_validity.verdict,
                        integrity_ok,
                        num_ok,
                        fres.min_safety_factor,
                        fem_req.min_safety_factor,
                        fres.max_displacement_mm,
                        fres.physical_validity.max_displacement_to_char_len_ratio
                    ));
                    }
                    let clamp_note = if res_clamped {
                        hints.push(format!(
                        "Static FEM grid_resolution was clamped from requested {} to supported range [4, 24] (used {})",
                        fem_req.grid_resolution, effective_res
                    ));
                        format!(
                            ", grid_res={effective_res} (clamped from {})",
                            fem_req.grid_resolution
                        )
                    } else {
                        format!(", grid_res={effective_res}")
                    };
                    checks.push(VerificationCheckResult {
                    category: "FEM Static".into(),
                    name: "Linear-Static Structural Safety Factor".into(),
                    status: if !ok {
                        CheckStatus::Fail
                    } else if res_clamped {
                        CheckStatus::Warn
                    } else {
                        CheckStatus::Pass
                    },
                    actual: format!(
                        "SF={:.2}, max_von_mises={:.2} MPa, max_disp={:.4} mm ({})",
                        fres.min_safety_factor,
                        fres.max_von_mises_mpa,
                        fres.max_displacement_mm,
                        fres.mesher_used
                    ),
                    expected: match fem_req.max_displacement_mm {
                        Some(d) => format!(
                            "SF >= {:.2}, max_disp <= {:.4} mm",
                            fem_req.min_safety_factor, d
                        ),
                        None => format!("SF >= {:.2}", fem_req.min_safety_factor),
                    },
                    margin: format!(
                        "SF margin {:+.2}",
                        fres.min_safety_factor - fem_req.min_safety_factor
                    ),
                    detail: format!(
                        "status={:?}, elements={}, nodes={}, converged={}, integrity_v2={}, num_eq={}{}",
                        fres.status,
                        fres.num_elements,
                        fres.num_nodes,
                        fres.converged,
                        integrity_ok,
                        num_ok,
                        clamp_note
                    ),
                });
                }
            }
        }
    }

    // 11. Optional 3D Thermal Conduction FEM Check (Schema v3 pre-solve document-bound)
    if let Some(th_req) = &spec.fem_thermal {
        if !has_verified_material {
            hints.push(
                "Thermal FEM NOT_VERIFIED: material is UnassignedUnknown (explicit material assignment required)"
                    .into(),
            );
            checks.push(VerificationCheckResult {
                category: "FEM Thermal".into(),
                name: "3D Steady-State Heat Conduction".into(),
                status: CheckStatus::NotVerified,
                actual: "NOT_VERIFIED (unassigned material)".into(),
                expected: "converged steady-state thermal field with verified material".into(),
                margin: "NOT_VERIFIED".into(),
                detail: "Material is UnassignedUnknown — thermal FEM skipped fail-closed (no silent Steel solve).".into(),
            });
        } else {
            let effective_res = th_req.grid_resolution.clamp(4, 24);
            let res_clamped = effective_res != th_req.grid_resolution;
            let cfg = FemConfig {
                material: doc.material,
                grid_resolution: effective_res,
                fixed_side: th_req.cold_side,
                load_side: th_req.hot_side,
                ..FemConfig::default()
            };
            let th_cfg = ThermalFemConfig::from_fem_config(
                cfg,
                th_req.hot_temp_c,
                th_req.cold_temp_c,
                th_req.conductivity_w_mk,
            );
            let job_ctx = crate::job::JobContext::new();
            match run_thermal_analysis_for_document(doc, &out, &th_cfg, &job_ctx) {
                Ok(tres) => {
                    let integrity_ok = tres.verify_integrity();
                    let num_ok = tres.verify_numerical_invariants().is_ok();
                    let model_bound = tres
                        .integrity
                        .as_ref()
                        .is_some_and(|c| c.model_hash.is_some() && c.release_binding_supported);
                    if !integrity_ok || !num_ok || !model_bound {
                        hints.push(format!(
                        "Thermal FEM Schema v3 integrity/binding failed (integrity={integrity_ok}, num={num_ok}, model_bound={model_bound})"
                    ));
                    }
                    let flux_ok = th_req
                        .max_allowed_heat_flux_w_m2
                        .map(|lim| tres.max_heat_flux_w_m2 <= lim)
                        .unwrap_or(true);
                    if !flux_ok {
                        hints.push(format!(
                            "Thermal heat flux {:.1} W/m^2 exceeds limit {:.1} W/m^2",
                            tres.max_heat_flux_w_m2,
                            th_req.max_allowed_heat_flux_w_m2.unwrap_or(0.0)
                        ));
                    }
                    let balance_ok = tres.energy_balance_passed
                        && tres.balance_status
                            != crate::fem_physics::ThermalBalanceStatus::Imbalanced;
                    let balance_warn =
                        tres.balance_status == crate::fem_physics::ThermalBalanceStatus::Warning;
                    if !balance_ok {
                        hints.push(format!(
                        "Thermal FEM First-Law energy balance failed ({:.2}% > 5.0% acceptance limit)",
                        tres.heat_balance_error_rel * 100.0
                    ));
                    } else if balance_warn {
                        hints.push(format!(
                            "Thermal FEM energy balance warning ({:.2}% > 1.0% strict target)",
                            tres.heat_balance_error_rel * 100.0
                        ));
                    }
                    let clamp_note = if res_clamped {
                        hints.push(format!(
                        "Thermal FEM grid_resolution was clamped from requested {} to supported range [4, 24] (used {})",
                        th_req.grid_resolution, effective_res
                    ));
                        format!(
                            ", grid_res={effective_res} (clamped from {})",
                            th_req.grid_resolution
                        )
                    } else {
                        format!(", grid_res={effective_res}")
                    };
                    checks.push(VerificationCheckResult {
                    category: "FEM Thermal".into(),
                    name: "3D Steady-State Heat Conduction".into(),
                    status: if !integrity_ok || !num_ok || !model_bound || !flux_ok || !balance_ok {
                        CheckStatus::Fail
                    } else if res_clamped || balance_warn {
                        CheckStatus::Warn
                    } else {
                        CheckStatus::Pass
                    },
                    actual: format!(
                        "T=[{:.2}, {:.2}] C, max_flux={:.1} W/m^2, balance={:?} ({:.2}%)",
                        tres.min_temp_c,
                        tres.max_temp_c,
                        tres.max_heat_flux_w_m2,
                        tres.balance_status,
                        tres.heat_balance_error_rel * 100.0
                    ),
                    expected: match th_req.max_allowed_heat_flux_w_m2 {
                        Some(lim) => format!("max_flux <= {lim:.1} W/m^2, energy_balance <= 5%"),
                        None => "converged steady-state thermal field, energy_balance <= 5%".into(),
                    },
                    margin: format!(
                        "rel_res={:.2e}, q_bal={:.2}%",
                        tres.relative_residual,
                        tres.heat_balance_error_rel * 100.0
                    ),
                    detail: format!(
                        "DOFs={}, k={:.2} W/(m*K), integrity_v3={integrity_ok}, model_bound={model_bound}{clamp_note}",
                        tres.dof_count, th_req.conductivity_w_mk
                    ),
                });
                }
                Err(e) => {
                    hints.push(format!("Thermal FEM error: {e}"));
                    checks.push(VerificationCheckResult {
                        category: "FEM Thermal".into(),
                        name: "3D Steady-State Heat Conduction".into(),
                        status: CheckStatus::Fail,
                        actual: "error".into(),
                        expected: "converged steady-state thermal field".into(),
                        margin: "failed".into(),
                        detail: e,
                    });
                }
            }
        }
    }

    // 12. Optional Linear Buckling FEM Check (Schema v3 pre-solve document-bound)
    if let Some(bk_req) = &spec.fem_buckling {
        if !has_verified_material {
            hints.push(
                "Buckling FEM NOT_VERIFIED: material is UnassignedUnknown (explicit material assignment required)"
                    .into(),
            );
            checks.push(VerificationCheckResult {
                category: "FEM Buckling".into(),
                name: "Linear Eigenvalue Buckling Safety".into(),
                status: CheckStatus::NotVerified,
                actual: "NOT_VERIFIED (unassigned material)".into(),
                expected: format!(
                    "lambda_cr >= {:.2} (verified material)",
                    bk_req.min_critical_load_factor
                ),
                margin: "NOT_VERIFIED".into(),
                detail: "Material is UnassignedUnknown — buckling FEM skipped fail-closed (no silent Steel solve).".into(),
            });
        } else {
            let effective_res = bk_req.grid_resolution.clamp(4, 24);
            let res_clamped = effective_res != bk_req.grid_resolution;
            let cfg = FemConfig {
                material: doc.material,
                grid_resolution: effective_res,
                fixed_side: bk_req.fixed_side,
                load_side: bk_req.load_side,
                force_n: bk_req.force_n,
                ..FemConfig::default()
            };
            let bk_cfg = BucklingFemConfig::from_fem_config(cfg, bk_req.num_modes.max(1));
            let job_ctx = crate::job::JobContext::new();
            match run_buckling_analysis_for_document(doc, &out, &bk_cfg, &job_ctx) {
                Ok(bres) => {
                    let integrity_ok = bres.verify_integrity();
                    let num_ok = bres.verify_numerical_invariants().is_ok();
                    let model_bound = bres
                        .integrity
                        .as_ref()
                        .is_some_and(|c| c.model_hash.is_some() && c.release_binding_supported);
                    let ok = integrity_ok
                        && num_ok
                        && model_bound
                        && bres.critical_load_factor.is_finite()
                        && bres.critical_load_factor >= bk_req.min_critical_load_factor;
                    if !ok {
                        hints.push(format!(
                        "Buckling check failed: lambda_cr={:.2} (min {:.2}), integrity_v3={integrity_ok}, num={num_ok}, model_bound={model_bound}",
                        bres.critical_load_factor, bk_req.min_critical_load_factor
                    ));
                    }
                    let clamp_note = if res_clamped {
                        hints.push(format!(
                        "Buckling FEM grid_resolution was clamped from requested {} to supported range [4, 24] (used {})",
                        bk_req.grid_resolution, effective_res
                    ));
                        format!(
                            ", grid_res={effective_res} (clamped from {})",
                            bk_req.grid_resolution
                        )
                    } else {
                        format!(", grid_res={effective_res}")
                    };
                    checks.push(VerificationCheckResult {
                    category: "FEM Buckling".into(),
                    name: "Linear Eigenvalue Buckling Safety".into(),
                    status: if !ok {
                        CheckStatus::Fail
                    } else if res_clamped {
                        CheckStatus::Warn
                    } else {
                        CheckStatus::Pass
                    },
                    actual: format!(
                        "lambda_cr={:.2} (safe={})",
                        bres.critical_load_factor, bres.buckling_safe
                    ),
                    expected: format!("lambda_cr >= {:.2}", bk_req.min_critical_load_factor),
                    margin: format!(
                        "{:+.2}",
                        bres.critical_load_factor - bk_req.min_critical_load_factor
                    ),
                    detail: format!(
                        "DOFs={}, extracted_modes={}, pre_disp={:.4} mm, integrity_v3={integrity_ok}, model_bound={model_bound}{clamp_note}",
                        bres.dof_count,
                        bres.modes.len(),
                        bres.pre_buckling_max_disp_mm
                    ),
                });
                }
                Err(e) => {
                    hints.push(format!("Buckling FEM error: {e}"));
                    checks.push(VerificationCheckResult {
                        category: "FEM Buckling".into(),
                        name: "Linear Eigenvalue Buckling Safety".into(),
                        status: CheckStatus::Fail,
                        actual: "error".into(),
                        expected: format!("lambda_cr >= {:.2}", bk_req.min_critical_load_factor),
                        margin: "failed".into(),
                        detail: e,
                    });
                }
            }
        }
    }

    finalize_report(
        doc,
        spec,
        fingerprint,
        mp.volume_mm3,
        mp.surface_area_mm2,
        mass_kg,
        verified_mass_kg,
        effective_material_status,
        linked_source_audit_opt,
        bbox_size,
        face_count,
        edge_count,
        checks,
        hints,
        Some(mesh_quality),
        inertia_kg_mm2_opt,
        balancing_report,
        Some(gdt_metrology),
    )
}

#[allow(clippy::too_many_arguments)]
fn finalize_report(
    doc: &PartDocument,
    spec: &EngineeringSpec,
    fingerprint: String,
    volume_mm3: f64,
    surface_area_mm2: f64,
    mass_kg: f64,
    verified_mass_kg: Option<f64>,
    effective_material_status: crate::MaterialAssignmentStatus,
    linked_source_audit: Option<crate::LinkedCadSourceAuditReport>,
    bbox_size_mm: [f64; 3],
    face_count: usize,
    edge_count: usize,
    checks: Vec<VerificationCheckResult>,
    remediation_hints: Vec<String>,
    mesh_quality: Option<hainbuch_kernel::MeshQualityReport>,
    inertia_kg_mm2: Option<hainbuch_kernel::MassInertiaKgMm2>,
    balancing_report: Option<crate::metrology::BalancingReport>,
    gdt_metrology: Option<crate::metrology::BrepMetrologyReport>,
) -> EngineeringVerificationReport {
    let passed_count = checks
        .iter()
        .filter(|c| c.status == CheckStatus::Pass)
        .count();
    let warn_count = checks
        .iter()
        .filter(|c| c.status == CheckStatus::Warn)
        .count();
    let not_verified_count = checks
        .iter()
        .filter(|c| c.status == CheckStatus::NotVerified)
        .count();
    let failed_count = checks
        .iter()
        .filter(|c| c.status == CheckStatus::Fail)
        .count();
    let verdict = if failed_count > 0 {
        CheckStatus::Fail
    } else if not_verified_count > 0 || checks.is_empty() {
        CheckStatus::NotVerified
    } else if warn_count > 0 {
        CheckStatus::Warn
    } else {
        CheckStatus::Pass
    };
    let overall_verdict = OverallEngineeringVerdict::evaluate(verdict, None, None, None);
    let overall_passed = overall_verdict.is_pass();
    let cert_payload = serde_json::json!({
        "hainbuch_version": env!("CARGO_PKG_VERSION"),
        "model_fingerprint_sha256": &fingerprint,
        "material": doc.material,
        "material_status": effective_material_status,
        "linked_source_drift_detected": linked_source_audit.as_ref().is_some_and(|a| a.drift_detected),
        "linked_source_live_sha256": linked_source_audit.as_ref().and_then(|a| a.detected_live_source_sha256.as_deref()),
        "spec": spec,
        "verdict": verdict,
        "overall_verdict": overall_verdict,
        "checks": checks.iter().map(|c| (&c.category, &c.name, c.status, &c.actual, &c.expected)).collect::<Vec<_>>(),
    });
    let verification_certificate_sha256 =
        crate::drawing::sha256_hex(cert_payload.to_string().as_bytes());
    let total_manufacturing_gdt_count = gdt_metrology
        .as_ref()
        .map_or(doc.pmi_gdt.len(), |g| g.annotated_model_pmi_count);
    EngineeringVerificationReport {
        part_name: doc.name.clone(),
        verdict,
        overall_verdict,
        overall_passed,
        passed_count,
        warn_count,
        not_verified_count,
        failed_count,
        model_fingerprint_sha256: fingerprint,
        verification_certificate_sha256,
        volume_mm3,
        surface_area_mm2,
        mass_kg,
        bbox_size_mm,
        face_count,
        edge_count,
        checks,
        remediation_hints,
        mesh_quality,
        inertia_kg_mm2,
        balancing_report,
        gdt_metrology,
        pmi_verification_scope: PmiVerificationScope::ModelAndDrawingAnnotations,
        drawing_only_gdt_count: 0,
        unverified_drawing_only_gdt_count: 0,
        total_manufacturing_gdt_count,
        drawing_release_allowed: overall_passed,
        material_status: effective_material_status,
        verified_mass_kg,
        linked_source_audit,
    }
}

fn default_material() -> MaterialKind {
    MaterialKind::AlloySteel42CrMo4
}

/// Structured mechanical engineering requirements fed into [`plan_engineering_design`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DesignRequirements {
    pub part_name: String,
    /// `"flange"`, `"shaft"`, `"bracket"`, `"housing"`, `"enclosure"`, or `"custom"`.
    pub part_type: String,
    #[serde(default = "default_material")]
    pub material: MaterialKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub outer_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bore_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub length_or_thickness_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_thickness_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bolt_count: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bolt_circle_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bolt_hole_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fit_hole_zone: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fit_shaft_zone: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_mass_kg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axial_load_n: Option<f64>,
    #[serde(default = "default_min_sf")]
    pub target_safety_factor: f64,
}

const MAX_ENGINEERING_DIM_MM: f64 = 100_000.0;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EngineeringDesignPlan {
    pub part_name: String,
    pub part_type: String,
    pub ready_to_model: bool,
    pub missing_specifications: Vec<String>,
    pub specification_conflicts: Vec<String>,
    /// Strictly user-supplied & range-validated engineering dimensions (never includes fallbacks).
    pub approved_parameters: std::collections::BTreeMap<String, f64>,
    /// Deterministically derived engineering metrics computed from approved inputs (mass, volume, ISO 286).
    pub derived_parameters: std::collections::BTreeMap<String, f64>,
    /// Provisional suggestions for missing parameters (must be explicitly approved before manufacturing).
    pub suggested_defaults: std::collections::BTreeMap<String, f64>,
    /// Combined approved + derived parameters (strictly excludes unapproved provisional suggestions).
    pub computed_parameters: std::collections::BTreeMap<String, f64>,
    pub modeling_steps: Vec<String>,
    pub verification_spec: EngineeringSpec,
}

/// Shared strict validator for required positive engineering dimensions (`[min_mm, max_mm]`).
/// Returns `Some(valid_value)` only when user-supplied and physically valid; otherwise records
/// either a missing specification (with a provisional entry in `suggested`) or a conflict.
#[allow(clippy::too_many_arguments)]
fn validate_required_dim(
    param_key: &str,
    label: &str,
    raw: Option<f64>,
    min_mm: f64,
    max_mm: f64,
    suggested_fallback: f64,
    approved: &mut std::collections::BTreeMap<String, f64>,
    suggested: &mut std::collections::BTreeMap<String, f64>,
    missing: &mut Vec<String>,
    conflicts: &mut Vec<String>,
) -> Option<f64> {
    match raw {
        Some(v) if v.is_finite() && v >= min_mm && v <= max_mm => {
            approved.insert(param_key.into(), v);
            Some(v)
        }
        Some(v) => {
            conflicts.push(format!(
                "{param_key} ({v}) must be finite and within [{min_mm}, {max_mm}] mm"
            ));
            None
        }
        None => {
            missing.push(format!("{param_key} ({label})"));
            suggested.insert(param_key.into(), suggested_fallback);
            None
        }
    }
}

/// Shared strict validator for optional engineering dimensions with a standard-derived default.
#[allow(clippy::too_many_arguments)]
fn validate_optional_dim(
    param_key: &str,
    raw: Option<f64>,
    min_mm: f64,
    max_mm: f64,
    default_val: f64,
    approved: &mut std::collections::BTreeMap<String, f64>,
    derived: &mut std::collections::BTreeMap<String, f64>,
    conflicts: &mut Vec<String>,
) -> Option<f64> {
    match raw {
        Some(v) if v.is_finite() && v >= min_mm && v <= max_mm => {
            approved.insert(param_key.into(), v);
            Some(v)
        }
        Some(v) => {
            conflicts.push(format!(
                "{param_key} ({v}) must be finite and within [{min_mm}, {max_mm}] mm"
            ));
            None
        }
        None => {
            derived.insert(param_key.into(), default_val);
            Some(default_val)
        }
    }
}

/// Deterministically validates mechanical design requirements, flags missing or conflicting
/// parameters, separates user-approved vs standard-derived vs suggested dimensions, and
/// emits a concrete modeling plan + matching [`EngineeringSpec`] for `verify_part_engineering`.
pub fn plan_engineering_design(req: &DesignRequirements) -> EngineeringDesignPlan {
    let ptype = req.part_type.trim().to_ascii_lowercase();
    let mut missing = Vec::new();
    let mut conflicts = Vec::new();
    let mut approved = std::collections::BTreeMap::new();
    let mut derived = std::collections::BTreeMap::new();
    let mut suggested = std::collections::BTreeMap::new();
    let mut steps = Vec::new();

    if req.part_name.trim().is_empty() {
        missing.push("part_name is required".into());
    }
    if !req.target_safety_factor.is_finite() || req.target_safety_factor < 1.0 {
        conflicts.push("target_safety_factor must be finite and >= 1.0".into());
    }
    let validated_max_mass = match req.max_mass_kg {
        Some(m) if m.is_finite() && m > 0.0 && m <= 1_000_000.0 => Some(m),
        Some(m) => {
            conflicts.push(format!(
                "max_mass_kg ({m}) must be finite and strictly positive"
            ));
            None
        }
        None => None,
    };

    let mut spec = EngineeringSpec {
        max_mass_kg: validated_max_mass,
        verify_step_roundtrip: true,
        ..EngineeringSpec::default()
    };

    match ptype.as_str() {
        "flange" => {
            let od_opt = validate_required_dim(
                "outer_dia_mm",
                "flange outside diameter in mm",
                req.outer_dia_mm,
                5.0,
                MAX_ENGINEERING_DIM_MM,
                110.0,
                &mut approved,
                &mut suggested,
                &mut missing,
                &mut conflicts,
            );
            let id_opt = validate_required_dim(
                "bore_dia_mm",
                "central bore diameter in mm",
                req.bore_dia_mm,
                0.5,
                MAX_ENGINEERING_DIM_MM,
                40.0,
                &mut approved,
                &mut suggested,
                &mut missing,
                &mut conflicts,
            );
            let t_opt = validate_required_dim(
                "thickness_mm",
                "flange thickness in mm",
                req.length_or_thickness_mm,
                2.0,
                MAX_ENGINEERING_DIM_MM,
                18.0,
                &mut approved,
                &mut suggested,
                &mut missing,
                &mut conflicts,
            );
            if let (Some(od), Some(id), Some(t)) = (od_opt, id_opt, t_opt) {
                if id >= od - 6.0 {
                    conflicts.push(format!(
                        "bore_dia_mm ({id:.1}) must leave at least 3 mm radial wall inside outer_dia_mm ({od:.1})"
                    ));
                }
                let n_bolts = match req.bolt_count {
                    Some(n) if n <= 128 => {
                        approved.insert("bolt_count".into(), n as f64);
                        n
                    }
                    Some(n) => {
                        conflicts.push(format!("bolt_count ({n}) exceeds maximum 128"));
                        0
                    }
                    None => {
                        derived.insert("bolt_count".into(), 6.0);
                        6
                    }
                };
                let bcd_opt = validate_optional_dim(
                    "bolt_circle_dia_mm",
                    req.bolt_circle_dia_mm,
                    1.0,
                    MAX_ENGINEERING_DIM_MM,
                    (od + id) * 0.5,
                    &mut approved,
                    &mut derived,
                    &mut conflicts,
                );
                let bolt_d_opt = validate_optional_dim(
                    "bolt_hole_dia_mm",
                    req.bolt_hole_dia_mm,
                    0.5,
                    MAX_ENGINEERING_DIM_MM,
                    9.0,
                    &mut approved,
                    &mut derived,
                    &mut conflicts,
                );
                if let (Some(bcd), Some(bolt_d)) = (bcd_opt, bolt_d_opt) {
                    if n_bolts > 0 {
                        if bcd - bolt_d <= id + 2.0 || bcd + bolt_d >= od - 2.0 {
                            conflicts.push(format!(
                                "bolt_circle_dia_mm ({bcd:.1}) + bolt_hole_dia_mm ({bolt_d:.1}) violates >= 2 mm edge distance to bore ({id:.1}) or OD ({od:.1})"
                            ));
                        }
                        let pitch = std::f64::consts::PI * bcd / (n_bolts as f64);
                        if pitch <= bolt_d * 1.6 {
                            conflicts.push(format!(
                                "{n_bolts} bolts of Ø{bolt_d:.1} on BCD {bcd:.1} mm have insufficient hole-to-hole web (pitch {pitch:.1} mm)"
                            ));
                        }
                    }
                    let est_vol = std::f64::consts::FRAC_PI_4 * (od * od - id * id) * t
                        - (n_bolts as f64) * std::f64::consts::FRAC_PI_4 * bolt_d * bolt_d * t;
                    derived.insert("estimated_volume_mm3".into(), est_vol.max(0.0));
                    derived.insert(
                        "estimated_mass_kg".into(),
                        est_vol.max(0.0) * req.material.density_g_cm3() * 1e-6,
                    );
                    if conflicts.is_empty() && est_vol > 0.0 {
                        spec.target_volume_mm3 = Some(est_vol);
                        spec.volume_tolerance_pct = 5.0;
                        spec.expected_bbox_size_mm = Some([od, t, od]);
                        spec.bbox_tolerance_mm = 1.0;
                    }
                    steps.push(format!(
                        "1. Create base sketch on Top plane: concentric outer circle Ø{od:.1} mm and central bore Ø{id:.1} mm"
                    ));
                    steps.push(format!(
                        "2. ExtrudeBoss by {t:.1} mm to form the parametric flange disc"
                    ));
                    if n_bolts > 0 {
                        steps.push(format!(
                            "3. Add CircularHolePattern: {n_bolts}x Ø{bolt_d:.1} mm through-holes on BCD Ø{bcd:.1} mm"
                        ));
                    }
                    steps.push("4. Inspect edges via cad_inspect_topology and apply protective 1.0 mm chamfers on bore/OD".into());
                    steps.push("5. Run cad_verify_engineering with verification_spec and cad_generate_drawing (ISO A3/A4)".into());
                }
            }
        }
        "shaft" => {
            let d_opt = validate_required_dim(
                "nominal_dia_mm",
                "nominal shaft diameter in mm",
                req.outer_dia_mm,
                2.0,
                MAX_ENGINEERING_DIM_MM,
                30.0,
                &mut approved,
                &mut suggested,
                &mut missing,
                &mut conflicts,
            );
            let len_opt = validate_required_dim(
                "total_length_mm",
                "total shaft length in mm",
                req.length_or_thickness_mm,
                5.0,
                MAX_ENGINEERING_DIM_MM,
                120.0,
                &mut approved,
                &mut suggested,
                &mut missing,
                &mut conflicts,
            );
            if let (Some(d), Some(len)) = (d_opt, len_opt) {
                let est_vol = std::f64::consts::FRAC_PI_4 * d * d * len;
                derived.insert("estimated_volume_mm3".into(), est_vol);
                derived.insert(
                    "estimated_mass_kg".into(),
                    est_vol * req.material.density_g_cm3() * 1e-6,
                );
                if conflicts.is_empty() {
                    spec.min_volume_mm3 = Some(est_vol * 0.25);
                    spec.max_volume_mm3 = Some(est_vol * 1.15);
                }
                steps.push(format!(
                    "1. Sketch half-profile of stepped shaft (max Ø{d:.1} mm, total length {len:.1} mm) on Front plane"
                ));
                steps.push("2. RevolveBoss 360 deg around shaft axis".into());
                steps.push(
                    "3. Apply shoulder fillets (R >= 1.0 mm) and lead-in chamfers (1x45 deg)"
                        .into(),
                );
                steps.push(
                    "4. Verify ISO 286 bearing seat fit and run cad_verify_engineering".into(),
                );
            }
        }
        "bracket" => {
            let w_opt = validate_required_dim(
                "base_width_mm",
                "sheet-metal base width in mm",
                req.width_mm,
                5.0,
                MAX_ENGINEERING_DIM_MM,
                80.0,
                &mut approved,
                &mut suggested,
                &mut missing,
                &mut conflicts,
            );
            let d_opt = validate_required_dim(
                "base_depth_mm",
                "sheet-metal base depth in mm",
                req.depth_mm,
                5.0,
                MAX_ENGINEERING_DIM_MM,
                50.0,
                &mut approved,
                &mut suggested,
                &mut missing,
                &mut conflicts,
            );
            let t_opt = validate_optional_dim(
                "sheet_thickness_mm",
                req.wall_thickness_mm,
                0.5,
                25.0,
                2.0,
                &mut approved,
                &mut derived,
                &mut conflicts,
            );
            if let (Some(w), Some(d), Some(t)) = (w_opt, d_opt, t_opt) {
                let bend_r = (t * 1.2).max(1.5);
                derived.insert("recommended_bend_radius_mm".into(), bend_r);
                derived.insert("recommended_k_factor".into(), 0.44);
                spec.min_wall_thickness_mm = t.min(1.0);
                steps.push(format!(
                    "1. Create DIN 6935 SheetMetal part ({w:.1} x {d:.1} mm, t={t:.2} mm, R={bend_r:.2} mm, K=0.44) via cad_sheet_metal"
                ));
                steps.push(
                    "2. Add mounting flanges and fastener holes respecting >= 2*t bend clearance"
                        .into(),
                );
                steps.push("3. Export 2D FlatPattern Laser-DXF and verify bent 3D solid via cad_verify_engineering".into());
            }
        }
        "enclosure" | "housing" => {
            let w_opt = validate_required_dim(
                "width_mm",
                "housing X width in mm",
                req.width_mm,
                5.0,
                MAX_ENGINEERING_DIM_MM,
                100.0,
                &mut approved,
                &mut suggested,
                &mut missing,
                &mut conflicts,
            );
            let d_opt = validate_required_dim(
                "depth_mm",
                "housing Z depth in mm",
                req.depth_mm,
                5.0,
                MAX_ENGINEERING_DIM_MM,
                80.0,
                &mut approved,
                &mut suggested,
                &mut missing,
                &mut conflicts,
            );
            let h_opt = validate_required_dim(
                "height_mm",
                "housing Y height in mm",
                req.length_or_thickness_mm,
                5.0,
                MAX_ENGINEERING_DIM_MM,
                50.0,
                &mut approved,
                &mut suggested,
                &mut missing,
                &mut conflicts,
            );
            let wall_opt = validate_optional_dim(
                "wall_thickness_mm",
                req.wall_thickness_mm,
                0.8,
                500.0,
                3.0,
                &mut approved,
                &mut derived,
                &mut conflicts,
            );
            if let (Some(w), Some(d), Some(h), Some(wall)) = (w_opt, d_opt, h_opt, wall_opt) {
                if wall * 2.0 >= w.min(d).min(h) {
                    conflicts
                        .push("wall_thickness_mm exceeds half of minimum housing dimension".into());
                } else {
                    spec.expected_bbox_size_mm = Some([w, h, d]);
                    spec.bbox_tolerance_mm = 1.0;
                    spec.min_wall_thickness_mm = wall.min(1.5);
                }
                steps.push(format!(
                    "1. Sketch {w:.1} x {d:.1} mm footprint on Top plane and ExtrudeBoss by {h:.1} mm"
                ));
                steps.push(format!(
                    "2. Fillet vertical edges (R > {wall:.1} mm) BEFORE shelling to keep inner offset fillets smooth"
                ));
                steps.push(format!(
                    "3. Inspect top face via cad_inspect_topology and apply Shell (thickness={wall:.1} mm)"
                ));
                steps.push("4. Run cad_verify_engineering and cad_dfm_check".into());
            }
        }
        _ => {
            steps.push("1. Define primary datum sketch on an explicit standard plane".into());
            steps.push("2. Build parametric base solid and secondary features using cad_inspect_topology for all face/edge references".into());
            steps.push(
                "3. Run cad_verify_engineering (with verify_step_roundtrip: true) before exporting"
                    .into(),
            );
        }
    }

    // Attach optional ISO 286 fit check if both zones & a valid nominal diameter are supplied
    if let (Some(hz), Some(sz)) = (&req.fit_hole_zone, &req.fit_shaft_zone) {
        let nom_opt = req
            .bore_dia_mm
            .or(req.outer_dia_mm)
            .filter(|v| v.is_finite() && *v > 0.0);
        if let Some(nom) = nom_opt {
            match evaluate_fit_pair(nom, hz, sz) {
                Ok(fit) => {
                    derived.insert(
                        "iso286_min_clearance_um".into(),
                        fit.min_clearance_mm * 1000.0,
                    );
                    derived.insert(
                        "iso286_max_clearance_um".into(),
                        fit.max_clearance_mm * 1000.0,
                    );
                    spec.iso286_fit = Some(Iso286FitRequirement {
                        nominal_dia_mm: nom,
                        hole_zone: hz.clone(),
                        shaft_zone: sz.clone(),
                        expected_fit_kind: None,
                    });
                }
                Err(e) => conflicts.push(format!("Invalid ISO 286 fit ({hz}/{sz}): {e}")),
            }
        } else {
            missing.push("bore_dia_mm or outer_dia_mm required to evaluate ISO 286 fit".into());
        }
    }

    // Attach optional structural FEM requirement if axial_load_n is specified
    if let Some(load) = req.axial_load_n {
        if !load.is_finite() || load.abs() < 1e-6 {
            conflicts.push("axial_load_n must be finite and non-zero".into());
        } else {
            approved.insert("axial_load_n".into(), load);
            spec.fem_static = Some(FemStaticRequirement {
                fixed_side: BoundarySide::BottomY,
                load_side: BoundarySide::TopY,
                force_n: [0.0, -load.abs(), 0.0],
                min_safety_factor: req.target_safety_factor,
                max_displacement_mm: None,
                grid_resolution: 8,
            });
        }
    }

    // Combine ONLY approved + derived parameters (never provisional suggested_defaults!)
    let mut computed_parameters = approved.clone();
    for (k, v) in &derived {
        computed_parameters.entry(k.clone()).or_insert(*v);
    }

    EngineeringDesignPlan {
        part_name: req.part_name.clone(),
        part_type: ptype,
        ready_to_model: missing.is_empty() && conflicts.is_empty(),
        missing_specifications: missing,
        specification_conflicts: conflicts,
        approved_parameters: approved,
        derived_parameters: derived,
        suggested_defaults: suggested,
        computed_parameters,
        modeling_steps: steps,
        verification_spec: spec,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn verify_sample_flange_passes_all_deterministic_checks_including_step_roundtrip() {
        let doc = PartDocument::sample_hainbuch_flange();
        let spec = EngineeringSpec {
            min_volume_mm3: Some(10_000.0),
            max_volume_mm3: Some(500_000.0),
            verify_step_roundtrip: true,
            iso286_fit: Some(Iso286FitRequirement {
                nominal_dia_mm: 34.0,
                hole_zone: "H7".into(),
                shaft_zone: "g6".into(),
                expected_fit_kind: Some("clearance".into()),
            }),
            ..EngineeringSpec::default()
        };
        let rep = verify_part_engineering(&doc, &spec, 0.3);
        assert_eq!(
            rep.verdict,
            CheckStatus::Pass,
            "Sample flange failed verification: {:?}",
            rep.checks
        );
        assert_eq!(rep.failed_count, 0);
        assert!(rep.volume_mm3 > 10_000.0);
        assert_eq!(rep.model_fingerprint_sha256.len(), 64);

        // Specifying a non-existent Ø40.0 mm fit on the Ø34/Ø64/Ø110 flange must FAIL verification
        let mismatch_spec = EngineeringSpec {
            iso286_fit: Some(Iso286FitRequirement {
                nominal_dia_mm: 40.0,
                hole_zone: "H7".into(),
                shaft_zone: "g6".into(),
                expected_fit_kind: Some("clearance".into()),
            }),
            ..EngineeringSpec::default()
        };
        let mismatch_rep = verify_part_engineering(&doc, &mismatch_spec, 0.3);
        assert_eq!(mismatch_rep.verdict, CheckStatus::Fail);
    }

    #[test]
    fn planner_detects_conflicts_and_emits_verifiable_flange_spec() {
        let bad = DesignRequirements {
            part_name: "BadFlange".into(),
            part_type: "flange".into(),
            material: MaterialKind::AlloySteel42CrMo4,
            outer_dia_mm: Some(80.0),
            bore_dia_mm: Some(78.0), // conflict: leaves < 3 mm radial wall
            length_or_thickness_mm: Some(16.0),
            width_mm: None,
            depth_mm: None,
            wall_thickness_mm: None,
            bolt_count: Some(8),
            bolt_circle_dia_mm: Some(79.0),
            bolt_hole_dia_mm: Some(9.0),
            fit_hole_zone: Some("H7".into()),
            fit_shaft_zone: Some("g6".into()),
            max_mass_kg: None,
            axial_load_n: None,
            target_safety_factor: 2.0,
        };
        let bad_plan = plan_engineering_design(&bad);
        assert!(!bad_plan.ready_to_model);
        assert!(!bad_plan.specification_conflicts.is_empty());

        let good = DesignRequirements {
            part_name: "Flange_DN110".into(),
            part_type: "flange".into(),
            material: MaterialKind::AlloySteel42CrMo4,
            outer_dia_mm: Some(110.0),
            bore_dia_mm: Some(40.0),
            length_or_thickness_mm: Some(18.0),
            width_mm: None,
            depth_mm: None,
            wall_thickness_mm: None,
            bolt_count: Some(6),
            bolt_circle_dia_mm: Some(84.0),
            bolt_hole_dia_mm: Some(9.0),
            fit_hole_zone: Some("H7".into()),
            fit_shaft_zone: Some("g6".into()),
            max_mass_kg: Some(2.0),
            axial_load_n: Some(5_000.0),
            target_safety_factor: 2.0,
        };
        let good_plan = plan_engineering_design(&good);
        assert!(good_plan.ready_to_model, "{:?}", good_plan);
        assert!(good_plan.verification_spec.target_volume_mm3.is_some());
        assert!(good_plan.verification_spec.iso286_fit.is_some());
        assert!(good_plan.verification_spec.fem_static.is_some());
    }

    #[test]
    fn planner_rejects_nan_negative_dims_and_separates_approved_vs_suggested() {
        // 1. Bracket with NaN width & negative depth must produce conflicts and zero approved params
        let bad_bracket = DesignRequirements {
            part_name: "BadBracket".into(),
            part_type: "bracket".into(),
            material: MaterialKind::Aluminum6061,
            outer_dia_mm: None,
            bore_dia_mm: None,
            length_or_thickness_mm: None,
            width_mm: Some(f64::NAN),
            depth_mm: Some(-25.0),
            wall_thickness_mm: Some(f64::INFINITY),
            bolt_count: None,
            bolt_circle_dia_mm: None,
            bolt_hole_dia_mm: None,
            fit_hole_zone: None,
            fit_shaft_zone: None,
            max_mass_kg: Some(-1.0),
            axial_load_n: None,
            target_safety_factor: 1.5,
        };
        let bplan = plan_engineering_design(&bad_bracket);
        assert!(!bplan.ready_to_model);
        assert!(bplan.specification_conflicts.len() >= 4);
        assert!(bplan.approved_parameters.is_empty());
        assert!(!bplan.computed_parameters.contains_key("base_width_mm"));

        // 2. Housing with missing dimensions: suggestions MUST live ONLY in suggested_defaults,
        // NEVER in approved_parameters or computed_parameters!
        let incomplete_housing = DesignRequirements {
            part_name: "PartialHousing".into(),
            part_type: "housing".into(),
            material: MaterialKind::Aluminum6061,
            outer_dia_mm: None,
            bore_dia_mm: None,
            length_or_thickness_mm: None,
            width_mm: Some(120.0),
            depth_mm: None,
            wall_thickness_mm: None,
            bolt_count: None,
            bolt_circle_dia_mm: None,
            bolt_hole_dia_mm: None,
            fit_hole_zone: None,
            fit_shaft_zone: None,
            max_mass_kg: None,
            axial_load_n: None,
            target_safety_factor: 1.5,
        };
        let hplan = plan_engineering_design(&incomplete_housing);
        assert!(!hplan.ready_to_model);
        assert_eq!(hplan.approved_parameters.get("width_mm"), Some(&120.0));
        assert!(!hplan.approved_parameters.contains_key("depth_mm"));
        assert!(!hplan.computed_parameters.contains_key("depth_mm"));
        assert_eq!(hplan.suggested_defaults.get("depth_mm"), Some(&80.0));
        assert_eq!(hplan.suggested_defaults.get("height_mm"), Some(&50.0));
        assert!(hplan.verification_spec.expected_bbox_size_mm.is_none());
    }

    #[test]
    fn fem_resolution_clamping_is_explicitly_disclosed_in_verification_report() {
        let mut doc = PartDocument::empty("ClampTestBlock");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(-10.0, -10.0, 20.0, 20.0, false);
        let sk_id = doc.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Ext",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        // Request grid_resolution = 2 (below min 4) -> clamped to 4 and explicitly disclosed as WARN
        let spec = EngineeringSpec {
            fem_static: Some(FemStaticRequirement {
                fixed_side: BoundarySide::BottomY,
                load_side: BoundarySide::TopY,
                force_n: [0.0, -1000.0, 0.0],
                min_safety_factor: 2.0,
                max_displacement_mm: None,
                grid_resolution: 2,
            }),
            ..EngineeringSpec::default()
        };
        let rep = verify_part_engineering(&doc, &spec, 0.3);
        let fem_chk = rep
            .checks
            .iter()
            .find(|c| c.category == "FEM Static")
            .expect("FEM Static check");
        assert_eq!(fem_chk.status, CheckStatus::Warn);
        assert!(
            fem_chk.detail.contains("clamped from 2"),
            "Expected clamp disclosure in detail: {}",
            fem_chk.detail
        );
        assert!(rep.remediation_hints.iter().any(|h| h.contains("clamped")));
    }

    #[test]
    fn verify_reports_mesh_quality_inertia_balancing_and_pmi_gdt() {
        // 1. Symmetric axisymmetric flange rotor (OD Ø100, bore Ø40, 6x Ø9 on BCD Ø72)
        let mut doc = PartDocument::empty("BalancedFlangeRotor");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_circle(0.0, 0.0, 50.0, false);
        sk.add_circle(0.0, 0.0, 20.0, false);
        let sk_id = doc.push_feature(
            "FlangeSk",
            FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "FlangeBody",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 24.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "BoltCircle",
            FeatureKind::CircularHolePattern {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 24.0),
                bolt_circle_dia_mm: 72.0,
                hole_dia_mm: 9.0,
                count: 6,
                start_angle_deg: 0.0,
                depth_mm: 24.0,
                through_all: true,
            },
        );
        doc.pmi_datums.push(crate::drawing::DatumTag {
            letter: "A".into(),
            x_mm: 0.0,
            y_mm: 0.0,
            ..Default::default()
        });
        doc.pmi_gdt.push(crate::drawing::GdtCallout {
            symbol: crate::drawing::GdtSymbol::Runout,
            tolerance_mm: 0.02,
            datum: "A".into(),
            note: "Zentralbohrung".into(),
            ..Default::default()
        });
        doc.pmi_gdt.push(crate::drawing::GdtCallout {
            symbol: crate::drawing::GdtSymbol::Flatness,
            tolerance_mm: 0.01,
            datum: String::new(),
            note: "Anlageflaeche".into(),
            ..Default::default()
        });

        let spec = EngineeringSpec {
            balancing_rpm: Some(6_000.0),
            target_balancing_grade: Some(crate::metrology::Iso1940Grade::G2_5),
            verify_pmi_gdt: true,
            ..EngineeringSpec::default()
        };
        let rep = verify_part_engineering(&doc, &spec, 0.25);
        assert_eq!(rep.verdict, CheckStatus::Pass, "{:?}", rep.checks);

        let mq = rep.mesh_quality.as_ref().expect("mesh_quality populated");
        assert!(mq.watertight);
        let inertia = rep
            .inertia_kg_mm2
            .as_ref()
            .expect("inertia_kg_mm2 populated");
        assert!(inertia.valid);
        assert!(inertia.iyy > 0.0);
        let bal = rep
            .balancing_report
            .as_ref()
            .expect("balancing_report populated");
        assert!(bal.passed);
        assert!(bal.eccentricity_um < 5.0);
        let gdt = rep.gdt_metrology.as_ref().expect("gdt_metrology populated");
        assert!(gdt.overall_passed);
        assert_eq!(gdt.gdt_checks.len(), 2);

        // Verify JSON round-trip compatibility
        let json = serde_json::to_string(&rep).expect("serialize report");
        let parsed: EngineeringVerificationReport =
            serde_json::from_str(&json).expect("deserialize report");
        assert_eq!(parsed.verdict, CheckStatus::Pass);
        assert!(parsed.balancing_report.is_some());
        assert!(parsed.mesh_quality.is_some());

        // Now create an intentionally eccentric rotor (+0.5 mm offset) and verify both
        // ISO 1940-1 balancing and ISO 1101 Runout catch the defect as FAIL!
        let mut ecc_doc = PartDocument::empty("EccentricRotor");
        let mut sk1 = hainbuch_sketch::Sketch2D::new();
        sk1.add_circle(0.0, 0.0, 40.0, false);
        let s1 = ecc_doc.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        ecc_doc.push_feature(
            "Base",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 25.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut sk2 = hainbuch_sketch::Sketch2D::new();
        sk2.add_circle(0.5, 0.0, 20.0, false);
        let s2 = ecc_doc.push_feature(
            "BossSk",
            FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 25.0),
                plane_feature_id: None,
                sketch: sk2,
            },
        );
        ecc_doc.push_feature(
            "EccBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: s2,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        ecc_doc.pmi_gdt.push(crate::drawing::GdtCallout {
            symbol: crate::drawing::GdtSymbol::Runout,
            tolerance_mm: 0.05,
            datum: "A".into(),
            note: "Zapfen Ø40".into(),
            ..Default::default()
        });
        let ecc_rep = verify_part_engineering(&ecc_doc, &spec, 0.2);
        assert_eq!(ecc_rep.verdict, CheckStatus::Fail);
        assert!(
            ecc_rep
                .checks
                .iter()
                .any(|c| c.category == "Balancing" && c.status == CheckStatus::Fail),
            "{:?}",
            ecc_rep.checks
        );
        assert!(
            ecc_rep
                .checks
                .iter()
                .any(|c| c.category == "GD&T" && c.status == CheckStatus::Fail),
            "{:?}",
            ecc_rep.checks
        );

        // 3. Unverifiable GD&T (bore hint on solid shaft with NO bore) and invalid rpm = 0
        //    must propagate CheckStatus::NotVerified all the way to report.verdict!
        let mut nv_doc = PartDocument::empty("SolidShaftNoBore");
        let mut sk_nv = hainbuch_sketch::Sketch2D::new();
        sk_nv.add_circle(0.0, 0.0, 30.0, false);
        let s_nv = nv_doc.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_nv,
            },
        );
        nv_doc.push_feature(
            "Shaft",
            FeatureKind::ExtrudeBoss {
                sketch_id: s_nv,
                depth_mm: 50.0,
                symmetric: false,
                reverse: false,
            },
        );
        nv_doc.pmi_gdt.push(crate::drawing::GdtCallout {
            symbol: crate::drawing::GdtSymbol::Runout,
            tolerance_mm: 0.02,
            datum: "A".into(),
            note: "Zentralbohrung Ø20".into(),
            ..Default::default()
        });
        let nv_spec = EngineeringSpec {
            balancing_rpm: Some(0.0),
            verify_pmi_gdt: true,
            ..EngineeringSpec::default()
        };
        let nv_rep = verify_part_engineering(&nv_doc, &nv_spec, 0.15);
        assert_eq!(
            nv_rep.verdict,
            CheckStatus::NotVerified,
            "Unverifiable checks without hard failures must yield CheckStatus::NotVerified: {:?}",
            nv_rep.checks
        );
        assert!(nv_rep.not_verified_count >= 2);
        assert_eq!(nv_rep.failed_count, 0);
        assert_eq!(
            serde_json::to_value(nv_rep.verdict).unwrap(),
            serde_json::json!("NOT_VERIFIED")
        );
    }

    #[test]
    fn dfm_verdict_summary_decouples_blocking_fail_from_advisory_score_and_grade() {
        // Reproduces DN110 with min_wall=4.0 mm & t_min=3.12606 mm and advisory score 85 / grade B:
        // blocking wall-thickness failure MUST yield FAIL regardless of advisory score 85/B!
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.2);
        let solid = out.solid.as_ref().expect("dn110 solid");
        let wt = crate::wall_thickness::analyze_wall_thickness_with_brep(solid, &out.mesh, 4.0);
        assert_eq!(wt.status, crate::wall_thickness::WallThicknessStatus::Fail);
        assert!(wt.min_thickness_mm < 4.0);

        let dfm_fail = DfmVerdictSummary::evaluate_with_wall_thickness(
            85,
            Some(&wt),
            Vec::new(),
            Vec::new(),
            1,
        );
        assert_eq!(dfm_fail.overall_verdict, OverallEngineeringVerdict::Fail);
        assert!(!dfm_fail.passed);
        assert!(dfm_fail.blocking_failed);
        assert_eq!(dfm_fail.blocking_reasons.len(), 1);
        assert_eq!(dfm_fail.advisory_score, 85);
        assert_eq!(dfm_fail.advisory_grade, "B");
        assert!(dfm_fail.score_is_advisory_only);
        assert!(dfm_fail.summary.contains("FAIL"));
        assert!(dfm_fail.summary.contains("non-gating"));

        // Unverified wall thickness without hard fail -> NotVerified
        let mut wt_nv = wt.clone();
        wt_nv.status = crate::wall_thickness::WallThicknessStatus::NotVerified;
        wt_nv.passed = false;
        let dfm_nv = DfmVerdictSummary::evaluate_with_wall_thickness(
            92,
            Some(&wt_nv),
            Vec::new(),
            Vec::new(),
            0,
        );
        assert_eq!(
            dfm_nv.overall_verdict,
            OverallEngineeringVerdict::NotVerified
        );
        assert!(!dfm_nv.passed);
        assert!(!dfm_nv.blocking_failed);
        assert_eq!(dfm_nv.not_verified_reasons.len(), 1);
        assert!(dfm_nv.score_is_advisory_only);

        // Passing wall thickness (min_wall = 1.0 mm) with 0 blocking issues -> Pass
        let wt_ok = crate::wall_thickness::analyze_wall_thickness_with_brep(solid, &out.mesh, 1.0);
        assert_eq!(
            wt_ok.status,
            crate::wall_thickness::WallThicknessStatus::Pass
        );
        let dfm_pass = DfmVerdictSummary::evaluate_with_wall_thickness(
            96,
            Some(&wt_ok),
            Vec::new(),
            Vec::new(),
            0,
        );
        assert_eq!(dfm_pass.overall_verdict, OverallEngineeringVerdict::Pass);
        assert!(dfm_pass.passed);
        assert!(!dfm_pass.blocking_failed);
        assert!(dfm_pass.score_is_advisory_only);
    }

    #[test]
    fn drawing_only_gdt_gate_enforces_scope_without_mutating_model_pmi() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        // Author 4 persistent Model-PMI callouts matching the DN110 4-PMI + 1-DrawingOnly audit scenario
        doc.pmi_datums.push(crate::drawing::DatumTag {
            letter: "A".into(),
            x_mm: 0.0,
            y_mm: 0.0,
            ..Default::default()
        });
        for (sym, tol, datum, note) in [
            (
                crate::drawing::GdtSymbol::Runout,
                0.05,
                "A",
                "Zentralbohrung",
            ),
            (
                crate::drawing::GdtSymbol::Flatness,
                0.02,
                "",
                "Anlageflaeche",
            ),
            (
                crate::drawing::GdtSymbol::Circularity,
                0.03,
                "",
                "Aussendurchmesser",
            ),
            (
                crate::drawing::GdtSymbol::Concentricity,
                0.05,
                "A",
                "Spannnabe",
            ),
        ] {
            doc.pmi_gdt.push(crate::drawing::GdtCallout {
                symbol: sym,
                tolerance_mm: tol,
                datum: datum.into(),
                note: note.into(),
                ..Default::default()
            });
        }
        let initial_model_pmi_count = doc.pmi_gdt.len();
        assert_eq!(
            initial_model_pmi_count, 4,
            "Test DN110 document carries 4 persistent Model-PMI callouts"
        );
        let spec = EngineeringSpec {
            verify_pmi_gdt: true,
            ..EngineeringSpec::default()
        };

        // 1. Zero DrawingOnly callouts -> existing PASS behavior & drawing_release_allowed == true
        let mut rep_zero = verify_part_engineering(&doc, &spec, 0.2);
        assert_eq!(rep_zero.overall_verdict, OverallEngineeringVerdict::Pass);
        let ov0 = rep_zero.apply_drawing_only_gdt_gate(
            0,
            PmiVerificationScope::ModelAndDrawingAnnotations,
            true,
        );
        assert_eq!(ov0, OverallEngineeringVerdict::Pass);
        assert!(rep_zero.overall_passed);
        assert!(rep_zero.drawing_release_allowed);
        assert_eq!(rep_zero.drawing_only_gdt_count, 0);
        assert_eq!(rep_zero.unverified_drawing_only_gdt_count, 0);
        assert_eq!(rep_zero.total_manufacturing_gdt_count, 4);

        // 2. 4 Model-PMI + 1 DrawingOnly under default ModelAndDrawingAnnotations -> NOT_VERIFIED
        let mut rep_default = verify_part_engineering(&doc, &spec, 0.2);
        let ov_def = rep_default.apply_drawing_only_gdt_gate(
            1,
            PmiVerificationScope::ModelAndDrawingAnnotations,
            true,
        );
        assert_eq!(ov_def, OverallEngineeringVerdict::NotVerified);
        assert_eq!(rep_default.verdict, CheckStatus::NotVerified);
        assert_eq!(
            rep_default.overall_verdict,
            OverallEngineeringVerdict::NotVerified
        );
        assert!(!rep_default.overall_passed);
        assert!(!rep_default.drawing_release_allowed);
        assert_eq!(rep_default.drawing_only_gdt_count, 1);
        assert_eq!(rep_default.unverified_drawing_only_gdt_count, 1);
        assert_eq!(rep_default.total_manufacturing_gdt_count, 5);
        assert!(rep_default.not_verified_count >= 1);
        assert_eq!(
            doc.pmi_gdt.len(),
            4,
            "DrawingOnly gate must NEVER mutate doc.pmi_gdt"
        );

        // 3. 4 Model-PMI + 1 DrawingOnly under explicit ModelPmiOnlyConcept:
        //    Model-PMI concept verdict stays visible while drawing_release_allowed stays false!
        let mut rep_concept = verify_part_engineering(&doc, &spec, 0.2);
        let ov_concept = rep_concept.apply_drawing_only_gdt_gate(
            1,
            PmiVerificationScope::ModelPmiOnlyConcept,
            true,
        );
        assert_eq!(ov_concept, OverallEngineeringVerdict::Pass);
        assert!(!rep_concept.drawing_release_allowed);
        assert_eq!(rep_concept.drawing_only_gdt_count, 1);
        assert_eq!(rep_concept.unverified_drawing_only_gdt_count, 1);
        assert_eq!(rep_concept.total_manufacturing_gdt_count, 5);
        assert_eq!(
            rep_concept.pmi_verification_scope,
            PmiVerificationScope::ModelPmiOnlyConcept
        );
        // Verify apply_release_gates cannot overwrite drawing_release_allowed back to true
        let _ = rep_concept.apply_release_gates(Some(true), Some(true), Some(true));
        assert!(!rep_concept.drawing_release_allowed);
    }
}
