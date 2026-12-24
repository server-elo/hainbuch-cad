//! Engineering Evidence Graph — Strict Input Provenance, Dependency Invalidation & Release Gates.
//!
//! Every engineering calculation emits a typed [`EngineeringEvidence<T>`] bound to:
//! - exact cryptographic SHA-256 hashes of its inputs (`input_hash`) and active geometry (`model_hash`),
//! - explicit [`SolverIdentity`] (name, crate version, numerical/analytical method),
//! - explicit dependency edges (`dependencies: Vec<EvidenceId>`),
//! - quantitative [`UncertaintyBudget`] and documented [`ModelAssumption`]s,
//! - explicit [`ValidationLevel`] separating analytical estimates, numerical simulations,
//!   independently benchmarked solvers, and physically validated test-rig measurements,
//! - strict [`EvidenceStatus`] (`Valid`, `Stale`, `NotVerified`, `Failed`, `SolverError`).
//!
//! When a parameter, material, operating temperature, or geometry feature changes,
//! [`EngineeringEvidenceGraph::invalidate_changed_inputs`] propagates staleness ONLY through
//! transitively affected nodes, while [`EngineeringEvidenceGraph::refresh_incremental`] reuses
//! every unaffected `Valid` evidence node without recomputation.

use crate::clamping::{analyze_clamping_system, ClampingAnalysisReport, ClampingVerdict};
use crate::document::PartDocument;
use crate::drawing::{hmac_sha256_hex, sha256_hex};
use crate::engineering::{EngineeringScenario, ManufacturerSpecBinding, VerificationVerdict};
use crate::eval::RebuildOutput;
use crate::metrology::{
    compute_balancing_report, run_3d_tolerance_monte_carlo, BalancingReport, Iso1940Grade,
    MetrologyStatus, MonteCarlo3DConfig, MonteCarlo3DReport, Tolerance3DKind,
};
use crate::rotordynamics::{
    compute_campbell_diagram, CampbellConfig, CampbellReport, CampbellStatus,
};
use crate::wall_thickness::{
    analyze_wall_thickness_with_brep, WallThicknessReport, WallThicknessStatus,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// Cryptographic SHA-256 content hash for deterministic provenance tracking.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct ContentHash(pub String);

impl ContentHash {
    pub fn from_bytes(bytes: &[u8]) -> Self {
        Self(sha256_hex(bytes))
    }

    pub fn from_json<T: Serialize>(value: &T) -> Self {
        if let Ok(canon) = crate::cache::canonical_serde::to_canonical_value(value) {
            let mut out = String::new();
            crate::cache::write_canonical_json(&canon, &mut out);
            Self::from_bytes(out.as_bytes())
        } else {
            let bytes = serde_json::to_vec(value).unwrap_or_default();
            Self::from_bytes(&bytes)
        }
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

/// Stable hierarchical identifier for an evidence node inside an [`EngineeringEvidenceGraph`].
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct EvidenceId(pub String);

impl EvidenceId {
    pub fn new(id: impl Into<String>) -> Self {
        Self(id.into())
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

/// Identifies the exact solver/engine implementation, crate version, and OCCT kernel version
/// that produced an evidence node (bound into cache reuse & node `input_hash` provenance).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SolverIdentity {
    pub name: String,
    pub engine_version: String,
    /// OpenCASCADE B-Rep kernel version linked into this binary (e.g. `"7.8.1"` / `"7.9.3"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kernel_version: Option<String>,
    pub method: String,
}

impl SolverIdentity {
    pub fn current(name: impl Into<String>, method: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            engine_version: env!("CARGO_PKG_VERSION").into(),
            kernel_version: Some(hainbuch_kernel::occt_version().to_string()),
            method: method.into(),
        }
    }

    /// Deterministic SHA-256 fingerprint of solver name, engine version, OCCT kernel version, and method.
    pub fn fingerprint(&self) -> ContentHash {
        ContentHash::from_json(self)
    }
}

/// Quantified uncertainty budget attached to an engineering evidence record, strictly separating
/// immutable simulation/model uncertainty from calibrated physical test-rig measurement uncertainty
/// while tracking the GUM (JCGM 100:2008) combined RSS uncertainty.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UncertaintyBudget {
    /// Active expanded uncertainty (`model_uncertainty` while simulated; calibrated
    /// `measurement_uncertainty` once physically validated on the real part).
    pub expanded_uncertainty: Option<f64>,
    /// Immutable analytical/numerical simulation model uncertainty (NEVER overwritten by physical sign-off).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_uncertainty: Option<f64>,
    /// Physical unit of `model_uncertainty`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_unit: Option<String>,
    /// Calibrated physical test-rig measurement uncertainty ($k = 2$, 95% confidence).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub measurement_uncertainty: Option<f64>,
    /// Physical unit of `measurement_uncertainty`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub measurement_unit: Option<String>,
    /// GUM JCGM 100:2008 combined RSS uncertainty $\sqrt{u_{\text{model}}^2 + u_{\text{meas}}^2}$
    /// when both model and measurement uncertainties share compatible physical units.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub combined_rss_uncertainty: Option<f64>,
    pub unit: String,
    pub coverage_factor_k: f64,
    pub sources: Vec<String>,
    /// Model-side uncertainty contributors (preserved separately from physical instrument sources).
    #[serde(default)]
    pub model_sources: Vec<String>,
    /// Physical test-rig & calibration-certificate uncertainty contributors.
    #[serde(default)]
    pub measurement_sources: Vec<String>,
}

impl UncertaintyBudget {
    pub fn from_model(
        model_uncertainty: Option<f64>,
        unit: impl Into<String>,
        coverage_factor_k: f64,
        model_sources: Vec<String>,
    ) -> Self {
        let unit_s = unit.into();
        Self {
            expanded_uncertainty: model_uncertainty,
            model_uncertainty,
            model_unit: Some(unit_s.clone()),
            measurement_uncertainty: None,
            measurement_unit: None,
            combined_rss_uncertainty: model_uncertainty,
            unit: unit_s,
            coverage_factor_k,
            sources: model_sources.clone(),
            model_sources,
            measurement_sources: Vec::new(),
        }
    }
}

/// One individual physical measurement sample recorded on a calibrated workholding test rig
/// (e.g., DIN 6386 clamping force gauge, ISO 21940-11 balancing machine, or ISO 10360 CMM).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PhysicalMeasuredSample {
    pub label: String,
    pub measured_value: f64,
    pub unit: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nominal_or_limit: Option<f64>,
}

/// Traceable calibration certificate & experimental measurement data backing a physical test sign-off.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PhysicalCalibrationCertificate {
    pub instrument_id: String,
    pub calibration_certificate_id: String,
    /// Calibration expiration date in ISO-8601 `YYYY-MM-DD` format.
    pub calibration_valid_until_iso: String,
    /// Measurement execution date in ISO-8601 `YYYY-MM-DD` format.
    pub test_date_iso: String,
    /// Normative test standard (e.g. `"DIN 6386"`, `"ISO 21940-11"`, `"ISO 10360-2"`).
    pub standard_ref: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ambient_temp_c: Option<f64>,
    #[serde(default)]
    pub samples: Vec<PhysicalMeasuredSample>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sample_mean: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sample_std_dev: Option<f64>,
    /// Type-B instrument calibration expanded uncertainty ($k = 2$, 95% confidence).
    pub instrument_uncertainty_k2: f64,
    pub uncertainty_unit: String,
}

fn is_valid_iso_date(s: &str) -> bool {
    let b = s.as_bytes();
    if b.len() != 10 || b[4] != b'-' || b[7] != b'-' {
        return false;
    }
    let (Ok(y), Ok(m), Ok(d)) = (
        s[0..4].parse::<u32>(),
        s[5..7].parse::<u32>(),
        s[8..10].parse::<u32>(),
    ) else {
        return false;
    };
    if !(1990..=2100).contains(&y) || !(1..=12).contains(&m) || d == 0 {
        return false;
    }
    let leap = (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0);
    let max_d = match m {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 => {
            if leap {
                29
            } else {
                28
            }
        }
        _ => return false,
    };
    d <= max_d
}

impl PhysicalCalibrationCertificate {
    /// Computes Type-A sample statistics (`mean`, Bessel-corrected `std_dev`) from `self.samples`.
    pub fn compute_sample_stats(&self) -> Option<(f64, f64)> {
        if self.samples.is_empty() || !self.samples.iter().all(|s| s.measured_value.is_finite()) {
            return None;
        }
        let n = self.samples.len() as f64;
        let mean = self.samples.iter().map(|s| s.measured_value).sum::<f64>() / n;
        if !mean.is_finite() {
            return None;
        }
        let std_dev = if self.samples.len() >= 2 {
            let var = self
                .samples
                .iter()
                .map(|s| (s.measured_value - mean).powi(2))
                .sum::<f64>()
                / (n - 1.0);
            var.max(0.0).sqrt()
        } else {
            0.0
        };
        if !std_dev.is_finite() {
            return None;
        }
        Some((mean, std_dev))
    }

    /// Returns a normalized copy with `sample_mean` and `sample_std_dev` populated from `samples`.
    pub fn with_computed_stats(mut self) -> Self {
        if let Some((mean, std_dev)) = self.compute_sample_stats() {
            self.sample_mean = Some(mean);
            self.sample_std_dev = Some(std_dev);
        }
        self
    }

    /// Combines Type-A repeatability uncertainty of the mean ($u_A = s / \sqrt{n}$) with Type-B
    /// instrument calibration uncertainty ($u_B = U_{\text{inst},k=2} / 2$) into expanded $k = 2$
    /// physical measurement uncertainty $U_{\text{meas},k=2} = 2\sqrt{u_A^2 + u_B^2}$ (JCGM 100:2008).
    pub fn combined_measurement_uncertainty_k2(&self) -> f64 {
        let u_b = 0.5 * self.instrument_uncertainty_k2.max(0.0);
        let u_a = match self.compute_sample_stats() {
            Some((_, s)) if self.samples.len() >= 2 => s / (self.samples.len() as f64).sqrt(),
            _ => 0.0,
        };
        2.0 * u_a.hypot(u_b)
    }

    /// Strictly validates calibration traceability, non-expired calibration date, ambient conditions,
    /// finite measurement samples, and consistent sample statistics.
    pub fn validate(&self) -> Result<(), String> {
        if self.instrument_id.trim().is_empty() {
            return Err("Messgeraete-ID (instrument_id) darf nicht leer sein.".into());
        }
        if self.calibration_certificate_id.trim().is_empty() {
            return Err(
                "Kalibrierschein-Nummer (calibration_certificate_id) darf nicht leer sein.".into(),
            );
        }
        if self.standard_ref.trim().is_empty() {
            return Err(
                "Pruefnorm (standard_ref, z. B. DIN 6386 / ISO 21940-11) darf nicht leer sein."
                    .into(),
            );
        }
        if !is_valid_iso_date(self.test_date_iso.trim()) {
            return Err(format!(
                "Ungueltiges Pruefdatum '{}' (erwartet YYYY-MM-DD).",
                self.test_date_iso
            ));
        }
        if !is_valid_iso_date(self.calibration_valid_until_iso.trim()) {
            return Err(format!(
                "Ungueltiges Kalibrier-Ablaufdatum '{}' (erwartet YYYY-MM-DD).",
                self.calibration_valid_until_iso
            ));
        }
        if self.test_date_iso.trim() > self.calibration_valid_until_iso.trim() {
            return Err(format!(
                "Kalibrierzertifikat '{}' war am Pruefdatum {} bereits abgelaufen (gueltig bis {}).",
                self.calibration_certificate_id,
                self.test_date_iso,
                self.calibration_valid_until_iso
            ));
        }
        if let Some(t) = self.ambient_temp_c {
            if !t.is_finite() || !(-40.0..=120.0).contains(&t) {
                return Err(format!(
                    "Ungueltige Umgebungstemperatur ({t} C) im Kalibrierprotokoll."
                ));
            }
        }
        if !self.instrument_uncertainty_k2.is_finite() || self.instrument_uncertainty_k2 < 0.0 {
            return Err("Kalibrierte Geraeteunsicherheit (instrument_uncertainty_k2) muss endlich und >= 0 sein.".into());
        }
        if self.uncertainty_unit.trim().is_empty() {
            return Err("Unsicherheitseinheit (uncertainty_unit) darf nicht leer sein.".into());
        }
        if self.samples.is_empty() {
            return Err(
                "Kalibrierter Pruefbericht muss mindestens 1 Messstichprobe (samples) enthalten."
                    .into(),
            );
        }
        fn norm_u(s: &str) -> &str {
            let t = s.trim();
            if t == "µm" {
                "um"
            } else {
                t
            }
        }
        let expected_unit = norm_u(&self.uncertainty_unit);
        for (i, sample) in self.samples.iter().enumerate() {
            if sample.label.trim().is_empty() || sample.unit.trim().is_empty() {
                return Err(format!(
                    "Messstichprobe #{i} hat leeres Label oder leere Einheit."
                ));
            }
            if norm_u(&sample.unit) != expected_unit {
                return Err(format!(
                    "Einheitenkonflikt in Messstichprobe #{i} ('{}'): Einheit '{}' weicht von uncertainty_unit '{}' ab (GUM erfordert einheitliche Dimension).",
                    sample.label, sample.unit, self.uncertainty_unit
                ));
            }
            if !sample.measured_value.is_finite() {
                return Err(format!(
                    "Messstichprobe #{i} ('{}') ist nicht endlich.",
                    sample.label
                ));
            }
            if let Some(lim) = sample.nominal_or_limit {
                if !lim.is_finite() {
                    return Err(format!(
                        "Soll-/Grenzwert in Messstichprobe #{i} ('{}') ist nicht endlich.",
                        sample.label
                    ));
                }
            }
        }
        let Some((calc_mean, calc_std)) = self.compute_sample_stats() else {
            return Err(
                "Statistik der physischen Messstichproben konnte nicht endlich berechnet werden."
                    .into(),
            );
        };
        if let Some(stated_mean) = self.sample_mean {
            let tol = 1e-6 * calc_mean.abs().max(1.0);
            if !stated_mean.is_finite() || (stated_mean - calc_mean).abs() > tol {
                return Err(format!(
                    "Angegebener Stichproben-Mittelwert ({stated_mean}) weicht vom berechneten Wert ({calc_mean:.6}) ab."
                ));
            }
        }
        if let Some(stated_std) = self.sample_std_dev {
            let tol = 1e-6 * calc_std.abs().max(1.0);
            if !stated_std.is_finite() || (stated_std - calc_std).abs() > tol {
                return Err(format!(
                    "Angegebene Stichproben-Standardabweichung ({stated_std}) weicht vom berechneten Wert ({calc_std:.6}) ab."
                ));
            }
        }
        if !self.combined_measurement_uncertainty_k2().is_finite() {
            return Err("Kombinierte physische Messunsicherheit ist nicht endlich.".into());
        }
        Ok(())
    }
}

/// Explicit modeling assumption documented alongside an evidence record.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ModelAssumption {
    pub id: String,
    pub description: String,
    pub conservative: bool,
}

/// Distinguishes the evidentiary rigor backing a computed engineering result.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ValidationLevel {
    /// Closed-form or simplified analytical model without external benchmark cross-check.
    AnalyticalEstimate,
    /// Numerical discretization / simulation without independent external solver confirmation.
    NumericalSimulation,
    /// Cross-checked against independent analytical references and/or external solver (e.g. CalculiX).
    IndependentlyBenchmarked,
    /// Validated against calibrated physical instrumentation (clamping gauge, balancing machine, CMM).
    PhysicallyValidated,
}

/// Lifecycle state of an evidence node in the dependency graph.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EvidenceStatus {
    Valid,
    Stale,
    NotVerified,
    Failed,
    SolverError,
}

/// Typed, provenance-carrying engineering evidence record.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EngineeringEvidence<T> {
    pub id: EvidenceId,
    pub result: T,
    pub input_hash: ContentHash,
    pub model_hash: ContentHash,
    pub solver: SolverIdentity,
    pub dependencies: Vec<EvidenceId>,
    pub uncertainty: UncertaintyBudget,
    pub assumptions: Vec<ModelAssumption>,
    pub validation: ValidationLevel,
    pub status: EvidenceStatus,
    pub verdict: VerificationVerdict,
    pub summary_de: String,
}

/// Immutable physical test-rig evidence attached alongside a simulation node.
/// NEVER overwrites the underlying `solver_verdict` or erases a `SolverError`, and is chained
/// append-only in `EvidenceNodeRecord::physical_validation_history`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PhysicalValidationRecord {
    /// Monotonic 1-based sequence number inside this node's append-only audit log.
    #[serde(default)]
    pub sequence: u64,
    /// SHA-256 digest of the immediately preceding record in `physical_validation_history` (tamper-evident chain).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub prev_record_sha256: Option<String>,
    pub test_report_ref: String,
    pub passed_physical_test: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub measured_uncertainty: Option<f64>,
    pub unit: String,
    /// Upstream `input_hash` bound at test time (any design edit invalidates this sign-off).
    pub bound_input_hash: ContentHash,
    /// Optional traceable calibration certificate & raw measurement samples from the test rig.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration: Option<PhysicalCalibrationCertificate>,
}

/// Cryptographic manifest entry binding one full stored computation artifact in
/// [`EvidenceArtifactStore`] directly into `graph_certificate_sha256` and HMAC signatures.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ArtifactManifestEntry {
    pub node_id: String,
    pub input_hash: ContentHash,
    /// Canonical SHA-256 digest of the entire serialized `EngineeringEvidence<T>` artifact payload.
    pub output_hash: ContentHash,
    pub solver_name: String,
    pub solver_version: String,
    pub status: EvidenceStatus,
}

fn default_solver_verdict() -> VerificationVerdict {
    VerificationVerdict::NotVerified
}

/// Serializable, type-erased summary of one node inside [`EngineeringEvidenceGraph`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EvidenceNodeRecord {
    pub id: EvidenceId,
    pub input_hash: ContentHash,
    pub model_hash: ContentHash,
    pub solver: SolverIdentity,
    pub dependencies: Vec<EvidenceId>,
    pub uncertainty: UncertaintyBudget,
    pub assumptions: Vec<ModelAssumption>,
    pub validation: ValidationLevel,
    pub status: EvidenceStatus,
    /// Original immutable verdict produced by the software solver (never erased by physical sign-off).
    #[serde(default = "default_solver_verdict")]
    pub solver_verdict: VerificationVerdict,
    /// Effective combined verdict considering BOTH `solver_verdict` and optional `physical_validation`.
    pub verdict: VerificationVerdict,
    pub key_metrics: BTreeMap<String, f64>,
    /// Latest physical test-rig validation record for the current revision (if any).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub physical_validation: Option<PhysicalValidationRecord>,
    /// Append-only, hash-chained immutable physical validation audit trail across all revisions.
    #[serde(default)]
    pub physical_validation_history: Vec<PhysicalValidationRecord>,
    pub summary_de: String,
}

/// Summary of an incremental graph refresh showing exactly which nodes were reused vs. recomputed.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IncrementalRefreshReport {
    pub changed_roots: Vec<String>,
    pub invalidated_ids: Vec<String>,
    pub reused_ids: Vec<String>,
    pub recomputed_ids: Vec<String>,
    pub overall_verdict: VerificationVerdict,
    pub release_allowed: bool,
    pub graph_certificate_sha256: String,
}

/// Governance policy defining minimum evidentiary rigor, staleness rules, and uncertainty caps
/// required to approve an [`EngineeringEvidenceGraph`] for a specific release stage.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ValidationPolicy {
    pub name: String,
    /// Minimum required [`ValidationLevel`] across every analysis node.
    pub min_validation_level: ValidationLevel,
    /// Optional stricter per-node validation requirements (e.g. physical test rig for clamping/balancing).
    #[serde(default)]
    pub per_node_min_level: BTreeMap<String, ValidationLevel>,
    /// Require every analysis node to hold `EvidenceStatus::Valid` and `VerificationVerdict::Pass`.
    pub require_all_pass: bool,
    /// Reject any graph containing `EvidenceStatus::Stale` nodes.
    pub forbid_stale: bool,
    /// Require cryptographic SHA-256 certificate verification to succeed (tamper detection).
    pub require_valid_certificate: bool,
    /// Optional per-node maximum allowed expanded uncertainty (in each node's native unit).
    #[serde(default)]
    pub max_node_uncertainty: BTreeMap<String, f64>,
    /// Optional per-node maximum allowed simulation/model uncertainty (checked independently of physical measurement uncertainty).
    #[serde(default)]
    pub max_model_uncertainty: BTreeMap<String, f64>,
    /// Optional per-node maximum allowed calibrated physical measurement uncertainty.
    #[serde(default)]
    pub max_measurement_uncertainty: BTreeMap<String, f64>,
    /// Require an HMAC-SHA256 cryptographic signature (`certificate_hmac_sha256`) on the graph.
    #[serde(default)]
    pub require_signed_certificate: bool,
    /// Require a cryptographically revision-bound [`ManufacturerSpecBinding`] on the graph.
    #[serde(default)]
    pub require_manufacturer_spec: bool,
    /// Require every `PhysicallyValidated` node to carry a validated, non-expired [`PhysicalCalibrationCertificate`].
    #[serde(default)]
    pub require_calibrated_physical_certificates: bool,
}

impl ValidationPolicy {
    /// Early-stage digital screening: analytical estimates allowed, but all checks must pass and be fresh.
    pub fn concept_design() -> Self {
        Self {
            name: "concept_design".into(),
            min_validation_level: ValidationLevel::AnalyticalEstimate,
            per_node_min_level: BTreeMap::new(),
            require_all_pass: true,
            forbid_stale: true,
            require_valid_certificate: true,
            max_node_uncertainty: BTreeMap::new(),
            max_model_uncertainty: BTreeMap::new(),
            max_measurement_uncertainty: BTreeMap::new(),
            require_signed_certificate: false,
            require_manufacturer_spec: false,
            require_calibrated_physical_certificates: false,
        }
    }

    /// Industrial digital-twin release: every analysis node must be at least `IndependentlyBenchmarked`.
    pub fn industrial_release() -> Self {
        Self {
            name: "industrial_release".into(),
            min_validation_level: ValidationLevel::IndependentlyBenchmarked,
            per_node_min_level: BTreeMap::new(),
            require_all_pass: true,
            forbid_stale: true,
            require_valid_certificate: true,
            max_node_uncertainty: BTreeMap::new(),
            max_model_uncertainty: BTreeMap::new(),
            max_measurement_uncertainty: BTreeMap::new(),
            require_signed_certificate: false,
            require_manufacturer_spec: false,
            require_calibrated_physical_certificates: false,
        }
    }

    /// Safety-critical production workholding sign-off: requires `PhysicallyValidated` test-rig
    /// evidence on clamping force (DIN 6386) and dynamic balancing (ISO 21940-11).
    pub fn safety_critical_production() -> Self {
        Self {
            name: "safety_critical_production".into(),
            min_validation_level: ValidationLevel::IndependentlyBenchmarked,
            per_node_min_level: BTreeMap::from([
                (
                    NODE_CLAMPING.to_string(),
                    ValidationLevel::PhysicallyValidated,
                ),
                (
                    NODE_BALANCING.to_string(),
                    ValidationLevel::PhysicallyValidated,
                ),
            ]),
            require_all_pass: true,
            forbid_stale: true,
            require_valid_certificate: true,
            max_node_uncertainty: BTreeMap::new(),
            max_model_uncertainty: BTreeMap::new(),
            max_measurement_uncertainty: BTreeMap::new(),
            require_signed_certificate: false,
            require_manufacturer_spec: false,
            require_calibrated_physical_certificates: false,
        }
    }

    /// Accredited production release: combines `safety_critical_production`, HMAC-SHA256 signing,
    /// revision-bound `ManufacturerSpecBinding`, AND mandatory non-expired calibration certificates
    /// (`PhysicalCalibrationCertificate`) with raw sample data on every `PhysicallyValidated` node.
    pub fn accredited_production_release() -> Self {
        Self {
            name: "accredited_production_release".into(),
            min_validation_level: ValidationLevel::IndependentlyBenchmarked,
            per_node_min_level: BTreeMap::from([
                (
                    NODE_CLAMPING.to_string(),
                    ValidationLevel::PhysicallyValidated,
                ),
                (
                    NODE_BALANCING.to_string(),
                    ValidationLevel::PhysicallyValidated,
                ),
            ]),
            require_all_pass: true,
            forbid_stale: true,
            require_valid_certificate: true,
            max_node_uncertainty: BTreeMap::new(),
            max_model_uncertainty: BTreeMap::new(),
            max_measurement_uncertainty: BTreeMap::new(),
            require_signed_certificate: true,
            require_manufacturer_spec: true,
            require_calibrated_physical_certificates: true,
        }
    }

    /// Full Digital Twin release policy: requires `IndependentlyBenchmarked` rigor, keyed
    /// HMAC-SHA256 certificate verification, AND a revision-bound [`ManufacturerSpecBinding`].
    pub fn digital_twin_release() -> Self {
        Self {
            name: "digital_twin_release".into(),
            min_validation_level: ValidationLevel::IndependentlyBenchmarked,
            per_node_min_level: BTreeMap::new(),
            require_all_pass: true,
            forbid_stale: true,
            require_valid_certificate: true,
            max_node_uncertainty: BTreeMap::new(),
            max_model_uncertainty: BTreeMap::new(),
            max_measurement_uncertainty: BTreeMap::new(),
            require_signed_certificate: true,
            require_manufacturer_spec: true,
            require_calibrated_physical_certificates: false,
        }
    }
}

/// Authoritative unified release decision produced by [`EngineeringEvidenceGraph::evaluate_release`],
/// guaranteeing a single consistent verdict across policy governance and release gates.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReleaseDecision {
    pub verdict: VerificationVerdict,
    pub release_allowed: bool,
    pub policy_report: PolicyEvaluationReport,
}

/// One concrete rule violation found when auditing an [`EngineeringEvidenceGraph`] against a [`ValidationPolicy`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PolicyViolation {
    pub node_id: String,
    pub code: String,
    pub message_de: String,
}

/// Result of evaluating an [`EngineeringEvidenceGraph`] against a [`ValidationPolicy`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PolicyEvaluationReport {
    pub policy_name: String,
    pub compliant: bool,
    pub certificate_intact: bool,
    pub lowest_validation_level: ValidationLevel,
    pub violations: Vec<PolicyViolation>,
    pub summary_de: String,
}

/// Cached typed payloads held alongside the provenance DAG so incremental refreshes avoid
/// redundant OCCT ray-casting, balancing, Campbell, clamping, or Monte-Carlo runs.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct EvidenceArtifactStore {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_thickness: Option<EngineeringEvidence<WallThicknessReport>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub balancing: Option<EngineeringEvidence<BalancingReport>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotordynamics: Option<EngineeringEvidence<CampbellReport>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clamping: Option<EngineeringEvidence<ClampingAnalysisReport>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub monte_carlo_3d: Option<EngineeringEvidence<MonteCarlo3DReport>>,
}

/// Full Engineering Evidence Graph tracking root inputs, analysis nodes, transitive staleness,
/// uncertainty budgets, documented limitations, and cryptographic release-gate provenance.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EngineeringEvidenceGraph {
    pub part_name: String,
    pub model_hash: ContentHash,
    pub nodes: BTreeMap<String, EvidenceNodeRecord>,
    pub overall_verdict: VerificationVerdict,
    pub release_allowed: bool,
    pub limiting_factors: Vec<String>,
    pub documented_limitations: Vec<String>,
    pub graph_certificate_sha256: String,
    /// Optional keyed RFC 2104 HMAC-SHA256 signature sealing the full canonical certificate payload.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub certificate_hmac_sha256: Option<String>,
    /// Key identifier associated with `certificate_hmac_sha256` (e.g. `"QA-SIGNING-2026"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub signature_key_id: Option<String>,
    /// Cryptographic SHA-256 manifest of EVERY full computation artifact in `self.artifacts`.
    #[serde(default)]
    pub artifact_manifest: BTreeMap<String, ArtifactManifestEntry>,
    /// Optional revision-bound manufacturer catalog/datasheet specification sealed into the graph.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub manufacturer_spec: Option<ManufacturerSpecBinding>,
    pub artifacts: EvidenceArtifactStore,
}

pub const NODE_GEOMETRY: &str = "input.geometry_brep";
pub const NODE_MATERIAL: &str = "input.material_spec";
pub const NODE_THERMAL: &str = "input.scenario_thermal";
pub const NODE_KINEMATICS: &str = "input.scenario_kinematics";
pub const NODE_CLAMPING_LOADS: &str = "input.scenario_clamping_loads";
pub const NODE_REQUIREMENTS: &str = "input.scenario_requirements";

pub const NODE_WALL_THICKNESS: &str = "analysis.wall_thickness";
pub const NODE_BALANCING: &str = "analysis.balancing_2plane";
pub const NODE_ROTORDYNAMICS: &str = "analysis.rotordynamics_campbell";
pub const NODE_CLAMPING: &str = "analysis.clamping_envelope";
pub const NODE_MONTE_CARLO: &str = "analysis.tolerance_monte_carlo_3d";
pub const NODE_RELEASE_GATE: &str = "gate.workholding_release";

struct RootHashes {
    geometry: ContentHash,
    material: ContentHash,
    thermal: ContentHash,
    kinematics: ContentHash,
    clamping_loads: ContentHash,
    requirements: ContentHash,
}

fn quantize_for_hash(v: f64) -> f64 {
    if v.is_finite() {
        (v * 1e6).round()
    } else {
        v
    }
}

fn compute_root_hashes(
    doc: &PartDocument,
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
) -> RootHashes {
    #[derive(Serialize)]
    struct GeomRootPayload<'a> {
        features: &'a [crate::FeatureNode],
        parameters: &'a [crate::GlobalParameter],
        parameter_bindings: &'a [crate::ParameterBinding],
        rollback_count: Option<usize>,
        geometry_stale: bool,
        blocked_feature_ids: &'a [crate::FeatureId],
        has_solid: bool,
        volume_mm3: f64,
        surface_area_mm2: f64,
        bbox_min: [f64; 3],
        bbox_max: [f64; 3],
        face_count: usize,
        edge_count: usize,
    }
    #[derive(Serialize)]
    struct MatRootPayload {
        material: crate::MaterialKind,
        density_g_cm3: f64,
        youngs_modulus_mpa: f64,
        poissons_ratio: f64,
        yield_strength_mpa: f64,
        thermal_expansion_per_k: f64,
    }
    #[derive(Serialize)]
    struct ThermalRootPayload {
        delta_temp_k: f64,
    }
    #[derive(Serialize)]
    struct KinRootPayload<'a> {
        operating_rpm: f64,
        manufacturer_max_rpm_raw: Option<f64>,
        effective_manufacturer_max_rpm: Option<f64>,
        manufacturer_spec: &'a Option<ManufacturerSpecBinding>,
        spin_axis: crate::metrology::BalancingAxis,
        bearing_stiffness_n_mm: f64,
        overhang_mm: f64,
    }
    #[derive(Serialize)]
    struct LoadsRootPayload<'a> {
        axial_draw_force_n: f64,
        cone_half_angle_deg: f64,
        cutting_torque_nm: f64,
        axial_cutting_force_n: f64,
        workpiece_od_mm: f64,
        workpiece_id_mm: f64,
        workpiece_material: crate::MaterialKind,
        workpiece_friction_mu: f64,
        friction_uncertainty_pct: f64,
        manufacturer_spec: &'a Option<ManufacturerSpecBinding>,
    }
    #[derive(Serialize)]
    struct ReqRootPayload {
        min_wall_mm: f64,
        target_max_tir_um: f64,
    }

    let geom_payload = GeomRootPayload {
        features: &doc.features,
        parameters: &doc.parameters,
        parameter_bindings: &doc.parameter_bindings,
        rollback_count: doc.rollback_count,
        geometry_stale: build.geometry_stale,
        blocked_feature_ids: &build.blocked_feature_ids,
        has_solid: build.solid.is_some(),
        volume_mm3: quantize_for_hash(build.mass_props.volume_mm3),
        surface_area_mm2: quantize_for_hash(build.mass_props.surface_area_mm2),
        bbox_min: build.mass_props.bbox_min.map(quantize_for_hash),
        bbox_max: build.mass_props.bbox_max.map(quantize_for_hash),
        face_count: build.mesh.faces.len(),
        edge_count: build.mesh.edges.len(),
    };
    let mat_payload = MatRootPayload {
        material: doc.material,
        density_g_cm3: doc.material.density_g_cm3(),
        youngs_modulus_mpa: doc.material.youngs_modulus_mpa(),
        poissons_ratio: doc.material.poissons_ratio(),
        yield_strength_mpa: doc.material.yield_strength_mpa(),
        thermal_expansion_per_k: doc.material.thermal_expansion_per_k(),
    };
    let thermal_payload = ThermalRootPayload {
        delta_temp_k: scenario.delta_temp_k.0,
    };
    let kin_payload = KinRootPayload {
        operating_rpm: scenario.operating_rpm.0,
        manufacturer_max_rpm_raw: scenario.manufacturer_max_rpm.map(|r| r.0),
        effective_manufacturer_max_rpm: scenario.effective_manufacturer_max_rpm(),
        manufacturer_spec: &scenario.manufacturer_spec,
        spin_axis: scenario.spin_axis,
        bearing_stiffness_n_mm: scenario.bearing_stiffness_n_mm,
        overhang_mm: scenario.overhang.0,
    };
    let loads_payload = LoadsRootPayload {
        axial_draw_force_n: scenario.axial_draw_force.0,
        cone_half_angle_deg: scenario.cone_half_angle_deg,
        cutting_torque_nm: scenario.cutting_torque.0,
        axial_cutting_force_n: scenario.axial_cutting_force.0,
        workpiece_od_mm: scenario.workpiece_od.0,
        workpiece_id_mm: scenario.workpiece_id.0,
        workpiece_material: scenario.workpiece_material,
        workpiece_friction_mu: scenario.workpiece_friction_mu,
        friction_uncertainty_pct: scenario.friction_uncertainty_pct,
        manufacturer_spec: &scenario.manufacturer_spec,
    };
    let req_payload = ReqRootPayload {
        min_wall_mm: scenario.min_wall.0,
        target_max_tir_um: scenario.target_max_tir_um,
    };
    RootHashes {
        geometry: ContentHash::from_json(&geom_payload),
        material: ContentHash::from_json(&mat_payload),
        thermal: ContentHash::from_json(&thermal_payload),
        kinematics: ContentHash::from_json(&kin_payload),
        clamping_loads: ContentHash::from_json(&loads_payload),
        requirements: ContentHash::from_json(&req_payload),
    }
}

fn combine_hashes(parts: &[(&str, &ContentHash)]) -> ContentHash {
    let mut buf = String::new();
    for (k, h) in parts {
        buf.push_str(k);
        buf.push('=');
        buf.push_str(h.as_str());
        buf.push(';');
    }
    ContentHash::from_bytes(buf.as_bytes())
}

fn make_root_node(
    id: &str,
    hash: &ContentHash,
    model_hash: &ContentHash,
    desc: &str,
) -> EvidenceNodeRecord {
    EvidenceNodeRecord {
        id: EvidenceId::new(id),
        input_hash: hash.clone(),
        model_hash: model_hash.clone(),
        solver: SolverIdentity::current(
            "hainbuch-core::input",
            "Canonical SHA-256 input fingerprint",
        ),
        dependencies: Vec::new(),
        uncertainty: UncertaintyBudget::from_model(None, "exact", 2.0, Vec::new()),
        assumptions: Vec::new(),
        validation: ValidationLevel::AnalyticalEstimate,
        status: EvidenceStatus::Valid,
        solver_verdict: VerificationVerdict::Pass,
        verdict: VerificationVerdict::Pass,
        key_metrics: BTreeMap::new(),
        physical_validation: None,
        physical_validation_history: Vec::new(),
        summary_de: desc.into(),
    }
}

fn verdict_to_status(verdict: VerificationVerdict) -> EvidenceStatus {
    match verdict {
        VerificationVerdict::Pass => EvidenceStatus::Valid,
        VerificationVerdict::Fail => EvidenceStatus::Failed,
        VerificationVerdict::NotVerified => EvidenceStatus::NotVerified,
        VerificationVerdict::SolverError => EvidenceStatus::SolverError,
    }
}

fn compute_live_artifact_manifest(
    artifacts: &EvidenceArtifactStore,
) -> BTreeMap<String, ArtifactManifestEntry> {
    let mut manifest = BTreeMap::new();
    fn insert_entry<T: Serialize>(
        map: &mut BTreeMap<String, ArtifactManifestEntry>,
        node_id: &str,
        art: &EngineeringEvidence<T>,
    ) {
        map.insert(
            node_id.to_string(),
            ArtifactManifestEntry {
                node_id: node_id.to_string(),
                input_hash: art.input_hash.clone(),
                output_hash: ContentHash::from_json(art),
                solver_name: art.solver.name.clone(),
                solver_version: art.solver.engine_version.clone(),
                status: art.status,
            },
        );
    }
    if let Some(ref a) = artifacts.wall_thickness {
        insert_entry(&mut manifest, NODE_WALL_THICKNESS, a);
    }
    if let Some(ref a) = artifacts.balancing {
        insert_entry(&mut manifest, NODE_BALANCING, a);
    }
    if let Some(ref a) = artifacts.rotordynamics {
        insert_entry(&mut manifest, NODE_ROTORDYNAMICS, a);
    }
    if let Some(ref a) = artifacts.clamping {
        insert_entry(&mut manifest, NODE_CLAMPING, a);
    }
    if let Some(ref a) = artifacts.monte_carlo_3d {
        insert_entry(&mut manifest, NODE_MONTE_CARLO, a);
    }
    manifest
}

impl EngineeringEvidenceGraph {
    /// Builds a fresh, fully populated Engineering Evidence Graph for the active part and
    /// coupled [`EngineeringScenario`].
    pub fn build(
        doc: &PartDocument,
        build: &RebuildOutput,
        scenario: &EngineeringScenario,
    ) -> Self {
        let mut graph = Self {
            part_name: doc.name.clone(),
            model_hash: ContentHash::from_bytes(b"uninitialized"),
            nodes: BTreeMap::new(),
            overall_verdict: VerificationVerdict::NotVerified,
            release_allowed: false,
            limiting_factors: Vec::new(),
            documented_limitations: Vec::new(),
            graph_certificate_sha256: String::new(),
            certificate_hmac_sha256: None,
            signature_key_id: None,
            artifact_manifest: BTreeMap::new(),
            manufacturer_spec: scenario.manufacturer_spec.clone(),
            artifacts: EvidenceArtifactStore::default(),
        };
        let _ = graph.refresh_incremental(doc, build, scenario);
        graph
    }

    /// Explicitly marks the given root/node IDs and ALL transitively dependent downstream nodes
    /// as [`EvidenceStatus::Stale`], leaving unaffected branches untouched.
    pub fn invalidate_nodes(&mut self, changed_ids: &[&str]) -> Vec<String> {
        let mut reverse_edges: BTreeMap<String, Vec<String>> = BTreeMap::new();
        for (nid, rec) in &self.nodes {
            for dep in &rec.dependencies {
                reverse_edges
                    .entry(dep.0.clone())
                    .or_default()
                    .push(nid.clone());
            }
        }

        let mut visited: BTreeSet<String> = BTreeSet::new();
        let mut queue: VecDeque<String> = VecDeque::new();
        for &cid in changed_ids {
            if self.nodes.contains_key(cid) && visited.insert(cid.to_string()) {
                queue.push_back(cid.to_string());
            }
        }

        while let Some(curr) = queue.pop_front() {
            if let Some(node) = self.nodes.get_mut(&curr) {
                node.status = EvidenceStatus::Stale;
            }
            if let Some(children) = reverse_edges.get(&curr) {
                for ch in children {
                    if visited.insert(ch.clone()) {
                        queue.push_back(ch.clone());
                    }
                }
            }
        }

        if !visited.is_empty() {
            self.release_allowed = false;
            self.overall_verdict = VerificationVerdict::NotVerified;
            self.recompute_certificate();
        }
        visited.into_iter().collect()
    }

    /// Incrementally updates the Evidence Graph against the latest `(doc, build, scenario)`:
    /// detects which root inputs actually changed, invalidates ONLY transitively dependent
    /// downstream nodes, reuses every valid unaffected node without recomputation, recomputes
    /// stale/missing nodes, and seals a new cryptographic `graph_certificate_sha256`.
    pub fn refresh_incremental(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        scenario: &EngineeringScenario,
    ) -> IncrementalRefreshReport {
        self.part_name = doc.name.clone();
        self.manufacturer_spec = scenario.manufacturer_spec.clone();
        let roots = compute_root_hashes(doc, build, scenario);
        self.model_hash = roots.geometry.clone();

        let root_specs: [(&str, &ContentHash, &str); 6] = [
            (
                NODE_GEOMETRY,
                &roots.geometry,
                "OCCT B-Rep Geometrie & Feature-Baum",
            ),
            (
                NODE_MATERIAL,
                &roots.material,
                "Werkstoffkennwerte (E, nu, rho, Re, alpha)",
            ),
            (
                NODE_THERMAL,
                &roots.thermal,
                "Thermisches Betriebsfenster (Delta T)",
            ),
            (
                NODE_KINEMATICS,
                &roots.kinematics,
                "Drehzahl, Hersteller-Limit, Lagerung & Auskragung",
            ),
            (
                NODE_CLAMPING_LOADS,
                &roots.clamping_loads,
                "Zugkraft, Schnittmoment, Werkstueck & Reibung",
            ),
            (
                NODE_REQUIREMENTS,
                &roots.requirements,
                "Ziel-Mindestwandstaerke & Ziel-Rundlauf (TIR)",
            ),
        ];

        let mut changed_roots = Vec::new();
        for (id, hash, _) in &root_specs {
            let changed = self.nodes.get(*id).is_none_or(|prev| {
                prev.input_hash != **hash || prev.status == EvidenceStatus::Stale
            });
            if changed {
                changed_roots.push((*id).to_string());
            }
        }
        let changed_refs: Vec<&str> = changed_roots.iter().map(String::as_str).collect();
        let invalidated_ids = self.invalidate_nodes(&changed_refs);

        // Update root input nodes to Valid with fresh hashes (unless geometry is stale due to
        // blocked cyclic/invalid parameter bindings, in which case NODE_GEOMETRY stays Stale).
        for (id, hash, desc) in &root_specs {
            let mut rec = make_root_node(id, hash, &roots.geometry, desc);
            if *id == NODE_GEOMETRY && build.geometry_stale {
                rec.status = EvidenceStatus::Stale;
                rec.verdict = VerificationVerdict::NotVerified;
                rec.solver_verdict = VerificationVerdict::NotVerified;
                rec.summary_de = format!(
                    "Geometrie veraltet: {} Feature(s) wegen DAG-Zyklus oder ungültiger Parameterbindung blockiert ({:?}).",
                    build.blocked_feature_ids.len(),
                    build.blocked_feature_ids
                );
            }
            self.nodes.insert((*id).to_string(), rec);
        }

        let mut reused_ids = Vec::new();
        let mut recomputed_ids = Vec::new();

        // Helper: decide whether an analysis node can be reused cleanly without recomputing.
        // Requires matching input_hash (which binds solver & kernel versions), matching live
        // SolverIdentity (engine_version + OCCT kernel_version + method), and fresh dependencies.
        let can_reuse = |graph: &Self,
                         id: &str,
                         expected_input: &ContentHash,
                         expected_solver: &SolverIdentity|
         -> bool {
            graph.nodes.get(id).is_some_and(|n| {
                n.input_hash == *expected_input
                    && n.solver == *expected_solver
                    && n.status != EvidenceStatus::Stale
                    && n.dependencies.iter().all(|d| {
                        graph
                            .nodes
                            .get(d.as_str())
                            .is_some_and(|dn| dn.status != EvidenceStatus::Stale)
                    })
            })
        };

        // Helper: preserve immutable physical_validation_history when a node is recomputed
        // after an upstream design edit (clearing active `physical_validation` so stale sign-offs
        // never carry over, while keeping the full append-only audit trail intact and enforcing
        // prior physical FAIL records if the design is reverted back to a previously failed revision).
        let insert_preserving_history =
            |nodes: &mut BTreeMap<String, EvidenceNodeRecord>,
             key: &str,
             mut rec: EvidenceNodeRecord| {
                if let Some(prev) = nodes.get(key) {
                    rec.physical_validation_history = prev.physical_validation_history.clone();
                }
                let has_hist_fail_for_rev = rec
                    .physical_validation_history
                    .iter()
                    .any(|h| !h.passed_physical_test && h.bound_input_hash == rec.input_hash);
                if has_hist_fail_for_rev {
                    if rec.verdict != VerificationVerdict::SolverError {
                        rec.verdict = VerificationVerdict::Fail;
                        rec.status = EvidenceStatus::Failed;
                    }
                    rec.summary_de = format!(
                        "FAIL (historischer physischer FAIL-Pruefbericht fuer unveraenderte Eingabe-Revision vorhanden) — {}",
                        rec.summary_de
                    );
                }
                nodes.insert(key.to_string(), rec);
            };

        // 1. Wall thickness node (depends ONLY on geometry + min_wall requirement + solver identity!)
        let wt_solver = wall_thickness_solver_identity();
        let wt_solver_h = wt_solver.fingerprint();
        let wt_input = combine_hashes(&[
            (NODE_GEOMETRY, &roots.geometry),
            (NODE_REQUIREMENTS, &roots.requirements),
            ("solver", &wt_solver_h),
        ]);
        if can_reuse(self, NODE_WALL_THICKNESS, &wt_input, &wt_solver)
            && self.artifacts.wall_thickness.is_some()
        {
            reused_ids.push(NODE_WALL_THICKNESS.to_string());
        } else {
            recomputed_ids.push(NODE_WALL_THICKNESS.to_string());
            let (rec, art) =
                compute_wall_thickness_evidence(build, scenario, &wt_input, &roots.geometry);
            insert_preserving_history(&mut self.nodes, NODE_WALL_THICKNESS, rec);
            self.artifacts.wall_thickness = art;
        }

        // 2. 2-plane dynamic balancing node (depends ONLY on geometry + material + kinematics + solver!)
        let bal_solver = balancing_solver_identity();
        let bal_solver_h = bal_solver.fingerprint();
        let bal_input = combine_hashes(&[
            (NODE_GEOMETRY, &roots.geometry),
            (NODE_MATERIAL, &roots.material),
            (NODE_KINEMATICS, &roots.kinematics),
            ("solver", &bal_solver_h),
        ]);
        if can_reuse(self, NODE_BALANCING, &bal_input, &bal_solver)
            && self.artifacts.balancing.is_some()
        {
            reused_ids.push(NODE_BALANCING.to_string());
        } else {
            recomputed_ids.push(NODE_BALANCING.to_string());
            let (rec, art) =
                compute_balancing_evidence(doc, build, scenario, &bal_input, &roots.geometry);
            insert_preserving_history(&mut self.nodes, NODE_BALANCING, rec);
            self.artifacts.balancing = art;
        }

        // 3. 4-DOF gyroscopic rotordynamics node (depends ONLY on geometry + material + kinematics + solver!)
        let rotor_solver = rotordynamics_solver_identity();
        let rotor_solver_h = rotor_solver.fingerprint();
        let rotor_input = combine_hashes(&[
            (NODE_GEOMETRY, &roots.geometry),
            (NODE_MATERIAL, &roots.material),
            (NODE_KINEMATICS, &roots.kinematics),
            ("solver", &rotor_solver_h),
        ]);
        if can_reuse(self, NODE_ROTORDYNAMICS, &rotor_input, &rotor_solver)
            && self.artifacts.rotordynamics.is_some()
        {
            reused_ids.push(NODE_ROTORDYNAMICS.to_string());
        } else {
            recomputed_ids.push(NODE_ROTORDYNAMICS.to_string());
            let (rec, art) =
                compute_rotordynamics_evidence(doc, build, scenario, &rotor_input, &roots.geometry);
            insert_preserving_history(&mut self.nodes, NODE_ROTORDYNAMICS, rec);
            self.artifacts.rotordynamics = art;
        }

        // 4. Nonlinear clamping envelope node (depends on geometry + material + thermal + kinematics + loads + solver!)
        let clamp_solver = clamping_solver_identity();
        let clamp_solver_h = clamp_solver.fingerprint();
        let clamp_input = combine_hashes(&[
            (NODE_GEOMETRY, &roots.geometry),
            (NODE_MATERIAL, &roots.material),
            (NODE_THERMAL, &roots.thermal),
            (NODE_KINEMATICS, &roots.kinematics),
            (NODE_CLAMPING_LOADS, &roots.clamping_loads),
            ("solver", &clamp_solver_h),
        ]);
        if can_reuse(self, NODE_CLAMPING, &clamp_input, &clamp_solver)
            && self.artifacts.clamping.is_some()
        {
            reused_ids.push(NODE_CLAMPING.to_string());
        } else {
            recomputed_ids.push(NODE_CLAMPING.to_string());
            let (rec, art) =
                compute_clamping_evidence(doc, build, scenario, &clamp_input, &roots.geometry);
            insert_preserving_history(&mut self.nodes, NODE_CLAMPING, rec);
            self.artifacts.clamping = art;
        }

        // 5. 3D TIR Monte-Carlo node (depends on material + thermal + kinematics + clamping_loads + requirements + solver!)
        let mc_solver = monte_carlo_solver_identity();
        let mc_solver_h = mc_solver.fingerprint();
        let mc_input = combine_hashes(&[
            (NODE_MATERIAL, &roots.material),
            (NODE_THERMAL, &roots.thermal),
            (NODE_KINEMATICS, &roots.kinematics),
            (NODE_CLAMPING_LOADS, &roots.clamping_loads),
            (NODE_REQUIREMENTS, &roots.requirements),
            ("solver", &mc_solver_h),
        ]);
        if can_reuse(self, NODE_MONTE_CARLO, &mc_input, &mc_solver)
            && self.artifacts.monte_carlo_3d.is_some()
        {
            reused_ids.push(NODE_MONTE_CARLO.to_string());
        } else {
            recomputed_ids.push(NODE_MONTE_CARLO.to_string());
            let (rec, art) =
                compute_monte_carlo_evidence(doc, scenario, &mc_input, &roots.geometry);
            insert_preserving_history(&mut self.nodes, NODE_MONTE_CARLO, rec);
            self.artifacts.monte_carlo_3d = Some(art);
        }

        // 6. Release gate node (depends on ALL 5 analysis nodes + release gate solver identity!)
        let analysis_ids = [
            NODE_WALL_THICKNESS,
            NODE_BALANCING,
            NODE_ROTORDYNAMICS,
            NODE_CLAMPING,
            NODE_MONTE_CARLO,
        ];
        let gate_solver = release_gate_solver_identity();
        let gate_solver_h = gate_solver.fingerprint();
        let mut gate_hash_parts: Vec<(&str, &ContentHash)> = Vec::with_capacity(6);
        for aid in &analysis_ids {
            if let Some(n) = self.nodes.get(*aid) {
                gate_hash_parts.push((*aid, &n.input_hash));
            }
        }
        gate_hash_parts.push(("solver", &gate_solver_h));
        let gate_input = combine_hashes(&gate_hash_parts);
        let all_roots_fresh = !build.geometry_stale
            && root_specs.iter().all(|(id, _, _)| {
                self.nodes
                    .get(*id)
                    .is_some_and(|n| n.status != EvidenceStatus::Stale)
            });
        let any_analysis_recomputed = !recomputed_ids.is_empty();
        let gate_reusable = !any_analysis_recomputed
            && all_roots_fresh
            && can_reuse(self, NODE_RELEASE_GATE, &gate_input, &gate_solver);
        if gate_reusable {
            reused_ids.push(NODE_RELEASE_GATE.to_string());
        } else {
            recomputed_ids.push(NODE_RELEASE_GATE.to_string());
            let mut limiting = Vec::new();
            let mut verdicts = Vec::new();
            let mut min_validation = ValidationLevel::PhysicallyValidated;
            if build.geometry_stale {
                verdicts.push(VerificationVerdict::NotVerified);
                limiting.push(format!(
                    "{NODE_GEOMETRY}: Parametrische Geometrie veraltet ({} blockierte(s) Feature(s) wegen Zyklus oder ungültiger Parameterbindung)",
                    build.blocked_feature_ids.len()
                ));
            }
            for aid in &analysis_ids {
                if let Some(n) = self.nodes.get(*aid) {
                    verdicts.push(n.verdict);
                    if n.validation < min_validation {
                        min_validation = n.validation;
                    }
                    if n.verdict != VerificationVerdict::Pass || n.status != EvidenceStatus::Valid {
                        limiting.push(format!("{}: {}", n.id.0, n.summary_de));
                    }
                } else {
                    verdicts.push(VerificationVerdict::NotVerified);
                    limiting.push(format!("{aid}: fehlender Evidenzknoten"));
                }
            }
            let overall_verdict = if verdicts.contains(&VerificationVerdict::SolverError) {
                VerificationVerdict::SolverError
            } else if verdicts.contains(&VerificationVerdict::Fail) {
                VerificationVerdict::Fail
            } else if verdicts.contains(&VerificationVerdict::NotVerified) {
                VerificationVerdict::NotVerified
            } else {
                VerificationVerdict::Pass
            };
            let release_allowed = overall_verdict == VerificationVerdict::Pass
                && all_roots_fresh
                && analysis_ids.iter().all(|aid| {
                    self.nodes
                        .get(*aid)
                        .is_some_and(|n| n.status == EvidenceStatus::Valid)
                });
            let limitations = vec![
                "Software-Evidenz (IndependentlyBenchmarked / AnalyticalEstimate) ersetzt keine physische Spannkraftmessung (DIN 6386), Wuchtmaschinen-Pruefung (ISO 21940-11) oder Herstellerfreigabe.".into(),
                "4-DOF-Kreiselmodell bildet starren Rotor auf isotroper Lagersteifigkeit ab; flexible Rotor-FEM und anisotrope Spindellager bleiben zusaetzliche Pruefstufen.".into(),
            ];
            let gate_rec = EvidenceNodeRecord {
                id: EvidenceId::new(NODE_RELEASE_GATE),
                input_hash: gate_input,
                model_hash: roots.geometry.clone(),
                solver: gate_solver,
                dependencies: analysis_ids.iter().map(|s| EvidenceId::new(*s)).collect(),
                uncertainty: UncertaintyBudget::from_model(
                    None,
                    "composite",
                    2.0,
                    vec![
                        "B-Rep chordal sag & ray coverage".into(),
                        "DIN 6386 friction uncertainty".into(),
                        "ISO 21940-11 inertia precision".into(),
                        "Monte-Carlo 95% upper defect confidence bound".into(),
                    ],
                ),
                assumptions: vec![ModelAssumption {
                    id: "ASM-RELEASE-PHYSICAL".into(),
                    description: "Freigabe bezieht sich auf digitale Nachweiskette; reale Betriebsdaten muessen innerhalb der Hersteller-Drehzahl- und Kraftgrenzen liegen.".into(),
                    conservative: true,
                }],
                validation: min_validation,
                status: verdict_to_status(overall_verdict),
                solver_verdict: overall_verdict,
                verdict: overall_verdict,
                key_metrics: BTreeMap::from([(
                    "limiting_factor_count".into(),
                    limiting.len() as f64,
                )]),
                physical_validation: None,
        physical_validation_history: Vec::new(),
                summary_de: if release_allowed {
                    format!(
                        "PASS: Alle 5 Evidenzknoten gueltig (n={:.0} rpm, dT={:+.1} K); physische Endabnahme vorbehalten.",
                        scenario.operating_rpm.0, scenario.delta_temp_k.0
                    )
                } else {
                    format!(
                        "{:?}: {} Begrenzung(en) blockieren die digitale Freigabe.",
                        overall_verdict,
                        limiting.len()
                    )
                },
            };
            self.nodes.insert(NODE_RELEASE_GATE.to_string(), gate_rec);
            self.overall_verdict = overall_verdict;
            self.release_allowed = release_allowed;
            self.limiting_factors = limiting;
            self.documented_limitations = limitations;
        }

        self.recompute_certificate();

        IncrementalRefreshReport {
            changed_roots,
            invalidated_ids,
            reused_ids,
            recomputed_ids,
            overall_verdict: self.overall_verdict,
            release_allowed: self.release_allowed,
            graph_certificate_sha256: self.graph_certificate_sha256.clone(),
        }
    }

    /// Canonical JSON byte payload hashed by both SHA-256 integrity checks and HMAC-SHA256 signatures.
    /// Covers EVERY provenance-critical field AND cryptographically binds ALL stored full computation
    /// artifacts (`self.artifacts` via live canonical SHA-256 `artifact_manifest`), every `BTreeMap`
    /// node map key (`map_key`), distinct non-finite float tags (never collapsed to `null`), and every
    /// node's immutable append-only `physical_validation_history`.
    fn canonical_certificate_payload_bytes(&self) -> Vec<u8> {
        #[derive(Serialize)]
        struct CanonicalNodePayload<'a> {
            map_key: &'a str,
            id: &'a EvidenceId,
            input_hash: &'a ContentHash,
            model_hash: &'a ContentHash,
            solver: &'a SolverIdentity,
            dependencies: &'a [EvidenceId],
            uncertainty: &'a UncertaintyBudget,
            assumptions: &'a [ModelAssumption],
            validation: ValidationLevel,
            status: EvidenceStatus,
            solver_verdict: VerificationVerdict,
            verdict: VerificationVerdict,
            key_metrics: &'a BTreeMap<String, f64>,
            physical_validation: &'a Option<PhysicalValidationRecord>,
            physical_validation_history: &'a [PhysicalValidationRecord],
            summary_de: &'a str,
        }
        #[derive(Serialize)]
        struct CanonicalCertPayload<'a> {
            hainbuch_version: &'static str,
            part_name: &'a str,
            model_hash: &'a ContentHash,
            overall_verdict: VerificationVerdict,
            release_allowed: bool,
            limiting_factors: &'a [String],
            documented_limitations: &'a [String],
            artifact_manifest: &'a BTreeMap<String, ArtifactManifestEntry>,
            manufacturer_spec: &'a Option<ManufacturerSpecBinding>,
            nodes: Vec<CanonicalNodePayload<'a>>,
        }

        let live_manifest = compute_live_artifact_manifest(&self.artifacts);
        let nodes = self
            .nodes
            .iter()
            .map(|(map_key, n)| CanonicalNodePayload {
                map_key: map_key.as_str(),
                id: &n.id,
                input_hash: &n.input_hash,
                model_hash: &n.model_hash,
                solver: &n.solver,
                dependencies: &n.dependencies,
                uncertainty: &n.uncertainty,
                assumptions: &n.assumptions,
                validation: n.validation,
                status: n.status,
                solver_verdict: n.solver_verdict,
                verdict: n.verdict,
                key_metrics: &n.key_metrics,
                physical_validation: &n.physical_validation,
                physical_validation_history: &n.physical_validation_history,
                summary_de: &n.summary_de,
            })
            .collect();
        let payload = CanonicalCertPayload {
            hainbuch_version: env!("CARGO_PKG_VERSION"),
            part_name: &self.part_name,
            model_hash: &self.model_hash,
            overall_verdict: self.overall_verdict,
            release_allowed: self.release_allowed,
            limiting_factors: &self.limiting_factors,
            documented_limitations: &self.documented_limitations,
            artifact_manifest: &live_manifest,
            manufacturer_spec: &self.manufacturer_spec,
            nodes,
        };
        let mut out = String::with_capacity(2048);
        if let Ok(canon) = crate::cache::canonical_serde::to_canonical_value(&payload) {
            crate::cache::write_canonical_json(&canon, &mut out);
        } else if let Ok(fallback) = serde_json::to_value(&payload) {
            crate::cache::write_canonical_json(&fallback, &mut out);
        }
        out.into_bytes()
    }

    /// Computes the canonical SHA-256 certificate digest without mutating `self`.
    fn compute_certificate_sha256(&self) -> String {
        sha256_hex(&self.canonical_certificate_payload_bytes())
    }

    /// Computes and stores the live cryptographic `artifact_manifest` and deterministic SHA-256
    /// certificate hashing the entire evidence graph + artifacts, invalidating any prior HMAC
    /// signature whenever the graph or any artifact payload changes.
    pub fn recompute_certificate(&mut self) {
        self.artifact_manifest = compute_live_artifact_manifest(&self.artifacts);
        let next = self.compute_certificate_sha256();
        if next != self.graph_certificate_sha256 {
            self.certificate_hmac_sha256 = None;
            self.signature_key_id = None;
        }
        self.graph_certificate_sha256 = next;
    }

    /// Verifies that `graph_certificate_sha256` AND `artifact_manifest` match the live canonical
    /// hashes of ALL graph nodes, metrics, assumptions, immutable physical test history, verdicts,
    /// AND full stored computation artifacts (`self.artifacts`).
    pub fn verify_certificate_integrity(&self) -> bool {
        self.graph_certificate_sha256.len() == 64
            && self.artifact_manifest == compute_live_artifact_manifest(&self.artifacts)
            && self.graph_certificate_sha256 == self.compute_certificate_sha256()
    }

    /// Cryptographically seals the complete canonical evidence payload using RFC 2104 HMAC-SHA256
    /// under `secret_key` (prevents forging BOTH the graph AND its unkeyed SHA-256 hash).
    pub fn sign_certificate_hmac(
        &mut self,
        key_id: &str,
        secret_key: &[u8],
    ) -> Result<String, String> {
        let kid = key_id.trim();
        if kid.is_empty() {
            return Err("signature key_id darf nicht leer sein.".into());
        }
        if secret_key.len() < 16 {
            return Err("Signaturschluessel muss mindestens 16 Bytes lang sein.".into());
        }
        self.recompute_certificate();
        let mut signed_msg = Vec::new();
        signed_msg.extend_from_slice(kid.as_bytes());
        signed_msg.push(b':');
        signed_msg.extend_from_slice(&self.canonical_certificate_payload_bytes());
        let mac = hmac_sha256_hex(secret_key, &signed_msg);
        self.signature_key_id = Some(kid.to_string());
        self.certificate_hmac_sha256 = Some(mac.clone());
        Ok(mac)
    }

    /// Verifies BOTH canonical SHA-256 integrity AND keyed HMAC-SHA256 authenticity against `secret_key`.
    pub fn verify_certificate_signature(&self, secret_key: &[u8]) -> bool {
        if !self.verify_certificate_integrity() {
            return false;
        }
        let (Some(ref kid), Some(ref stored_mac)) =
            (&self.signature_key_id, &self.certificate_hmac_sha256)
        else {
            return false;
        };
        if stored_mac.len() != 64 || secret_key.is_empty() {
            return false;
        }
        let mut signed_msg = Vec::new();
        signed_msg.extend_from_slice(kid.as_bytes());
        signed_msg.push(b':');
        signed_msg.extend_from_slice(&self.canonical_certificate_payload_bytes());
        let expected = hmac_sha256_hex(secret_key, &signed_msg);
        // Constant-time byte equality across 64 hex bytes
        let mut diff = 0u8;
        for (a, b) in stored_mac.as_bytes().iter().zip(expected.as_bytes().iter()) {
            diff |= a ^ b;
        }
        diff == 0
    }

    /// Records calibrated physical test-rig evidence (e.g. DIN 6386 clamping force gauge,
    /// ISO 21940-11 balancing machine protocol, or CMM certificate) as a SEPARATE immutable
    /// [`PhysicalValidationRecord`] alongside the node's solver result.
    ///
    /// **FIX-03 Strict Invariant**: A positive physical test report NEVER erases or overwrites an
    /// underlying `SolverError` or `Fail` in `node.solver_verdict` — model/test discrepancies stay
    /// preserved and block release until reconciled! A failed physical test ALWAYS blocks release.
    pub fn record_physical_validation(
        &mut self,
        node_id: &str,
        test_report_ref: &str,
        measured_uncertainty: Option<f64>,
        unit: Option<&str>,
        passed_physical_test: bool,
    ) -> Result<(), String> {
        self.record_physical_validation_inner(
            node_id,
            test_report_ref,
            measured_uncertainty,
            unit,
            None,
            passed_physical_test,
        )
    }

    /// Records a traceable physical test-rig report backed by a validated, non-expired
    /// [`PhysicalCalibrationCertificate`] and raw experimental measurement samples (DIN 6386,
    /// ISO 21940-11, ISO 10360-2). Automatically computes Type-A sample statistics and combined
    /// $k = 2$ GUM measurement uncertainty while preserving the simulation `model_uncertainty`
    /// untouched in [`UncertaintyBudget`].
    pub fn record_calibrated_physical_validation(
        &mut self,
        node_id: &str,
        test_report_ref: &str,
        calibration: PhysicalCalibrationCertificate,
        passed_physical_test: bool,
    ) -> Result<(), String> {
        let normalized_cert = calibration.with_computed_stats();
        normalized_cert.validate()?;
        let meas_u = normalized_cert.combined_measurement_uncertainty_k2();
        let meas_unit = normalized_cert.uncertainty_unit.clone();
        self.record_physical_validation_inner(
            node_id,
            test_report_ref,
            Some(meas_u),
            Some(meas_unit.as_str()),
            Some(normalized_cert),
            passed_physical_test,
        )
    }

    fn record_physical_validation_inner(
        &mut self,
        node_id: &str,
        test_report_ref: &str,
        measured_uncertainty: Option<f64>,
        unit: Option<&str>,
        calibration: Option<PhysicalCalibrationCertificate>,
        passed_physical_test: bool,
    ) -> Result<(), String> {
        let report_ref = test_report_ref.trim();
        if report_ref.is_empty() {
            return Err("Pruefberichts-Referenz (test_report_ref) darf nicht leer sein.".into());
        }
        if node_id == NODE_RELEASE_GATE || node_id.starts_with("input.") {
            return Err(format!(
                "Physische Validierung darf nur auf Analyseknoten aufgezeichnet werden (nicht '{node_id}')."
            ));
        }
        if let Some(u) = measured_uncertainty {
            if !u.is_finite() || u < 0.0 {
                return Err("Gemessene Unsicherheit muss endlich und >= 0 sein.".into());
            }
        }
        let Some(existing_node) = self.nodes.get(node_id) else {
            return Err(format!("Evidenzknoten '{node_id}' nicht gefunden."));
        };
        if existing_node.status == EvidenceStatus::Stale {
            return Err(format!(
                "Evidenzknoten '{node_id}' ist veraltet (Stale) — vor physischer Freigabe neu berechnen."
            ));
        }
        if let Some(stale_dep) = existing_node.dependencies.iter().find(|d| {
            self.nodes
                .get(d.as_str())
                .is_some_and(|dn| dn.status == EvidenceStatus::Stale)
        }) {
            return Err(format!(
                "Abhaengiger Eingabeknoten '{}' von '{}' ist veraltet (Stale) — vor physischer Freigabe Geometrie/Eingaben korrigieren und neu berechnen.",
                stale_dep.0, node_id
            ));
        }
        let Some(node) = self.nodes.get_mut(node_id) else {
            return Err(format!("Evidenzknoten '{node_id}' nicht gefunden."));
        };

        let baseline_unit = node.uncertainty.unit.trim().to_string();
        let requested_unit = unit
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or(baseline_unit.as_str())
            .to_string();
        // Normalize/validate measured_uncertainty into a compatible unit so recording e.g.
        // `0.1 kN` on an `N` node never bypasses `policy.max_node_uncertainty`, while still
        // permitting CMM linear TIR uncertainties (`um`/`µm`/`mm`) on `NODE_MONTE_CARLO`.
        let (normalized_uncertainty, eff_unit) = match measured_uncertainty {
            Some(u) if !baseline_unit.is_empty() && requested_unit != baseline_unit => {
                if node_id == NODE_MONTE_CARLO {
                    match requested_unit.as_str() {
                        "ppm" | "ppm (95% upper bound)" => {
                            (Some(u), "ppm (95% upper bound)".to_string())
                        }
                        "um" | "µm" => (Some(u), "um".to_string()),
                        "mm" => (Some(u * 1_000.0), "um".to_string()),
                        _ => {
                            return Err(format!(
                                "Inkompatible Unsicherheitseinheit '{}' fuer Evidenzknoten '{}' (erwartet '{}' oder 'um'/'mm').",
                                requested_unit, node_id, baseline_unit
                            ));
                        }
                    }
                } else {
                    let scale = match (requested_unit.as_str(), baseline_unit.as_str()) {
                        ("kN", "N") => Some(1_000.0),
                        ("N", "kN") => Some(1e-3),
                        ("mm", "um") | ("mm", "µm") => Some(1_000.0),
                        ("um", "mm") | ("µm", "mm") => Some(1e-3),
                        ("um", "µm") | ("µm", "um") => Some(1.0),
                        ("m", "mm") => Some(1_000.0),
                        ("mm", "m") => Some(1e-3),
                        ("Hz", "rpm") => Some(60.0),
                        ("rpm", "Hz") => Some(1.0 / 60.0),
                        _ => None,
                    };
                    match scale {
                        Some(f) => (Some(u * f), baseline_unit.clone()),
                        None => {
                            return Err(format!(
                                "Inkompatible Unsicherheitseinheit '{}' fuer Evidenzknoten '{}' (erwartet '{}').",
                                requested_unit, node_id, baseline_unit
                            ));
                        }
                    }
                }
            }
            other => (
                other,
                if baseline_unit.is_empty() {
                    requested_unit
                } else {
                    baseline_unit
                },
            ),
        };

        // Append immutable hash-chained physical test record WITHOUT erasing solver_verdict
        // OR any previous physical test records in `physical_validation_history`!
        let has_prior_fail_same_rev = node
            .physical_validation_history
            .iter()
            .any(|h| !h.passed_physical_test && h.bound_input_hash == node.input_hash);
        let prev_record_sha256 = node
            .physical_validation_history
            .last()
            .map(|prev| ContentHash::from_json(prev).0);
        let sequence = (node.physical_validation_history.len() as u64) + 1;
        let record = PhysicalValidationRecord {
            sequence,
            prev_record_sha256,
            test_report_ref: report_ref.to_string(),
            passed_physical_test,
            measured_uncertainty: normalized_uncertainty,
            unit: eff_unit.clone(),
            bound_input_hash: node.input_hash.clone(),
            calibration: calibration.clone(),
        };
        node.physical_validation_history.push(record.clone());
        node.physical_validation = Some(record);

        // Strictly preserve immutable simulation/model uncertainty separate from physical
        // measurement uncertainty, and compute GUM combined RSS when units are compatible!
        if node.uncertainty.model_uncertainty.is_none() {
            node.uncertainty.model_uncertainty = node.uncertainty.expanded_uncertainty;
        }
        if node.uncertainty.model_unit.is_none() {
            node.uncertainty.model_unit = Some(node.uncertainty.unit.clone());
        }
        if node.uncertainty.model_sources.is_empty() && !node.uncertainty.sources.is_empty() {
            node.uncertainty.model_sources = node.uncertainty.sources.clone();
        }
        if let Some(u_meas) = normalized_uncertainty {
            node.uncertainty.measurement_uncertainty = Some(u_meas);
            node.uncertainty.measurement_unit = Some(eff_unit.clone());
            node.uncertainty.expanded_uncertainty = Some(u_meas);
            let same_unit = node.uncertainty.model_unit.as_deref().is_some_and(|mu| {
                fn norm(s: &str) -> &str {
                    if s == "µm" {
                        "um"
                    } else {
                        s
                    }
                }
                norm(mu) == norm(eff_unit.as_str())
            });
            node.uncertainty.combined_rss_uncertainty =
                match (node.uncertainty.model_uncertainty, same_unit) {
                    (Some(u_mod), true) if u_mod.is_finite() => Some(u_mod.hypot(u_meas)),
                    _ => Some(u_meas),
                };
        }
        node.uncertainty.unit = eff_unit;
        let meas_source = match &calibration {
            Some(cert) => format!(
                "Calibrated physical test report: {} (Instrument={}, Cert={}, Standard={}, valid until {})",
                report_ref,
                cert.instrument_id,
                cert.calibration_certificate_id,
                cert.standard_ref,
                cert.calibration_valid_until_iso
            ),
            None => format!("Physical test report: {report_ref}"),
        };
        node.uncertainty
            .measurement_sources
            .push(meas_source.clone());
        node.uncertainty.sources.push(meas_source);
        node.assumptions.push(ModelAssumption {
            id: format!("PHYS-{}", report_ref.replace(' ', "_")),
            description: format!(
                "Physische Pruefstand-Validierung aufgezeichnet ({report_ref}, Pruefergebnis={}, Solver={:?}).",
                if passed_physical_test { "PASS" } else { "FAIL" },
                node.solver_verdict
            ),
            conservative: true,
        });

        // Combine solver_verdict and physical test result strictly conservatively:
        // - SolverError NEVER disappears even if physical test passed!
        // - Failed physical test (current OR historical on unchanged input_hash) ALWAYS forces Fail
        //   and blocks upgrading to ValidationLevel::PhysicallyValidated!
        // - Only upgrade to ValidationLevel::PhysicallyValidated when solver passed, current test
        //   passed, AND no prior physical FAIL exists on the exact same unchanged input_hash!
        let combined_verdict = match (node.solver_verdict, passed_physical_test) {
            (VerificationVerdict::SolverError, _) => VerificationVerdict::SolverError,
            (_, false) => VerificationVerdict::Fail,
            (_, true) if has_prior_fail_same_rev => VerificationVerdict::Fail,
            (VerificationVerdict::Fail, true) => VerificationVerdict::Fail,
            (VerificationVerdict::NotVerified, true) => VerificationVerdict::NotVerified,
            (VerificationVerdict::Pass, true) => {
                node.validation = ValidationLevel::PhysicallyValidated;
                VerificationVerdict::Pass
            }
        };
        node.verdict = combined_verdict;
        node.status = verdict_to_status(combined_verdict);
        node.summary_de = format!(
            "{:?} (Solver={:?}, Pruefbericht {}={}) — {}",
            combined_verdict,
            node.solver_verdict,
            report_ref,
            if passed_physical_test { "PASS" } else { "FAIL" },
            node.summary_de
        );

        // Recompute release gate aggregate state from ALL root input nodes + all 5 analysis nodes
        let root_ids = [
            NODE_GEOMETRY,
            NODE_MATERIAL,
            NODE_THERMAL,
            NODE_KINEMATICS,
            NODE_CLAMPING_LOADS,
            NODE_REQUIREMENTS,
        ];
        let analysis_ids = [
            NODE_WALL_THICKNESS,
            NODE_BALANCING,
            NODE_ROTORDYNAMICS,
            NODE_CLAMPING,
            NODE_MONTE_CARLO,
        ];
        let mut limiting = Vec::new();
        let mut verdicts = Vec::new();
        let mut min_validation = ValidationLevel::PhysicallyValidated;
        let mut all_roots_fresh = true;
        for rid in &root_ids {
            if let Some(rn) = self.nodes.get(*rid) {
                if rn.status == EvidenceStatus::Stale {
                    all_roots_fresh = false;
                    verdicts.push(VerificationVerdict::NotVerified);
                    limiting.push(format!("{}: {}", rn.id.0, rn.summary_de));
                }
            }
        }
        for aid in &analysis_ids {
            if let Some(n) = self.nodes.get(*aid) {
                verdicts.push(n.verdict);
                if n.validation < min_validation {
                    min_validation = n.validation;
                }
                if n.verdict != VerificationVerdict::Pass || n.status != EvidenceStatus::Valid {
                    limiting.push(format!("{}: {}", n.id.0, n.summary_de));
                }
            } else {
                verdicts.push(VerificationVerdict::NotVerified);
                limiting.push(format!("{aid}: fehlender Evidenzknoten"));
            }
        }
        let overall_verdict = if verdicts.contains(&VerificationVerdict::SolverError) {
            VerificationVerdict::SolverError
        } else if verdicts.contains(&VerificationVerdict::Fail) {
            VerificationVerdict::Fail
        } else if verdicts.contains(&VerificationVerdict::NotVerified) {
            VerificationVerdict::NotVerified
        } else {
            VerificationVerdict::Pass
        };
        let release_allowed = overall_verdict == VerificationVerdict::Pass
            && all_roots_fresh
            && analysis_ids.iter().all(|aid| {
                self.nodes
                    .get(*aid)
                    .is_some_and(|n| n.status == EvidenceStatus::Valid)
            });

        self.overall_verdict = overall_verdict;
        self.release_allowed = release_allowed;
        self.limiting_factors = limiting;
        if let Some(gate) = self.nodes.get_mut(NODE_RELEASE_GATE) {
            gate.validation = min_validation;
            gate.solver_verdict = overall_verdict;
            gate.verdict = overall_verdict;
            gate.status = verdict_to_status(overall_verdict);
            gate.key_metrics.insert(
                "limiting_factor_count".into(),
                self.limiting_factors.len() as f64,
            );
        }
        self.recompute_certificate();
        Ok(())
    }

    /// Single authoritative release evaluator unifying policy governance, solver errors, physical
    /// validation discrepancies, staleness, and cryptographic certificate integrity.
    pub fn evaluate_release(&self, policy: &ValidationPolicy) -> ReleaseDecision {
        self.evaluate_release_with_key(policy, None)
    }

    /// Release evaluator with optional cryptographic HMAC-SHA256 verification key. When
    /// `policy.require_signed_certificate` is enabled and `hmac_key` is supplied, the stored
    /// signature is cryptographically verified via [`Self::verify_hmac_signature`].
    pub fn evaluate_release_with_key(
        &self,
        policy: &ValidationPolicy,
        hmac_key: Option<&[u8]>,
    ) -> ReleaseDecision {
        let policy_report = self.evaluate_policy_with_key(policy, hmac_key);
        let verdict = if self.overall_verdict == VerificationVerdict::SolverError
            || policy_report
                .violations
                .iter()
                .any(|v| v.code == "SOLVER_ERROR_PRESERVED")
        {
            VerificationVerdict::SolverError
        } else if self.overall_verdict == VerificationVerdict::Fail
            || policy_report
                .violations
                .iter()
                .any(|v| v.code == "PHYSICAL_TEST_FAILED")
        {
            VerificationVerdict::Fail
        } else if !policy_report.compliant || !self.release_allowed {
            VerificationVerdict::NotVerified
        } else {
            VerificationVerdict::Pass
        };
        let release_allowed =
            policy_report.compliant && self.release_allowed && verdict == VerificationVerdict::Pass;
        ReleaseDecision {
            verdict,
            release_allowed,
            policy_report,
        }
    }

    /// Audits this Evidence Graph against a strict [`ValidationPolicy`] — checking
    /// certificate integrity, optional HMAC signature, staleness, preserved solver errors,
    /// physical test consistency, pass status, per-node validation rigor, and uncertainty caps.
    pub fn evaluate_policy(&self, policy: &ValidationPolicy) -> PolicyEvaluationReport {
        self.evaluate_policy_with_key(policy, None)
    }

    /// Audits this Evidence Graph against [`ValidationPolicy`], optionally verifying the HMAC-SHA256
    /// certificate signature cryptographically when `hmac_key` is provided.
    pub fn evaluate_policy_with_key(
        &self,
        policy: &ValidationPolicy,
        hmac_key: Option<&[u8]>,
    ) -> PolicyEvaluationReport {
        let mut violations = Vec::new();
        let certificate_intact = self.verify_certificate_integrity();
        if policy.require_valid_certificate && !certificate_intact {
            violations.push(PolicyViolation {
                node_id: NODE_RELEASE_GATE.into(),
                code: "CERTIFICATE_TAMPERED".into(),
                message_de: "SHA-256-Evidenzzertifikat stimmt nicht mit dem aktuellen Graph-Zustand ueberein (Manipulation oder unversiegelte Aenderung).".into(),
            });
        }
        if policy.require_signed_certificate {
            match self.certificate_hmac_sha256.as_deref() {
                None => {
                    violations.push(PolicyViolation {
                        node_id: NODE_RELEASE_GATE.into(),
                        code: "SIGNATURE_MISSING".into(),
                        message_de: "Policy verlangt eine kryptografische HMAC-SHA256-Signatur auf dem Evidenzzertifikat.".into(),
                    });
                }
                Some(sig) if sig.len() != 64 || !sig.bytes().all(|b| b.is_ascii_hexdigit()) => {
                    violations.push(PolicyViolation {
                        node_id: NODE_RELEASE_GATE.into(),
                        code: "SIGNATURE_INVALID".into(),
                        message_de: "HMAC-SHA256-Signatur hat ein ungueltiges Format (erwartet 64 Hex-Zeichen).".into(),
                    });
                }
                Some(_) => {
                    if let Some(key) = hmac_key {
                        if !self.verify_certificate_signature(key) {
                            violations.push(PolicyViolation {
                                node_id: NODE_RELEASE_GATE.into(),
                                code: "SIGNATURE_INVALID".into(),
                                message_de: "Kryptografische HMAC-SHA256-Signaturpruefung fehlgeschlagen (Schluessel oder Inhalt stimmt nicht ueberein).".into(),
                            });
                        }
                    } else {
                        violations.push(PolicyViolation {
                            node_id: NODE_RELEASE_GATE.into(),
                            code: "SIGNATURE_KEY_MISSING".into(),
                            message_de: "Policy verlangt kryptografische HMAC-SHA256-Verifikation, aber kein Pruefschluessel (hmac_key) wurde uebergeben.".into(),
                        });
                    }
                }
            }
        }

        if policy.require_manufacturer_spec && self.manufacturer_spec.is_none() {
            violations.push(PolicyViolation {
                node_id: NODE_RELEASE_GATE.into(),
                code: "MANUFACTURER_SPEC_MISSING".into(),
                message_de: "Policy verlangt eine revisionsgebundene Herstellerspezifikation (ManufacturerSpecBinding mit Produktrevision & Datenblatt-SHA256).".into(),
            });
        }
        if let Some(ref spec) = self.manufacturer_spec {
            let spec_errs = spec.validate_integrity();
            if !spec_errs.is_empty() {
                violations.push(PolicyViolation {
                    node_id: NODE_RELEASE_GATE.into(),
                    code: "MANUFACTURER_SPEC_INVALID".into(),
                    message_de: format!(
                        "Ungueltige Herstellerspezifikation ({} Rev. {}): {}",
                        spec.product_code,
                        spec.product_revision,
                        spec_errs.join("; ")
                    ),
                });
            }
        }

        // Verify every map key in `self.nodes` matches its inner `node.id` so key-shifting attacks
        // can NEVER substitute one analysis node for another under policy lookup.
        for (map_key, node) in &self.nodes {
            if map_key != &node.id.0 {
                violations.push(PolicyViolation {
                    node_id: map_key.clone(),
                    code: "NODE_ID_MISMATCH".into(),
                    message_de: format!(
                        "Evidenz-Map-Schluessel '{}' stimmt nicht mit Knoten-ID '{}' ueberein (moegliche Schluessel-Manipulation).",
                        map_key, node.id.0
                    ),
                });
            }
        }

        // Check all root input nodes (especially `NODE_GEOMETRY` on `geometry_stale`) when
        // `policy.forbid_stale` is enabled so stale parametric geometry ALWAYS blocks policy pass.
        let root_ids = [
            NODE_GEOMETRY,
            NODE_MATERIAL,
            NODE_THERMAL,
            NODE_KINEMATICS,
            NODE_CLAMPING_LOADS,
            NODE_REQUIREMENTS,
        ];
        if policy.forbid_stale {
            for rid in &root_ids {
                if let Some(rn) = self.nodes.get(*rid) {
                    if rn.status == EvidenceStatus::Stale {
                        violations.push(PolicyViolation {
                            node_id: rn.id.0.clone(),
                            code: "STALE_EVIDENCE".into(),
                            message_de: format!(
                                "Eingabeknoten '{}' ist veraltet (Stale) — Neuberechnung/Behebung vor Freigabe erforderlich.",
                                rn.id.0
                            ),
                        });
                    }
                }
            }
        }

        let analysis_ids = [
            NODE_WALL_THICKNESS,
            NODE_BALANCING,
            NODE_ROTORDYNAMICS,
            NODE_CLAMPING,
            NODE_MONTE_CARLO,
        ];
        let mut lowest_level = ValidationLevel::PhysicallyValidated;

        for aid in &analysis_ids {
            let Some(node) = self.nodes.get(*aid) else {
                lowest_level = ValidationLevel::AnalyticalEstimate;
                violations.push(PolicyViolation {
                    node_id: (*aid).to_string(),
                    code: "MISSING_NODE".into(),
                    message_de: format!("Pflicht-Evidenzknoten '{aid}' fehlt im Nachweisgraph."),
                });
                continue;
            };
            if node.validation < lowest_level {
                lowest_level = node.validation;
            }
            if node.solver_verdict == VerificationVerdict::SolverError {
                violations.push(PolicyViolation {
                    node_id: node.id.0.clone(),
                    code: "SOLVER_ERROR_PRESERVED".into(),
                    message_de: format!(
                        "Knoten '{}' meldet unveraenderten SolverError (auch ein Pruefbericht darf Solver-Fehler nicht verdecken).",
                        node.id.0
                    ),
                });
            }
            let mut active_physical_fail_for_rev = false;
            if let Some(ref pv) = node.physical_validation {
                if !pv.passed_physical_test {
                    if pv.bound_input_hash == node.input_hash {
                        active_physical_fail_for_rev = true;
                    }
                    violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "PHYSICAL_TEST_FAILED".into(),
                        message_de: format!(
                            "Physischer Pruefbericht '{}' fuer Knoten '{}' war FAIL.",
                            pv.test_report_ref, node.id.0
                        ),
                    });
                }
                if pv.bound_input_hash != node.input_hash {
                    violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "PHYSICAL_TEST_STALE".into(),
                        message_de: format!(
                            "Physischer Pruefbericht '{}' gehoert zu einer veralteten Eingabe-Revision.",
                            pv.test_report_ref
                        ),
                    });
                }
                if let Some(ref cert) = pv.calibration {
                    if let Err(err) = cert.validate() {
                        violations.push(PolicyViolation {
                            node_id: node.id.0.clone(),
                            code: "CALIBRATION_CERTIFICATE_INVALID".into(),
                            message_de: format!(
                                "Kalibrierzertifikat in Pruefbericht '{}' fuer Knoten '{}' ungueltig: {err}",
                                pv.test_report_ref, node.id.0
                            ),
                        });
                    }
                }
            }
            // Verify append-only hash-chain integrity of `physical_validation_history` AND detect
            // BOTH conflicting PASS-after-FAIL AND edit+revert replays of a previously failed revision!
            let mut expected_prev_hash: Option<String> = None;
            let mut history_chain_ok = true;
            let mut has_failed_for_current_rev = false;
            for (idx, rec) in node.physical_validation_history.iter().enumerate() {
                if rec.sequence != (idx as u64) + 1 || rec.prev_record_sha256 != expected_prev_hash
                {
                    history_chain_ok = false;
                }
                if !rec.passed_physical_test && rec.bound_input_hash == node.input_hash {
                    has_failed_for_current_rev = true;
                }
                expected_prev_hash = Some(ContentHash::from_json(rec).0);
            }
            if !history_chain_ok {
                violations.push(PolicyViolation {
                    node_id: node.id.0.clone(),
                    code: "PHYSICAL_HISTORY_TAMPERED".into(),
                    message_de: format!(
                        "Hash-Kette der physischen Pruefhistorie fuer Knoten '{}' ist beschaedigt oder manipuliert.",
                        node.id.0
                    ),
                });
            }
            if has_failed_for_current_rev {
                if node.physical_validation.as_ref().is_some_and(|pv| {
                    pv.passed_physical_test && pv.bound_input_hash == node.input_hash
                }) {
                    violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "PHYSICAL_TEST_CONFLICT".into(),
                        message_de: format!(
                            "Knoten '{}' besitzt einen frueheren physischen FAIL-Pruefbericht auf derselben unveraenderten Eingabe-Revision — ein spaeteres PASS darf ein FAIL ohne Konstruktionsaenderung nicht stillschweigend ueberschreiben.",
                            node.id.0
                        ),
                    });
                } else if !active_physical_fail_for_rev {
                    violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "PHYSICAL_TEST_FAILED".into(),
                        message_de: format!(
                            "Knoten '{}' besitzt einen unveraenderten historischen physischen FAIL-Pruefbericht fuer diese Eingabe-Revision (Rueckkehr auf fehlerhafte Revision blockiert).",
                            node.id.0
                        ),
                    });
                }
            }
            if policy.forbid_stale && node.status == EvidenceStatus::Stale {
                violations.push(PolicyViolation {
                    node_id: node.id.0.clone(),
                    code: "STALE_EVIDENCE".into(),
                    message_de: format!(
                        "Knoten '{}' ist veraltet (Stale) — Neuberechnung nach Parameteraenderung erforderlich.",
                        node.id.0
                    ),
                });
            }
            if policy.require_all_pass
                && (node.verdict != VerificationVerdict::Pass
                    || node.status != EvidenceStatus::Valid)
            {
                violations.push(PolicyViolation {
                    node_id: node.id.0.clone(),
                    code: "VERDICT_NOT_PASS".into(),
                    message_de: format!(
                        "Knoten '{}' hat Status {:?} / Verdict {:?} (PASS erforderlich).",
                        node.id.0, node.status, node.verdict
                    ),
                });
            }
            let required_level = policy
                .per_node_min_level
                .get(*aid)
                .copied()
                .map(|per_node| per_node.max(policy.min_validation_level))
                .unwrap_or(policy.min_validation_level);
            if node.validation < required_level {
                violations.push(PolicyViolation {
                    node_id: node.id.0.clone(),
                    code: "VALIDATION_LEVEL_TOO_LOW".into(),
                    message_de: format!(
                        "Knoten '{}' erreicht nur {:?}, Policy '{}' verlangt mindestens {:?}.",
                        node.id.0, node.validation, policy.name, required_level
                    ),
                });
            }
            if policy.require_calibrated_physical_certificates
                && required_level == ValidationLevel::PhysicallyValidated
                && node
                    .physical_validation
                    .as_ref()
                    .and_then(|pv| pv.calibration.as_ref())
                    .is_none()
            {
                violations.push(PolicyViolation {
                    node_id: node.id.0.clone(),
                    code: "CALIBRATION_CERTIFICATE_MISSING".into(),
                    message_de: format!(
                        "Policy '{}' verlangt ein gueltiges Kalibrierzertifikat mit Messdaten (PhysicalCalibrationCertificate) fuer Knoten '{}'.",
                        policy.name, node.id.0
                    ),
                });
            }
            if let Some(&max_u) = policy.max_node_uncertainty.get(*aid) {
                match node.uncertainty.expanded_uncertainty {
                    Some(u) if u.is_finite() && u <= max_u => {}
                    Some(u) => violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "UNCERTAINTY_EXCEEDED".into(),
                        message_de: format!(
                            "Knoten '{}': Unsicherheit {:.4} {} ueberschreitet Policy-Limit {:.4} {}.",
                            node.id.0, u, node.uncertainty.unit, max_u, node.uncertainty.unit
                        ),
                    }),
                    None => violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "UNCERTAINTY_MISSING".into(),
                        message_de: format!(
                            "Knoten '{}' weist keine quantifizierte Mess-/Modellunsicherheit aus.",
                            node.id.0
                        ),
                    }),
                }
            }
            if let Some(&max_mod) = policy.max_model_uncertainty.get(*aid) {
                let u_mod_opt = node
                    .uncertainty
                    .model_uncertainty
                    .or(node.uncertainty.expanded_uncertainty);
                let unit_lbl = node
                    .uncertainty
                    .model_unit
                    .as_deref()
                    .unwrap_or(node.uncertainty.unit.as_str());
                match u_mod_opt {
                    Some(u) if u.is_finite() && u <= max_mod => {}
                    Some(u) => violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "MODEL_UNCERTAINTY_EXCEEDED".into(),
                        message_de: format!(
                            "Knoten '{}': Modellunsicherheit {:.4} {} ueberschreitet Limit {:.4} {}.",
                            node.id.0, u, unit_lbl, max_mod, unit_lbl
                        ),
                    }),
                    None => violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "MODEL_UNCERTAINTY_MISSING".into(),
                        message_de: format!(
                            "Knoten '{}' weist keine quantifizierte Modellunsicherheit aus.",
                            node.id.0
                        ),
                    }),
                }
            }
            if let Some(&max_meas) = policy.max_measurement_uncertainty.get(*aid) {
                let unit_lbl = node
                    .uncertainty
                    .measurement_unit
                    .as_deref()
                    .unwrap_or(node.uncertainty.unit.as_str());
                match node.uncertainty.measurement_uncertainty {
                    Some(u) if u.is_finite() && u <= max_meas => {}
                    Some(u) => violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "MEASUREMENT_UNCERTAINTY_EXCEEDED".into(),
                        message_de: format!(
                            "Knoten '{}': Physische Messunsicherheit {:.4} {} ueberschreitet Limit {:.4} {}.",
                            node.id.0, u, unit_lbl, max_meas, unit_lbl
                        ),
                    }),
                    None => violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "MEASUREMENT_UNCERTAINTY_MISSING".into(),
                        message_de: format!(
                            "Knoten '{}' besitzt keine physische Messunsicherheit (Pruefstand-Validierung fehlt).",
                            node.id.0
                        ),
                    }),
                }
            }
        }

        let compliant = violations.is_empty();
        let summary_de = if compliant {
            format!(
                "POLICY PASS '{}': Alle 5 Evidenzknoten erfuellen Freigabestufe {:?}, Zertifikat integer.",
                policy.name, lowest_level
            )
        } else {
            format!(
                "POLICY BLOCKED '{}': {} Verstoss/Verstoesse (niedrigste Stufe: {:?}, Zertifikat={}).",
                policy.name,
                violations.len(),
                lowest_level,
                if certificate_intact { "OK" } else { "TAMPERED" }
            )
        };

        PolicyEvaluationReport {
            policy_name: policy.name.clone(),
            compliant,
            certificate_intact,
            lowest_validation_level: lowest_level,
            violations,
            summary_de,
        }
    }
}

fn wall_thickness_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::wall_thickness::analyze_wall_thickness_with_brep",
        "2-stage 3D DDA ray-cast + OCCT BRepExtrema/SolidClassifier analytical ligament check",
    )
}

fn balancing_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::metrology::compute_balancing_report",
        "OCCT 3x3 inertia tensor + ISO 21940-11 2-plane static & couple balance",
    )
}

fn rotordynamics_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::rotordynamics::compute_campbell_diagram",
        "4-DOF gyroscopic rigid-rotor eigenvalue quadratic + bidirectional crossing search",
    )
}

fn clamping_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::clamping::analyze_clamping_system",
        "DIN 6386 wedge + centrifugal loss + Lamé thick-wall elasticity + operating envelope",
    )
}

fn monte_carlo_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::metrology::run_3d_tolerance_monte_carlo",
        "Deterministic PRNG 3D TIR vector stack-up + Wilson/one-sided 95% CI + ISO 22514-2 Cpk",
    )
}

fn release_gate_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::evidence::release_gate",
        "Strict worst-case verdict + certificate SHA-256 + policy validation",
    )
}

fn compute_wall_thickness_evidence(
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
    input_hash: &ContentHash,
    model_hash: &ContentHash,
) -> (
    EvidenceNodeRecord,
    Option<EngineeringEvidence<WallThicknessReport>>,
) {
    let deps = vec![
        EvidenceId::new(NODE_GEOMETRY),
        EvidenceId::new(NODE_REQUIREMENTS),
    ];
    let solver = wall_thickness_solver_identity();
    let assumptions = vec![ModelAssumption {
        id: "ASM-WT-COVERAGE".into(),
        description: "Globales PASS nur bei >=99% Stichproben-, >=80% Flaechenabdeckung und positivem Unsicherheits-Guard-Band.".into(),
        conservative: true,
    }];
    let Some(ref solid) = build.solid else {
        let rec = EvidenceNodeRecord {
            id: EvidenceId::new(NODE_WALL_THICKNESS),
            input_hash: input_hash.clone(),
            model_hash: model_hash.clone(),
            solver,
            dependencies: deps,
            uncertainty: UncertaintyBudget::from_model(
                None,
                "mm",
                2.0,
                vec!["Kein aktiver B-Rep-Koerper".into()],
            ),
            assumptions,
            validation: ValidationLevel::IndependentlyBenchmarked,
            status: EvidenceStatus::NotVerified,
            solver_verdict: VerificationVerdict::NotVerified,
            verdict: VerificationVerdict::NotVerified,
            key_metrics: BTreeMap::new(),
            physical_validation: None,
            physical_validation_history: Vec::new(),
            summary_de: "NOT_VERIFIED: Kein gueltiger B-Rep-Koerper vorhanden.".into(),
        };
        return (rec, None);
    };

    let wt = analyze_wall_thickness_with_brep(solid, &build.mesh, scenario.min_wall.0);
    let verdict = match wt.status {
        WallThicknessStatus::Pass => VerificationVerdict::Pass,
        WallThicknessStatus::Fail => VerificationVerdict::Fail,
        WallThicknessStatus::NotVerified => VerificationVerdict::NotVerified,
    };
    let status = verdict_to_status(verdict);
    let uncertainty = UncertaintyBudget::from_model(
        Some(wt.uncertainty_mm),
        "mm",
        2.0,
        vec![
            "Measured curved-face chordal sag".into(),
            "OCCT BRepExtrema cylinder-ligament cross-check".into(),
        ],
    );
    let metrics = BTreeMap::from([
        ("min_thickness_mm".into(), wt.min_thickness_mm),
        ("uncertainty_mm".into(), wt.uncertainty_mm),
        ("area_coverage_pct".into(), wt.area_coverage_pct),
        ("sampling_coverage_pct".into(), wt.sampling_coverage_pct),
    ]);
    let summary_de = wt.summary_de.clone();
    let rec = EvidenceNodeRecord {
        id: EvidenceId::new(NODE_WALL_THICKNESS),
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver: solver.clone(),
        dependencies: deps.clone(),
        uncertainty: uncertainty.clone(),
        assumptions: assumptions.clone(),
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        solver_verdict: verdict,
        verdict,
        key_metrics: metrics,
        physical_validation: None,
        physical_validation_history: Vec::new(),
        summary_de: summary_de.clone(),
    };
    let art = EngineeringEvidence {
        id: EvidenceId::new(NODE_WALL_THICKNESS),
        result: wt,
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver,
        dependencies: deps,
        uncertainty,
        assumptions,
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        verdict,
        summary_de,
    };
    (rec, Some(art))
}

fn compute_balancing_evidence(
    doc: &PartDocument,
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
    input_hash: &ContentHash,
    model_hash: &ContentHash,
) -> (
    EvidenceNodeRecord,
    Option<EngineeringEvidence<BalancingReport>>,
) {
    let deps = vec![
        EvidenceId::new(NODE_GEOMETRY),
        EvidenceId::new(NODE_MATERIAL),
        EvidenceId::new(NODE_KINEMATICS),
    ];
    let solver = balancing_solver_identity();
    let assumptions = vec![ModelAssumption {
        id: "ASM-BAL-RIGID".into(),
        description: "Starrer Rotor nach ISO 21940-11 bei homogener Werkstoffdichte.".into(),
        conservative: true,
    }];
    let Some(ref solid) = build.solid else {
        let rec = EvidenceNodeRecord {
            id: EvidenceId::new(NODE_BALANCING),
            input_hash: input_hash.clone(),
            model_hash: model_hash.clone(),
            solver,
            dependencies: deps,
            uncertainty: UncertaintyBudget::from_model(
                None,
                "mm/s",
                2.0,
                vec!["Kein aktiver B-Rep-Koerper".into()],
            ),
            assumptions,
            validation: ValidationLevel::IndependentlyBenchmarked,
            status: EvidenceStatus::NotVerified,
            solver_verdict: VerificationVerdict::NotVerified,
            verdict: VerificationVerdict::NotVerified,
            key_metrics: BTreeMap::new(),
            physical_validation: None,
            physical_validation_history: Vec::new(),
            summary_de: "NOT_VERIFIED: Kein gueltiger B-Rep-Koerper vorhanden.".into(),
        };
        return (rec, None);
    };

    let inertia = solid.inertia_tensor();
    let target_grade = Iso1940Grade::G2_5;
    let rep = compute_balancing_report(
        &build.mass_props,
        &inertia,
        doc.material.density_g_cm3(),
        scenario.spin_axis,
        [0.0, 0.0, 0.0],
        scenario.operating_rpm.0,
        target_grade,
        None,
    );
    let verdict = match rep.status {
        MetrologyStatus::Pass => VerificationVerdict::Pass,
        MetrologyStatus::Fail => VerificationVerdict::Fail,
        MetrologyStatus::NotVerified => VerificationVerdict::NotVerified,
    };
    let status = verdict_to_status(verdict);
    let g_unc_mm_s = (rep.numerical_uncertainty_um * 1e-3) * rep.omega_rad_s;
    let uncertainty = UncertaintyBudget::from_model(
        Some(g_unc_mm_s),
        "mm/s",
        2.0,
        vec!["OCCT volume/inertia integration numerical tolerance".into()],
    );
    let metrics = BTreeMap::from([
        ("mass_kg".into(), rep.mass_kg),
        ("dynamic_g_value_mm_s".into(), rep.dynamic_g_value_mm_s),
        ("g_limit_mm_s".into(), target_grade.max_mm_s()),
        (
            "numerical_uncertainty_um".into(),
            rep.numerical_uncertainty_um,
        ),
    ]);
    let summary_de = format!(
        "{:?}: G_dyn={:.3} mm/s (Grenze {:.2} mm/s, Masse {:.3} kg)",
        rep.status,
        rep.dynamic_g_value_mm_s,
        target_grade.max_mm_s(),
        rep.mass_kg
    );
    let rec = EvidenceNodeRecord {
        id: EvidenceId::new(NODE_BALANCING),
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver: solver.clone(),
        dependencies: deps.clone(),
        uncertainty: uncertainty.clone(),
        assumptions: assumptions.clone(),
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        solver_verdict: verdict,
        verdict,
        key_metrics: metrics,
        physical_validation: None,
        physical_validation_history: Vec::new(),
        summary_de: summary_de.clone(),
    };
    let art = EngineeringEvidence {
        id: EvidenceId::new(NODE_BALANCING),
        result: rep,
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver,
        dependencies: deps,
        uncertainty,
        assumptions,
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        verdict,
        summary_de,
    };
    (rec, Some(art))
}

fn compute_rotordynamics_evidence(
    doc: &PartDocument,
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
    input_hash: &ContentHash,
    model_hash: &ContentHash,
) -> (
    EvidenceNodeRecord,
    Option<EngineeringEvidence<CampbellReport>>,
) {
    let deps = vec![
        EvidenceId::new(NODE_GEOMETRY),
        EvidenceId::new(NODE_MATERIAL),
        EvidenceId::new(NODE_KINEMATICS),
    ];
    let solver = rotordynamics_solver_identity();
    let assumptions = vec![ModelAssumption {
        id: "ASM-ROTOR-4DOF".into(),
        description:
            "4-DOF-Kreiselmodell mit isotroper Lagersteifigkeit ohne innere Strukturdaempfung."
                .into(),
        conservative: false,
    }];
    let Some(ref solid) = build.solid else {
        let rec = EvidenceNodeRecord {
            id: EvidenceId::new(NODE_ROTORDYNAMICS),
            input_hash: input_hash.clone(),
            model_hash: model_hash.clone(),
            solver,
            dependencies: deps,
            uncertainty: UncertaintyBudget::from_model(
                None,
                "Hz",
                2.0,
                vec!["Kein aktiver B-Rep-Koerper".into()],
            ),
            assumptions,
            validation: ValidationLevel::IndependentlyBenchmarked,
            status: EvidenceStatus::NotVerified,
            solver_verdict: VerificationVerdict::NotVerified,
            verdict: VerificationVerdict::NotVerified,
            key_metrics: BTreeMap::new(),
            physical_validation: None,
            physical_validation_history: Vec::new(),
            summary_de: "NOT_VERIFIED: Kein gueltiger B-Rep-Koerper vorhanden.".into(),
        };
        return (rec, None);
    };

    let inertia = solid.inertia_tensor();
    let max_rpm = scenario
        .effective_manufacturer_max_rpm()
        .unwrap_or(scenario.operating_rpm.0 * 2.0)
        .max(scenario.operating_rpm.0 * 2.0);
    let camp_cfg = CampbellConfig {
        spin_axis: scenario.spin_axis,
        operating_rpm: scenario.operating_rpm.0,
        max_rpm,
        bearing_stiffness_n_mm: scenario.bearing_stiffness_n_mm,
        overhang_mm: scenario.overhang.0,
        ..Default::default()
    };
    let cb = compute_campbell_diagram(
        &build.mass_props,
        &inertia,
        doc.material.density_g_cm3(),
        &camp_cfg,
    );
    let verdict = match cb.status {
        CampbellStatus::Pass => VerificationVerdict::Pass,
        CampbellStatus::Fail => VerificationVerdict::Fail,
        CampbellStatus::NotVerified => VerificationVerdict::NotVerified,
    };
    let status = verdict_to_status(verdict);
    let uncertainty = UncertaintyBudget::from_model(
        Some(cb.operating_point.mode1_backward_hz * 0.05),
        "Hz",
        2.0,
        vec!["Bearing stiffness uncertainty (+/-10% k -> ~5% f_n)".into()],
    );
    let mut metrics = BTreeMap::from([
        ("rotor_mass_kg".into(), cb.rotor_mass_kg),
        ("mode1_bwd_hz".into(), cb.operating_point.mode1_backward_hz),
        ("mode1_fwd_hz".into(), cb.operating_point.mode1_forward_hz),
        (
            "verified_clearance_pct".into(),
            cb.verified_clearance_above_op_pct,
        ),
    ]);
    if let Some(m) = cb.separation_margin_pct {
        metrics.insert("separation_margin_pct".into(), m);
    }
    let summary_de = cb.summary_de.clone();
    let rec = EvidenceNodeRecord {
        id: EvidenceId::new(NODE_ROTORDYNAMICS),
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver: solver.clone(),
        dependencies: deps.clone(),
        uncertainty: uncertainty.clone(),
        assumptions: assumptions.clone(),
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        solver_verdict: verdict,
        verdict,
        key_metrics: metrics,
        physical_validation: None,
        physical_validation_history: Vec::new(),
        summary_de: summary_de.clone(),
    };
    let art = EngineeringEvidence {
        id: EvidenceId::new(NODE_ROTORDYNAMICS),
        result: cb,
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver,
        dependencies: deps,
        uncertainty,
        assumptions,
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        verdict,
        summary_de,
    };
    (rec, Some(art))
}

fn compute_clamping_evidence(
    doc: &PartDocument,
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
    input_hash: &ContentHash,
    model_hash: &ContentHash,
) -> (
    EvidenceNodeRecord,
    Option<EngineeringEvidence<ClampingAnalysisReport>>,
) {
    let deps = vec![
        EvidenceId::new(NODE_GEOMETRY),
        EvidenceId::new(NODE_MATERIAL),
        EvidenceId::new(NODE_THERMAL),
        EvidenceId::new(NODE_KINEMATICS),
        EvidenceId::new(NODE_CLAMPING_LOADS),
    ];
    let solver = clamping_solver_identity();
    let assumptions = vec![
        ModelAssumption {
            id: "ASM-CLAMP-FRIC".into(),
            description: format!(
                "Konservative Reibwert-Unsicherheit +/-{:.1}% im unteren Grenzsicherheitsfaktor beruecksichtigt.",
                scenario.friction_uncertainty_pct
            ),
            conservative: true,
        },
        ModelAssumption {
            id: "ASM-CLAMP-LAME".into(),
            description: "Achsensymmetrische ebene Lamé-Pressung am zylindrischen Werkstueck.".into(),
            conservative: false,
        },
    ];
    let eff_mfg_rpm = scenario.effective_manufacturer_max_rpm();
    // Infer actual chuck dimensions, segment mass & CG radius from the live part geometry
    // (matching `evaluate_coupled_engineering_envelope` so both engines agree 100%).
    let mut ccfg = crate::clamping::infer_clamping_config_from_part(doc, build);
    ccfg.axial_draw_force_n = scenario.axial_draw_force.0;
    ccfg.cone_half_angle_deg = scenario.cone_half_angle_deg;
    ccfg.operating_rpm = scenario.operating_rpm.0;
    ccfg.manufacturer_max_rpm = eff_mfg_rpm;
    ccfg.max_rpm = eff_mfg_rpm
        .map(|r| (r * 1.25).max(scenario.operating_rpm.0 * 1.5))
        .unwrap_or((scenario.operating_rpm.0 * 2.0).max(12_000.0));
    ccfg.workpiece_od_mm = scenario.workpiece_od.0;
    ccfg.workpiece_id_mm = scenario.workpiece_id.0;
    ccfg.workpiece_friction_mu = scenario.workpiece_friction_mu;
    ccfg.friction_uncertainty_pct = scenario.friction_uncertainty_pct;
    ccfg.cutting_torque_nm = scenario.cutting_torque.0;
    ccfg.axial_cutting_force_n = scenario.axial_cutting_force.0;
    ccfg.delta_temp_c = scenario.delta_temp_k.0;
    ccfg.chuck_material = doc.material;
    ccfg.workpiece_material = scenario.workpiece_material;
    let spec_violations: Vec<String> = scenario
        .manufacturer_spec
        .as_ref()
        .map(|spec| spec.check_scenario_compliance(scenario))
        .unwrap_or_default();
    match analyze_clamping_system(&ccfg) {
        Ok(rep) => {
            let mut extra_spec_violations = spec_violations;
            if let Some(ref spec) = scenario.manufacturer_spec {
                if let Some(fmax) = spec.max_clamping_force_n {
                    let static_peak_n =
                        (rep.static_radial_force_n + rep.thermal_radial_shift_n).max(0.0);
                    let peak_radial_n = rep
                        .operating_point
                        .effective_radial_force_n
                        .max(static_peak_n);
                    if peak_radial_n > fmax.0 + 1e-6 {
                        extra_spec_violations.push(format!(
                            "Herstellerspezifikation {} Rev. {}: Maximale Spannkraft {:.0} N (Statisch/Betrieb) > max_clamping_force_n {:.0} N.",
                            spec.product_code,
                            spec.product_revision,
                            peak_radial_n,
                            fmax.0
                        ));
                    }
                }
            }
            let verdict = if !extra_spec_violations.is_empty() {
                VerificationVerdict::Fail
            } else {
                match rep.verdict {
                    ClampingVerdict::Pass => VerificationVerdict::Pass,
                    ClampingVerdict::Fail => VerificationVerdict::Fail,
                    ClampingVerdict::NotVerified => VerificationVerdict::NotVerified,
                }
            };
            let status = verdict_to_status(verdict);
            let unc_force = (rep.operating_point.effective_radial_force_n
                * (scenario.friction_uncertainty_pct / 100.0))
                .abs();
            let uncertainty = UncertaintyBudget::from_model(
                Some(unc_force),
                "N",
                2.0,
                vec!["Wedge & workpiece friction variation".into()],
            );
            let mut metrics = BTreeMap::from([
                (
                    "radial_force_n".into(),
                    rep.operating_point.effective_radial_force_n,
                ),
                (
                    "grip_safety_factor".into(),
                    rep.operating_point.grip_safety_factor,
                ),
                (
                    "conservative_grip_safety_factor".into(),
                    rep.operating_point.conservative_grip_safety_factor,
                ),
                (
                    "crush_safety_factor".into(),
                    rep.operating_point.crush_safety_factor,
                ),
                (
                    "estimated_grip_limit_rpm".into(),
                    rep.estimated_grip_limit_rpm,
                ),
            ]);
            if let Some(max_env) = rep.operating_envelope.max_safe_envelope_rpm {
                metrics.insert("max_safe_envelope_rpm".into(), max_env);
            }
            let summary_de = if extra_spec_violations.is_empty() {
                rep.summary_de.clone()
            } else {
                format!(
                    "FAIL: {} | {}",
                    extra_spec_violations.join("; "),
                    rep.summary_de
                )
            };
            let rec = EvidenceNodeRecord {
                id: EvidenceId::new(NODE_CLAMPING),
                input_hash: input_hash.clone(),
                model_hash: model_hash.clone(),
                solver: solver.clone(),
                dependencies: deps.clone(),
                uncertainty: uncertainty.clone(),
                assumptions: assumptions.clone(),
                validation: ValidationLevel::IndependentlyBenchmarked,
                status,
                solver_verdict: verdict,
                verdict,
                key_metrics: metrics,
                physical_validation: None,
                physical_validation_history: Vec::new(),
                summary_de: summary_de.clone(),
            };
            let art = EngineeringEvidence {
                id: EvidenceId::new(NODE_CLAMPING),
                result: rep,
                input_hash: input_hash.clone(),
                model_hash: model_hash.clone(),
                solver,
                dependencies: deps,
                uncertainty,
                assumptions,
                validation: ValidationLevel::IndependentlyBenchmarked,
                status,
                verdict,
                summary_de,
            };
            (rec, Some(art))
        }
        Err(e) => {
            let rec = EvidenceNodeRecord {
                id: EvidenceId::new(NODE_CLAMPING),
                input_hash: input_hash.clone(),
                model_hash: model_hash.clone(),
                solver,
                dependencies: deps,
                uncertainty: UncertaintyBudget::from_model(None, "N", 2.0, vec![e.clone()]),
                assumptions,
                validation: ValidationLevel::IndependentlyBenchmarked,
                status: EvidenceStatus::SolverError,
                solver_verdict: VerificationVerdict::SolverError,
                verdict: VerificationVerdict::SolverError,
                key_metrics: BTreeMap::new(),
                physical_validation: None,
                physical_validation_history: Vec::new(),
                summary_de: format!("SolverError: {e}"),
            };
            (rec, None)
        }
    }
}

fn compute_monte_carlo_evidence(
    doc: &PartDocument,
    scenario: &EngineeringScenario,
    input_hash: &ContentHash,
    model_hash: &ContentHash,
) -> (EvidenceNodeRecord, EngineeringEvidence<MonteCarlo3DReport>) {
    let deps = vec![
        EvidenceId::new(NODE_MATERIAL),
        EvidenceId::new(NODE_THERMAL),
        EvidenceId::new(NODE_KINEMATICS),
        EvidenceId::new(NODE_CLAMPING_LOADS),
        EvidenceId::new(NODE_REQUIREMENTS),
    ];
    let solver = monte_carlo_solver_identity();
    let alpha = doc.material.thermal_expansion_per_k();
    let wp_od_mm = scenario.workpiece_od.0;
    let delta_t = scenario.delta_temp_k.0;
    let thermal_drift_um = if alpha.is_finite()
        && alpha >= 0.0
        && wp_od_mm.is_finite()
        && wp_od_mm > 0.0
        && delta_t.is_finite()
    {
        let raw = alpha * scenario.workpiece_od.micrometers() * 0.5 * delta_t.abs() * 0.35;
        if raw.is_finite() {
            raw.max(0.5)
        } else {
            f64::NAN
        }
    } else {
        f64::NAN
    };
    let mut mc_cfg = MonteCarlo3DConfig {
        eval_overhang_mm: scenario.overhang.0,
        target_max_tir_um: scenario.target_max_tir_um,
        ..Default::default()
    };
    for src in &mut mc_cfg.sources {
        if src.kind == Tolerance3DKind::ThermalDrift {
            src.tol_3sigma_um = thermal_drift_um;
        }
    }
    let mc = run_3d_tolerance_monte_carlo(&mc_cfg);
    let verdict = match mc.status {
        MetrologyStatus::Pass => VerificationVerdict::Pass,
        MetrologyStatus::Fail => VerificationVerdict::Fail,
        MetrologyStatus::NotVerified => VerificationVerdict::NotVerified,
    };
    let status = verdict_to_status(verdict);
    let assumptions = vec![ModelAssumption {
        id: "ASM-MC-INDEP".into(),
        description: "Unabhaengige zentrierte Fertigungsverteilungen; 95%-Ausschuss-Obergrenze dokumentiert Nachweisgrenze bei N Stichproben.".into(),
        conservative: true,
    }];
    let uncertainty = UncertaintyBudget::from_model(
        Some(mc.reject_ppm_upper_95),
        "ppm (95% upper bound)",
        1.96,
        vec![format!(
            "Finite Monte-Carlo sample size N={}",
            mc.sample_count
        )],
    );
    let metrics = BTreeMap::from([
        ("p9973_tir_um".into(), mc.p9973_tir_um),
        ("cpk_quantile".into(), mc.cpk_quantile),
        ("reject_ppm_upper_95".into(), mc.reject_ppm_upper_95),
        ("coupled_thermal_drift_um".into(), thermal_drift_um),
    ]);
    let summary_de = mc.summary_de.clone();
    let rec = EvidenceNodeRecord {
        id: EvidenceId::new(NODE_MONTE_CARLO),
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver: solver.clone(),
        dependencies: deps.clone(),
        uncertainty: uncertainty.clone(),
        assumptions: assumptions.clone(),
        validation: ValidationLevel::AnalyticalEstimate,
        status,
        solver_verdict: verdict,
        verdict,
        key_metrics: metrics,
        physical_validation: None,
        physical_validation_history: Vec::new(),
        summary_de: summary_de.clone(),
    };
    let art = EngineeringEvidence {
        id: EvidenceId::new(NODE_MONTE_CARLO),
        result: mc,
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver,
        dependencies: deps,
        uncertainty,
        assumptions,
        validation: ValidationLevel::AnalyticalEstimate,
        status,
        verdict,
        summary_de,
    };
    (rec, art)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engineering::{Rpm, TemperatureDeltaK};
    use crate::MaterialKind;

    #[test]
    fn evidence_graph_invalidates_only_dependent_nodes_and_reuses_unaffected_results() {
        // 0. Asymmetric keyway flange MUST be caught by 2-plane balancing -> release_allowed == false!
        let asym_doc = PartDocument::sample_hainbuch_flange();
        let asym_build = asym_doc.rebuild(0.2);
        let asym_graph = EngineeringEvidenceGraph::build(
            &asym_doc,
            &asym_build,
            &EngineeringScenario::default(),
        );
        assert_eq!(
            asym_graph.nodes[NODE_BALANCING].verdict,
            VerificationVerdict::Fail,
            "Asymmetric keyway flange must fail ISO 21940-11 G2.5 dynamic balance"
        );
        assert!(!asym_graph.release_allowed);

        // 1. Balanced symmetric workholding chuck passes ALL 5 evidence nodes + release gate
        let sym_params = crate::workholding::WorkholdingCandidateParams {
            candidate_id: "SYM01".into(),
            outer_diameter_mm: 96.0,
            body_length_mm: 52.0,
            bore_diameter_mm: 44.0,
            wedge_angle_deg: 15.0,
            axial_draw_force_kn: 42.0,
            overhang_mm: 45.0,
            bolt_circle_dia_mm: 70.0,
            bolt_circle_hole_count: 6,
            bolt_hole_dia_mm: 8.4,
        };
        let mut doc = crate::workholding::build_workholding_part_document(
            &sym_params,
            MaterialKind::AlloySteel42CrMo4,
        );
        let build = doc.rebuild(0.2);
        let mut sc = EngineeringScenario::default();

        let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &sc);
        assert_eq!(
            graph.overall_verdict,
            VerificationVerdict::Pass,
            "Limiting: {:?}",
            graph.limiting_factors
        );
        assert!(graph.release_allowed);
        assert_eq!(graph.graph_certificate_sha256.len(), 64);
        assert_eq!(graph.nodes.len(), 12); // 6 inputs + 5 analyses + 1 release gate
        let cert_initial = graph.graph_certificate_sha256.clone();

        // 2. Refresh with ZERO changes reuses EVERY analysis & gate node!
        let r_noop = graph.refresh_incremental(&doc, &build, &sc);
        assert!(r_noop.changed_roots.is_empty());
        assert!(r_noop.recomputed_ids.is_empty());
        assert_eq!(r_noop.reused_ids.len(), 6);
        assert_eq!(graph.graph_certificate_sha256, cert_initial);

        // 3. Change ONLY temperature (+15 K -> +45 K):
        //    clamping, monte_carlo, release_gate recompute;
        //    wall_thickness, balancing, rotordynamics MUST be reused!
        sc.delta_temp_k = TemperatureDeltaK(45.0);
        let r_temp = graph.refresh_incremental(&doc, &build, &sc);
        assert_eq!(r_temp.changed_roots, vec![NODE_THERMAL.to_string()]);
        assert!(r_temp.reused_ids.contains(&NODE_WALL_THICKNESS.to_string()));
        assert!(r_temp.reused_ids.contains(&NODE_BALANCING.to_string()));
        assert!(r_temp.reused_ids.contains(&NODE_ROTORDYNAMICS.to_string()));
        assert!(r_temp.recomputed_ids.contains(&NODE_CLAMPING.to_string()));
        assert!(r_temp
            .recomputed_ids
            .contains(&NODE_MONTE_CARLO.to_string()));
        assert!(r_temp
            .recomputed_ids
            .contains(&NODE_RELEASE_GATE.to_string()));
        assert_ne!(graph.graph_certificate_sha256, cert_initial);

        // 4. Change ONLY material (Steel -> Aluminum6061):
        //    pure-geometry wall_thickness MUST stay valid & reused!
        doc.material = MaterialKind::Aluminum6061;
        let r_mat = graph.refresh_incremental(&doc, &build, &sc);
        assert_eq!(r_mat.changed_roots, vec![NODE_MATERIAL.to_string()]);
        assert!(r_mat.reused_ids.contains(&NODE_WALL_THICKNESS.to_string()));
        assert!(r_mat.recomputed_ids.contains(&NODE_BALANCING.to_string()));
        assert!(r_mat
            .recomputed_ids
            .contains(&NODE_ROTORDYNAMICS.to_string()));
        assert!(r_mat.recomputed_ids.contains(&NODE_CLAMPING.to_string()));

        // 5. Explicit invalidation marks downstream nodes Stale and blocks release_allowed!
        let stale = graph.invalidate_nodes(&[NODE_THERMAL]);
        assert!(stale.contains(&NODE_CLAMPING.to_string()));
        assert!(stale.contains(&NODE_RELEASE_GATE.to_string()));
        assert!(!stale.contains(&NODE_WALL_THICKNESS.to_string()));
        assert!(!graph.release_allowed);
        assert_eq!(
            graph.nodes[NODE_WALL_THICKNESS].status,
            EvidenceStatus::Valid
        );
        assert_eq!(graph.nodes[NODE_CLAMPING].status, EvidenceStatus::Stale);

        // 6. Exceeding manufacturer RPM blocks release_allowed even after full refresh
        sc.operating_rpm = Rpm(9_500.0);
        sc.manufacturer_max_rpm = Some(Rpm(8_000.0));
        let r_fail = graph.refresh_incremental(&doc, &build, &sc);
        assert_eq!(r_fail.overall_verdict, VerificationVerdict::Fail);
        assert!(!r_fail.release_allowed);
    }

    #[test]
    fn evidence_graph_enforces_validation_policies_physical_signoff_and_tamper_detection() {
        let sym_params = crate::workholding::WorkholdingCandidateParams {
            candidate_id: "POL01".into(),
            outer_diameter_mm: 96.0,
            body_length_mm: 52.0,
            bore_diameter_mm: 44.0,
            wedge_angle_deg: 15.0,
            axial_draw_force_kn: 42.0,
            overhang_mm: 45.0,
            bolt_circle_dia_mm: 70.0,
            bolt_circle_hole_count: 6,
            bolt_hole_dia_mm: 8.4,
        };
        let doc = crate::workholding::build_workholding_part_document(
            &sym_params,
            MaterialKind::AlloySteel42CrMo4,
        );
        let build = doc.rebuild(0.2);
        let mut sc = EngineeringScenario::default();
        let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &sc);

        assert!(graph.verify_certificate_integrity());

        // 1. Concept-design policy passes on fresh software-verified design
        let concept = graph.evaluate_policy(&ValidationPolicy::concept_design());
        assert!(concept.compliant, "{:?}", concept.violations);

        // 2. Safety-critical production policy MUST block software-only evidence!
        let prod_before = graph.evaluate_policy(&ValidationPolicy::safety_critical_production());
        assert!(!prod_before.compliant);
        assert!(prod_before
            .violations
            .iter()
            .any(|v| v.node_id == NODE_CLAMPING && v.code == "VALIDATION_LEVEL_TOO_LOW"));
        assert!(prod_before
            .violations
            .iter()
            .any(|v| v.node_id == NODE_BALANCING && v.code == "VALIDATION_LEVEL_TOO_LOW"));

        // 3. Recording physical test-rig protocols upgrades clamping, balancing, and Monte-Carlo
        graph
            .record_physical_validation(
                NODE_CLAMPING,
                "DIN6386-RIG-2026-041",
                Some(120.0),
                Some("N"),
                true,
            )
            .expect("record clamping physical validation");
        graph
            .record_physical_validation(
                NODE_BALANCING,
                "SCHENCK-ISO21940-2026-041",
                Some(0.05),
                Some("mm/s"),
                true,
            )
            .expect("record balancing physical validation");
        graph
            .record_physical_validation(
                NODE_MONTE_CARLO,
                "ZEISS-CMM-LOT-2026-041",
                Some(0.8),
                Some("um"),
                true,
            )
            .expect("record cmm physical validation");
        assert!(graph.verify_certificate_integrity());
        let prod_after = graph.evaluate_policy(&ValidationPolicy::safety_critical_production());
        assert!(
            prod_after.compliant,
            "Safety-critical production policy must pass after physical test sign-off: {:?}",
            prod_after.violations
        );

        // 4. Changing thermal load MUST invalidate clamping back to software-only validation
        //    so stale physical sign-off never silently carries over to a modified condition!
        sc.delta_temp_k = TemperatureDeltaK(50.0);
        let _ = graph.refresh_incremental(&doc, &build, &sc);
        assert_eq!(
            graph.nodes[NODE_BALANCING].validation,
            ValidationLevel::PhysicallyValidated,
            "Unaffected balancing physical validation must stay valid"
        );
        assert_ne!(
            graph.nodes[NODE_CLAMPING].validation,
            ValidationLevel::PhysicallyValidated,
            "Affected clamping node must lose physical validation after thermal change"
        );
        assert!(
            !graph
                .evaluate_policy(&ValidationPolicy::safety_critical_production())
                .compliant
        );

        // 5. Post-hoc tampering with a node verdict, key_metric, or physical report MUST trip integrity!
        let mut tampered = graph.clone();
        tampered.release_allowed = !tampered.release_allowed;
        assert!(!tampered.verify_certificate_integrity());
        let tampered_eval = tampered.evaluate_policy(&ValidationPolicy::concept_design());
        assert!(!tampered_eval.compliant);
        assert!(!tampered_eval.certificate_intact);
        assert!(tampered_eval
            .violations
            .iter()
            .any(|v| v.code == "CERTIFICATE_TAMPERED"));

        // 5b. FIX-12: Tampering with a physical test report ref OR a key_metric MUST ALSO trip integrity,
        //     and HMAC-SHA256 signature catches even a forged re-hash!
        let secret_key = b"hainbuch-qa-test-signing-key-2026";
        let mut signed = graph.clone();
        signed
            .sign_certificate_hmac("QA-LAB-01", secret_key)
            .expect("sign evidence graph");
        assert!(signed.verify_certificate_signature(secret_key));
        assert!(!signed.verify_certificate_signature(b"wrong-secret-key-2026"));

        let mut forged = signed.clone();
        if let Some(ref mut pv) = forged
            .nodes
            .get_mut(NODE_BALANCING)
            .unwrap()
            .physical_validation
        {
            pv.test_report_ref = "FORGED-REPORT-999".into();
        }
        assert!(
            !forged.verify_certificate_integrity(),
            "Altering physical test_report_ref must fail SHA-256 certificate integrity"
        );
        // Even if attacker recomputes unkeyed SHA-256, HMAC signature MUST still catch forgery!
        forged.graph_certificate_sha256 = forged.compute_certificate_sha256();
        assert!(forged.verify_certificate_integrity());
        assert!(
            !forged.verify_certificate_signature(secret_key),
            "HMAC signature must reject forged graph + forged SHA-256!"
        );

        // 6. FIX-03 & FIX-04: Positive physical report MUST NEVER erase an underlying SolverError!
        let mut err_graph = graph.clone();
        {
            let cn = err_graph.nodes.get_mut(NODE_CLAMPING).unwrap();
            cn.solver_verdict = VerificationVerdict::SolverError;
            cn.verdict = VerificationVerdict::SolverError;
            cn.status = EvidenceStatus::SolverError;
        }
        err_graph.recompute_certificate();
        err_graph
            .record_physical_validation(
                NODE_CLAMPING,
                "DIN6386-POSITIVE-OVERRIDE-ATTEMPT",
                Some(50.0),
                Some("N"),
                true,
            )
            .expect("record physical report alongside SolverError");
        assert_eq!(
            err_graph.nodes[NODE_CLAMPING].solver_verdict,
            VerificationVerdict::SolverError,
            "Original SolverError must remain preserved"
        );
        assert_eq!(
            err_graph.nodes[NODE_CLAMPING].verdict,
            VerificationVerdict::SolverError,
            "Positive physical report must NOT overwrite SolverError to Pass"
        );
        let decision = err_graph.evaluate_release(&ValidationPolicy::concept_design());
        assert!(!decision.release_allowed);
        assert_eq!(decision.verdict, VerificationVerdict::SolverError);
        assert!(decision
            .policy_report
            .violations
            .iter()
            .any(|v| v.code == "SOLVER_ERROR_PRESERVED"));
    }
}
