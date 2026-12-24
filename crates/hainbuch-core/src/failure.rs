//! Typed geometric failure diagnostics: stable [`FailureCode`], [`ErrorClass`], computable
//! passing size bounds ([`GeometryFit`]), and actionable [`GeometryRemedy`].
//!
//! Separates geometry/input refusals (`ErrorClass::Refusal` — user or agent can fix by changing
//! a dimension or topology selection) from genuine kernel/solver faults (`ErrorClass::Defect`)
//! and deterministic budget stops (`ErrorClass::ResourceLimit`).

use hainbuch_kernel::{KernelError, KernelErrorCode};
use serde::{Deserialize, Serialize};

/// High-level classification of a CAD operation failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ErrorClass {
    /// Input geometry or parameter cannot build (e.g. fillet radius exceeds edge clearance,
    /// shell thickness folds inward, missing reference). Changing the input resolves it.
    Refusal,
    /// Unexpected kernel/solver fault on valid inputs.
    Defect,
    /// Cooperative cancellation, wall-clock deadline, DOF/RAM ceiling, or deterministic fuel limit.
    ResourceLimit,
    /// Classification not narrowed further.
    Unclassed,
}

/// Direction a requested parameter must move to satisfy the refusing geometric check.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FitBound {
    /// Parameter must be reduced to at most `size` (e.g., fillet radius, chamfer distance, shell wall).
    AtMost,
    /// Parameter must be increased to at least `size` (e.g., minimum wall clearance or boss height).
    AtLeast,
}

/// Physical dimension sized by [`GeometryFit`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FitMeasure {
    Radius,
    ChamferDistance,
    WallThickness,
    OffsetDistance,
    AngleDeg,
    Chord,
}

impl FitMeasure {
    pub const fn label_de(self) -> &'static str {
        match self {
            Self::Radius => "Radius",
            Self::ChamferDistance => "Fasenabstand",
            Self::WallThickness => "Wandstärke",
            Self::OffsetDistance => "Versatz",
            Self::AngleDeg => "Winkel",
            Self::Chord => "Sehnenbreite",
        }
    }

    pub const fn unit(self) -> &'static str {
        match self {
            Self::AngleDeg => "deg",
            _ => "mm",
        }
    }
}

/// Exact passing geometric size bound computed when a feature/operation refuses an input size.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GeometryFit {
    /// Finite positive size that satisfies the refusing check.
    pub size: f64,
    pub measure: FitMeasure,
    pub bound: FitBound,
    /// `true` when `size` itself passes (closed bound); `false` when strictly short of `size`.
    pub inclusive: bool,
    /// Optional 1-based edge or face ID associated with the refusal.
    #[serde(default)]
    pub entity_id: Option<u32>,
}

impl GeometryFit {
    pub fn closed(size: f64, measure: FitMeasure, bound: FitBound, entity_id: Option<u32>) -> Self {
        Self {
            size,
            measure,
            bound,
            inclusive: true,
            entity_id,
        }
    }

    pub fn open(size: f64, measure: FitMeasure, bound: FitBound, entity_id: Option<u32>) -> Self {
        Self {
            size,
            measure,
            bound,
            inclusive: false,
            entity_id,
        }
    }

    /// Returns `true` iff `size` is finite and strictly positive.
    pub fn names_a_size(&self) -> bool {
        self.size.is_finite() && self.size > 0.0
    }

    /// Comparison operator matching `(self.bound, self.inclusive)`.
    pub const fn operator_str(&self) -> &'static str {
        match (self.bound, self.inclusive) {
            (FitBound::AtMost, true) => "<=",
            (FitBound::AtMost, false) => "<",
            (FitBound::AtLeast, true) => ">=",
            (FitBound::AtLeast, false) => ">",
        }
    }

    /// Formats a geometric magnitude cleanly across macro, sub-millimeter, and micro scales
    /// (never prints `0.000000` for positive micro-bounds like `1e-6`).
    pub fn format_size_value(val: f64) -> String {
        let a = val.abs();
        if a > 0.0 && a < 1e-4 {
            format!("{val:.3e}")
        } else if a > 0.0 && a < 0.01 {
            format!("{val:.6}")
        } else {
            format!("{val:.3}")
        }
    }

    /// Human-readable German bound description (e.g. `"Radius <= 3.200 mm"`, `"Radius <= 0.000800 mm"`).
    pub fn format_bound_de(&self) -> String {
        format!(
            "{} {} {} {}",
            self.measure.label_de(),
            self.operator_str(),
            Self::format_size_value(self.size),
            self.measure.unit()
        )
    }

    /// Returns `true` iff `val` is finite, strictly positive, and satisfies this geometric bound
    /// (`<=`, `<`, `>=`, or `>` according to `(self.bound, self.inclusive)`).
    pub fn is_satisfied_by(&self, val: f64) -> bool {
        if !self.names_a_size() || !val.is_finite() || val <= 0.0 {
            return false;
        }
        match (self.bound, self.inclusive) {
            (FitBound::AtMost, true) => val <= self.size,
            (FitBound::AtMost, false) => val < self.size,
            (FitBound::AtLeast, true) => val >= self.size,
            (FitBound::AtLeast, false) => val > self.size,
        }
    }

    /// Direction-aware, scale-adaptive rounding that NEVER violates `self` (no hardcoded `0.001 mm`
    /// floor, `floor` toward zero for `AtMost`, `ceil` upward for `AtLeast`, verified against
    /// [`Self::is_satisfied_by`] before returning).
    pub fn round_within_bound(&self, raw: f64) -> Option<f64> {
        if !self.names_a_size() || !raw.is_finite() || raw <= 0.0 {
            return None;
        }
        let scale = if self.size >= 0.05 {
            Some(1000.0)
        } else if self.size >= 1e-6 {
            let exp = (-self.size.log10().floor() as i32)
                .saturating_add(2)
                .clamp(3, 12);
            Some(10.0_f64.powi(exp))
        } else {
            None
        };

        let rounded = match (scale, self.bound) {
            (Some(s), FitBound::AtMost) => (raw * s).floor() / s,
            (Some(s), FitBound::AtLeast) => (raw * s).ceil() / s,
            (None, _) => raw,
        };

        let cand = if self.is_satisfied_by(rounded) {
            rounded
        } else if self.is_satisfied_by(raw) {
            raw
        } else {
            match (self.bound, self.inclusive) {
                (FitBound::AtMost, true) => self.size,
                (FitBound::AtMost, false) => self.size.next_down(),
                (FitBound::AtLeast, true) => self.size,
                (FitBound::AtLeast, false) => self.size.next_up(),
            }
        };

        self.is_satisfied_by(cand).then_some(cand)
    }

    /// Conservative passing value for one-click UI/agent repair (`98%` of closed `AtMost` or `95%`
    /// of open `AtMost`, exact `size` for closed `AtLeast`, `105%` for open `AtLeast`), rounded
    /// directionally without any hardcoded minimum floor and verified by [`Self::is_satisfied_by`].
    pub fn suggested_repair_value(&self) -> Option<f64> {
        if !self.names_a_size() {
            return None;
        }
        let raw = match (self.bound, self.inclusive) {
            (FitBound::AtMost, true) => self.size * 0.98,
            (FitBound::AtMost, false) => self.size * 0.95,
            (FitBound::AtLeast, true) => self.size,
            (FitBound::AtLeast, false) => {
                let scaled = self.size * 1.05;
                if scaled.is_finite() {
                    scaled
                } else {
                    self.size.next_up()
                }
            }
        };
        self.round_within_bound(raw)
    }
}

/// Cryptographic & topological binding anchoring a [`GeometryFailureReport`] to the exact
/// document revision, feature parameter, and TNP references active when the error occurred.
///
/// Prevents stale UI/Web/Agent one-click repairs from mutating a feature whose document revision,
/// parameter value, or persistent TNP references changed since diagnosis.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RepairProvenance {
    /// SHA-256 content hash of the `PartDocument` when the failure was diagnosed.
    pub doc_hash: crate::evidence::ContentHash,
    /// Feature ID that produced the diagnostic.
    pub feature_id: crate::FeatureId,
    /// Parameter name targeted by the repair (e.g. `"radius_mm"`, `"distance_mm"`, `"thickness_mm"`).
    pub parameter_name: String,
    /// Original numeric parameter value at diagnosis time.
    pub original_value: f64,
    /// Sorted persistent TNP edge/face keys bound to `feature_id` at diagnosis time.
    #[serde(default)]
    pub tnp_ref_keys: Vec<String>,
}

/// Explicitly separates purely numerical bound conformance (`fit.is_satisfied_by(val)`) from
/// actual OpenCASCADE B-Rep geometric feasibility proven by a live speculative rebuild.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum RepairVerificationStatus {
    /// Parameter satisfies the numerical [`GeometryFit`] inequality, but has NOT yet been
    /// proven geometrically buildable via a live OpenCASCADE B-Rep rebuild.
    BoundConformingUnverified { candidate_value: f64 },
    /// Parameter satisfies the numerical [`GeometryFit`] bound AND passed a live OpenCASCADE
    /// B-Rep rebuild with zero `Severity::Error` diagnostics on the repaired feature and a valid solid.
    GeometricallyVerified {
        verified_value: f64,
        rebuilt_volume_mm3: f64,
    },
    /// Parameter satisfies the numerical [`GeometryFit`] bound, yet the live OpenCASCADE B-Rep
    /// rebuild still refused the feature (proving numerical bound conformance alone is NOT a
    /// geometric feasibility certificate).
    BoundConformingButInfeasible {
        attempted_value: f64,
        reason: String,
    },
}

/// Per-feature transactional repair verification record emitted for single repairs AND every
/// repaired feature inside a multi-step `DomainCommand::Batch`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RepairVerificationRecord {
    pub feature_id: crate::FeatureId,
    pub parameter_name: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tnp_ref_keys: Vec<String>,
    pub verified_value: Option<f64>,
    pub status: RepairVerificationStatus,
}

/// Shared industrial geometric verification policy applied uniformly across BOTH
/// `PartDocument::apply_transactional_geometry_fit_repair` and `command_engine` commits.
///
/// Explicitly requires ALL 7 criteria:
/// 1. Non-cancelled rebuild (`!cancelled`)
/// 2. Non-stale geometry (`!geometry_stale`)
/// 3. Valid B-Rep solid present (`solid.is_some()`)
/// 4. Strictly finite positive volume (`volume_mm3.is_finite() && volume_mm3 > 0.0`, catching `NaN`/`Inf`)
/// 5. Passed B-Rep topology & watertightness audit (`is_valid && solid_count > 0 && open_shell_count == 0`)
/// 6. Zero `Severity::Error` diagnostics and zero broken TNP references on repaired target feature(s)
/// 7. Zero newly introduced downstream `Severity::Error` diagnostics
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GeometryVerificationPolicy {
    pub require_brep_audit: bool,
    pub forbid_new_downstream_errors: bool,
    pub forbid_stale_geometry: bool,
    pub forbid_tnp_reference_errors: bool,
}

impl Default for GeometryVerificationPolicy {
    fn default() -> Self {
        Self::strict()
    }
}

impl GeometryVerificationPolicy {
    pub const fn strict() -> Self {
        Self {
            require_brep_audit: true,
            forbid_new_downstream_errors: true,
            forbid_stale_geometry: true,
            forbid_tnp_reference_errors: true,
        }
    }

    /// Evaluates `build` against all policy criteria for `target_feature_id` AND confirms the
    /// target feature actually exists, is unsuppressed, is within the active rollback window of
    /// `candidate_doc`, and executed during `build`.
    pub fn verify_rebuild_for_feature_in_document(
        &self,
        candidate_doc: &crate::PartDocument,
        build: &crate::eval::RebuildOutput,
        target_feature_id: crate::FeatureId,
        baseline_non_target_error_features: &std::collections::HashSet<crate::FeatureId>,
    ) -> Result<f64, String> {
        let Some(idx) = candidate_doc
            .features
            .iter()
            .position(|f| f.id == target_feature_id)
        else {
            return Err(format!(
                "Repariertes Feature #{target_feature_id} existiert im Dokument nicht mehr"
            ));
        };
        if candidate_doc.features[idx].suppressed {
            return Err(format!(
                "Repariertes Feature #{target_feature_id} ist unterdrueckt (suppressed) und wurde nicht geometrisch verifiziert"
            ));
        }
        let active_limit = candidate_doc
            .rollback_count
            .unwrap_or(candidate_doc.features.len())
            .min(candidate_doc.features.len());
        if idx >= active_limit {
            return Err(format!(
                "Repariertes Feature #{target_feature_id} liegt hinter dem Rollback-Balken ({idx} >= {active_limit}) und wurde nicht ausgewertet"
            ));
        }
        self.verify_rebuild_for_feature(
            build,
            target_feature_id,
            baseline_non_target_error_features,
        )
    }

    /// Evaluates `build` against all policy criteria for `target_feature_id`, returning `Ok(volume_mm3)`
    /// or a concrete failure reason describing which verification criterion failed.
    pub fn verify_rebuild_for_feature(
        &self,
        build: &crate::eval::RebuildOutput,
        target_feature_id: crate::FeatureId,
        baseline_non_target_error_features: &std::collections::HashSet<crate::FeatureId>,
    ) -> Result<f64, String> {
        if build.cancelled {
            return Err("Rebuild wurde abgebrochen (cancelled == true)".into());
        }
        if self.forbid_stale_geometry && build.geometry_stale {
            return Err(
                "Geometrie ist veraltet (geometry_stale == true wegen DAG-Zyklus oder ungueltiger Parameterbindung)"
                    .into(),
            );
        }
        if build.solid.is_none() {
            return Err("Neuberechnung ergab keinen B-Rep-Volumenkoerper (solid == None)".into());
        }
        let vol = build.mass_props.volume_mm3;
        if !vol.is_finite() || vol <= 0.0 {
            return Err(format!(
                "Ungueltiges oder nicht-endliches Volumen nach Reparatur ({vol} mm^3)"
            ));
        }
        if !build
            .feature_timings
            .iter()
            .any(|t| t.feature_id == target_feature_id)
        {
            return Err(format!(
                "Repariertes Feature #{target_feature_id} wurde im Rebuild nicht ausgewertet (fehlender FeatureTiming-Nachweis)"
            ));
        }

        let target_errors: Vec<String> = build
            .diagnostics
            .iter()
            .filter(|d| {
                d.feature_id == target_feature_id && d.severity == crate::eval::Severity::Error
            })
            .map(|d| d.message.clone())
            .collect();
        if !target_errors.is_empty() {
            return Err(target_errors.join("; "));
        }

        if self.forbid_tnp_reference_errors {
            let tnp_issues: Vec<String> = build
                .diagnostics
                .iter()
                .filter(|d| {
                    d.feature_id == target_feature_id
                        && matches!(
                            d.code,
                            crate::eval::DiagCode::MissingReference
                                | crate::eval::DiagCode::AmbiguousReference
                                | crate::eval::DiagCode::ReferenceUncertain
                        )
                })
                .map(|d| format!("[{:?}] {}", d.code, d.message))
                .collect();
            if !tnp_issues.is_empty() {
                return Err(format!(
                    "TNP-Referenzidentitaet von Feature #{target_feature_id} nicht verifiziert: {}",
                    tnp_issues.join("; ")
                ));
            }
        }

        if self.require_brep_audit {
            match build.geometry_audit.as_ref() {
                None => {
                    return Err("B-Rep-Geometrie-Audit fehlt nach Reparatur".into());
                }
                Some(audit) => {
                    if !audit.is_valid || audit.solid_count == 0 || audit.open_shell_count > 0 {
                        return Err(format!(
                            "B-Rep-Audit nicht bestanden (is_valid={}, solids={}, open_shells={})",
                            audit.is_valid, audit.solid_count, audit.open_shell_count
                        ));
                    }
                }
            }
        }

        if self.forbid_new_downstream_errors {
            let new_downstream: Vec<String> = build
                .diagnostics
                .iter()
                .filter(|d| {
                    d.severity == crate::eval::Severity::Error
                        && d.feature_id != target_feature_id
                        && !baseline_non_target_error_features.contains(&d.feature_id)
                })
                .map(|d| format!("Feature #{}: {}", d.feature_id, d.message))
                .collect();
            if !new_downstream.is_empty() {
                return Err(format!(
                    "Reparatur fuehrte neue Downstream-Fehler ein: {}",
                    new_downstream.join("; ")
                ));
            }
        }

        Ok(vol)
    }
}

/// Result of a transactional, provenance-verified geometry repair commit.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TransactionalRepairOutcome {
    pub summary_de: String,
    pub verification: RepairVerificationStatus,
    pub record: RepairVerificationRecord,
}

/// Actionable remedy derived deterministically from an operation failure and optional [`GeometryFit`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum GeometryRemedy {
    /// Adjust the parameter size (carrying the exact passing [`GeometryFit`] whenever computed).
    Resize { fit: Option<GeometryFit> },
    /// Change a non-size input (e.g. select valid edges/faces, close sketch loop, remove cycle).
    ChangeInput { suggestion_de: String },
    /// Re-run with a larger fuel, memory, or time budget.
    MoreBudget,
    /// Operation/geometry combination is intentionally unsupported.
    Unsupported,
    /// Kernel defect — report with minimal reproduction parameters.
    ReportDefect,
}

/// Stable machine-readable failure signature (`call · kind_code · operation`).
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct FailureCode {
    /// High-level operation name (e.g. `"fillet"`, `"chamfer"`, `"shell"`, `"boolean"`, `"extrude"`).
    pub call: String,
    /// Stable numeric failure code (1..99 general, 100..199 blend/fillet/chamfer, 200..299 shell/offset, 300..399 boolean/topology).
    pub kind_code: u16,
    /// Kernel/evaluator routine identifier.
    pub operation: String,
    pub class: ErrorClass,
}

impl FailureCode {
    pub fn signature(&self) -> String {
        format!("{} · {} · {}", self.call, self.kind_code, self.operation)
    }
}

/// Structured failure report attached to failed modeling operations, diagnostics, and MCP responses.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeometryFailureReport {
    pub code: FailureCode,
    #[serde(default)]
    pub fit: Option<GeometryFit>,
    pub remedy: GeometryRemedy,
    pub summary_de: String,
    /// Document hash, feature parameter, and TNP binding proving this repair matches the live model.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub provenance: Option<RepairProvenance>,
}

impl GeometryFailureReport {
    /// Builds a typed refusal carrying an optional passing maximum size (`FitBound::AtMost`).
    pub fn size_refusal(
        call: &str,
        kind_code: u16,
        operation: &str,
        measure: FitMeasure,
        requested: f64,
        max_passing: Option<f64>,
        entity_id: Option<u32>,
    ) -> Self {
        let fit = max_passing
            .filter(|&v| v.is_finite() && v > 0.0)
            .map(|v| GeometryFit::closed(v, measure, FitBound::AtMost, entity_id));
        let unit = measure.unit();
        let summary_de = match fit {
            Some(f) => format!(
                "{call}: {} {requested:.3} {unit} abgelehnt — nachgewiesene Grenze: {}",
                measure.label_de(),
                f.format_bound_de()
            ),
            None => format!(
                "{call}: {} {requested:.3} {unit} geometrisch nicht baubar (kein gueltiger positiver Wert im Suchbereich)",
                measure.label_de()
            ),
        };
        Self {
            code: FailureCode {
                call: call.to_string(),
                kind_code,
                operation: operation.to_string(),
                class: ErrorClass::Refusal,
            },
            fit,
            remedy: GeometryRemedy::Resize { fit },
            summary_de,
            provenance: None,
        }
    }

    /// Maps an OpenCASCADE [`KernelError`] into a structured [`GeometryFailureReport`].
    pub fn from_kernel_error(
        call: &str,
        operation: &str,
        err: &KernelError,
        fit: Option<GeometryFit>,
    ) -> Self {
        let valid_fit = fit.filter(GeometryFit::names_a_size);
        let (kind_code, class, default_remedy) = match err.code {
            KernelErrorCode::InvalidInput => (
                10,
                ErrorClass::Refusal,
                GeometryRemedy::ChangeInput {
                    suggestion_de: "Parameter oder Geometriereferenz pruefen und anpassen".into(),
                },
            ),
            KernelErrorCode::ZeroVolume | KernelErrorCode::NoSolid => (
                301,
                ErrorClass::Refusal,
                GeometryRemedy::ChangeInput {
                    suggestion_de: "Geschlossenes Profil / gueltigen Volumenkoerper sicherstellen"
                        .into(),
                },
            ),
            KernelErrorCode::OperationFailed => {
                // Only classify a generic OCCT OperationFailed as a geometric `Refusal` when we have
                // an independently verified passing size bound (`valid_fit`). Without a proven bound,
                // keep the failure `Unclassed` so potential kernel defects are never misattributed
                // to the user's geometry.
                let code_num = match call {
                    "fillet" => 101,
                    "chamfer" => 102,
                    "shell" => 201,
                    "boolean" => 302,
                    _ => 50,
                };
                if let Some(f) = valid_fit {
                    (
                        code_num,
                        ErrorClass::Refusal,
                        GeometryRemedy::Resize { fit: Some(f) },
                    )
                } else {
                    let suggestion_de = match call {
                        "boolean" => {
                            "Unklassifizierter Boolescher Kernel-Fehler — Ueberschneidung/Koplanar-Kontakt und moegliche Kernel-Grenzen pruefen".into()
                        }
                        _ => {
                            "Unklassifizierter Kernel-Fehler (kein beweisbarer Grenzwert ermittelt) — Geometrie, Kanten-/Flaechenauswahl und moegliche Kernel-Grenzen pruefen".into()
                        }
                    };
                    (
                        code_num,
                        ErrorClass::Unclassed,
                        GeometryRemedy::ChangeInput { suggestion_de },
                    )
                }
            }
            KernelErrorCode::InvalidShape | KernelErrorCode::NullShape => {
                (20, ErrorClass::Defect, GeometryRemedy::ReportDefect)
            }
            KernelErrorCode::Io => (
                40,
                ErrorClass::Refusal,
                GeometryRemedy::ChangeInput {
                    suggestion_de: "Dateipfad, Leserechte und CAD-Dateiformat pruefen".into(),
                },
            ),
            KernelErrorCode::Cancelled => (
                50,
                ErrorClass::ResourceLimit,
                GeometryRemedy::ChangeInput {
                    suggestion_de: "Berechnung wurde kooperativ abgebrochen".into(),
                },
            ),
        };

        let remedy = if let Some(f) = valid_fit {
            GeometryRemedy::Resize { fit: Some(f) }
        } else {
            default_remedy
        };
        let summary_de = match valid_fit {
            Some(f) => format!(
                "{call} fehlgeschlagen ({:?}): {} — nachgewiesene Grenze: {}",
                err.code,
                err.message,
                f.format_bound_de()
            ),
            None => format!("{call} fehlgeschlagen ({:?}): {}", err.code, err.message),
        };
        Self {
            code: FailureCode {
                call: call.to_string(),
                kind_code,
                operation: operation.to_string(),
                class,
            },
            fit: valid_fit,
            remedy,
            summary_de,
            provenance: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn size_refusal_derives_resize_remedy_and_stable_signature() {
        let rep = GeometryFailureReport::size_refusal(
            "shell",
            201,
            "eval::shell",
            FitMeasure::WallThickness,
            12.0,
            Some(4.85),
            Some(3),
        );
        assert_eq!(rep.code.class, ErrorClass::Refusal);
        assert_eq!(rep.code.signature(), "shell · 201 · eval::shell");
        assert!(matches!(
            rep.remedy,
            GeometryRemedy::Resize { fit: Some(f) } if (f.size - 4.85).abs() < 1e-9 && f.bound == FitBound::AtMost && f.inclusive
        ));
    }

    #[test]
    fn operation_failed_without_fit_is_unclassed_and_bound_operators_format_accurately() {
        let err = KernelError {
            code: KernelErrorCode::OperationFailed,
            message: "BRepFilletAPI_MakeFillet".into(),
        };

        // Without proven Fit bound -> MUST NOT blindly blame geometry as Refusal; must be Unclassed!
        let rep_unclassed =
            GeometryFailureReport::from_kernel_error("fillet", "eval::fillet", &err, None);
        assert_eq!(rep_unclassed.code.class, ErrorClass::Unclassed);
        assert!(rep_unclassed.fit.is_none());

        // With proven Fit bound -> classified as Refusal and formatted with exact bound operator!
        let cases = [
            (
                GeometryFit::closed(3.2, FitMeasure::Radius, FitBound::AtMost, Some(4)),
                "<=",
                true,
            ),
            (
                GeometryFit::open(3.2, FitMeasure::Radius, FitBound::AtMost, Some(4)),
                "<",
                true,
            ),
            (
                GeometryFit::closed(1.5, FitMeasure::WallThickness, FitBound::AtLeast, Some(2)),
                ">=",
                false,
            ),
            (
                GeometryFit::open(1.5, FitMeasure::WallThickness, FitBound::AtLeast, Some(2)),
                ">",
                false,
            ),
        ];
        for (fit, expected_op, is_upper) in cases {
            assert_eq!(fit.operator_str(), expected_op);
            let rep =
                GeometryFailureReport::from_kernel_error("fillet", "eval::fillet", &err, Some(fit));
            assert_eq!(rep.code.class, ErrorClass::Refusal);
            assert!(
                rep.summary_de.contains(expected_op),
                "summary '{}' must contain operator '{}'",
                rep.summary_de,
                expected_op
            );
            let sug = fit.suggested_repair_value().expect("suggested value");
            if is_upper {
                assert!(
                    sug <= fit.size,
                    "suggested {sug} must satisfy {expected_op} {}",
                    fit.size
                );
            } else {
                assert!(
                    sug >= fit.size,
                    "suggested {sug} must satisfy {expected_op} {}",
                    fit.size
                );
            }
        }
    }
}
