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
                "{call}: {} {requested:.3} {unit} abgelehnt — maximal baubar: <= {:.3} {unit}",
                measure.label_de(),
                f.size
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
            KernelErrorCode::OperationFailed => match call {
                "fillet" => (
                    101,
                    ErrorClass::Refusal,
                    GeometryRemedy::Resize { fit: valid_fit },
                ),
                "chamfer" => (
                    102,
                    ErrorClass::Refusal,
                    GeometryRemedy::Resize { fit: valid_fit },
                ),
                "shell" => (
                    201,
                    ErrorClass::Refusal,
                    GeometryRemedy::Resize { fit: valid_fit },
                ),
                "boolean" => (
                    302,
                    ErrorClass::Refusal,
                    GeometryRemedy::ChangeInput {
                        suggestion_de:
                            "Ueberschneidung/Koplanar-Kontakt der Booleschen Koerper pruefen".into(),
                    },
                ),
                _ => (
                    50,
                    ErrorClass::Refusal,
                    GeometryRemedy::ChangeInput {
                        suggestion_de: "Geometrieparameter oder Kanten-/Flaechenauswahl pruefen"
                            .into(),
                    },
                ),
            },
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
        };

        let remedy = if let Some(f) = valid_fit {
            GeometryRemedy::Resize { fit: Some(f) }
        } else {
            default_remedy
        };
        let summary_de = match valid_fit {
            Some(f) => format!(
                "{call} fehlgeschlagen ({:?}): {} — empfohlener Grenzwert: {} <= {:.3} {}",
                err.code,
                err.message,
                f.measure.label_de(),
                f.size,
                f.measure.unit()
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
}
