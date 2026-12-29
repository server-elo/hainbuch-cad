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
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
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
#[serde(deny_unknown_fields)]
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
#[serde(deny_unknown_fields)]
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

pub mod calibration;
pub mod compute;
pub mod policy;

pub use calibration::*;
use compute::{
    balancing_solver_identity, build_buckling_fem_evidence, build_elastoplastic_fem_evidence,
    build_modal_fem_evidence, build_multibody_contact_fem_evidence,
    build_nbody_contact_fem_evidence, build_nlgeom_fem_evidence, build_structural_fem_evidence,
    build_thermal_fem_evidence, build_thermomechanical_fem_evidence, clamping_solver_identity,
    compute_balancing_evidence, compute_clamping_evidence, compute_monte_carlo_evidence,
    compute_rotordynamics_evidence, compute_wall_thickness_evidence, monte_carlo_solver_identity,
    release_gate_solver_identity, rotordynamics_solver_identity, wall_thickness_solver_identity,
};
pub use policy::*;

/// Explicit modeling assumption documented alongside an evidence record.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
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
#[serde(deny_unknown_fields)]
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

/// Cryptographic manifest entry binding one full stored computation artifact in
/// [`EvidenceArtifactStore`] directly into `graph_certificate_sha256` and HMAC signatures.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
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
#[serde(deny_unknown_fields)]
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

/// Maximum number of structural FEM revisions retained in [`StructuralFemRevisionLedger`] (LRU eviction).
pub const STRUCTURAL_FEM_LEDGER_CAPACITY: usize = 16;

/// Current schema version for [`PersistedEvidenceEnvelope`].
pub const PERSISTED_EVIDENCE_ENVELOPE_SCHEMA_VERSION: u32 = 1;

/// Out-of-band top-level JSON key used by [`PartDocument::save_to_file_with_evidence`] and
/// [`PartDocument::load_from_file_with_evidence`] so `PartDocument`'s `ContentHash` never includes
/// persisted evidence metadata (zero self-invalidation cycle).
pub const HCAD_EVIDENCE_ENVELOPE_KEY: &str = "hainbuch_evidence_envelope";

/// Dedicated ZIP archive member path inside `.hcproj` covered by `manifest.json`'s `sha256_inventory`.
pub const HCPROJ_EVIDENCE_ENTRY_PATH: &str = "evidence.json";

fn default_fem_ledger_capacity() -> usize {
    STRUCTURAL_FEM_LEDGER_CAPACITY
}

/// Revision-scoped composite key identifying one structural FEM solve by exact model revision
/// (`model_hash`) and exact resolved boundary/load/material/mesher provenance (`bc_provenance_sha256`).
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StructuralFemRevisionKey {
    pub model_hash: ContentHash,
    pub bc_provenance_sha256: String,
}

/// One verified structural FEM revision archived inside [`StructuralFemRevisionLedger`].
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StructuralFemLedgerEntry {
    pub model_hash: ContentHash,
    pub brep_solid_sha256: String,
    pub geometry_sha256: String,
    pub material_sha256: String,
    pub tnp_registry_sha256: String,
    pub bc_provenance_sha256: String,
    pub config: crate::fem::FemConfig,
    pub min_required_sf: f64,
    pub brep_mass_kg: f64,
    pub fem_result: crate::fem::FemResult,
}

impl StructuralFemLedgerEntry {
    pub fn key(&self) -> StructuralFemRevisionKey {
        StructuralFemRevisionKey {
            model_hash: self.model_hash.clone(),
            bc_provenance_sha256: self.bc_provenance_sha256.clone(),
        }
    }
}

/// Concise status summary for one archived structural FEM revision in [`StructuralFemRevisionLedger`],
/// explicitly distinguishing the single currently active live revision from archived/stale revisions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StructuralFemRevisionStatus {
    pub key: StructuralFemRevisionKey,
    pub brep_solid_sha256: String,
    pub certificate_sha256: String,
    pub volume_mesh_sha256: Option<String>,
    pub is_active: bool,
    pub status: EvidenceStatus,
    pub max_displacement_mm: f64,
    pub max_von_mises_mpa: f64,
    pub num_dofs: usize,
    pub brep_mass_kg: f64,
    pub meshing_ms: f64,
    pub solve_ms: f64,
    pub elapsed_ms: f64,
}

/// Bounded LRU revision-keyed ledger preserving verified structural FEM results across parameter
/// edits, Undo/Redo, and cold `.hcad`/`.hcproj` persistence without overwriting prior revisions.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StructuralFemRevisionLedger {
    #[serde(default = "default_fem_ledger_capacity")]
    pub max_entries: usize,
    #[serde(default, deserialize_with = "deserialize_bounded_fem_ledger_entries")]
    pub entries: Vec<StructuralFemLedgerEntry>,
}

impl Default for StructuralFemRevisionLedger {
    fn default() -> Self {
        Self::new(STRUCTURAL_FEM_LEDGER_CAPACITY)
    }
}

impl StructuralFemRevisionLedger {
    pub fn new(max_entries: usize) -> Self {
        Self {
            max_entries: max_entries.clamp(1, STRUCTURAL_FEM_LEDGER_CAPACITY),
            entries: Vec::new(),
        }
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn entries(&self) -> &[StructuralFemLedgerEntry] {
        &self.entries
    }

    pub fn contains_revision(&self, model_hash: &ContentHash, bc_provenance_sha256: &str) -> bool {
        self.get(model_hash, bc_provenance_sha256).is_some()
    }

    pub fn get(
        &self,
        model_hash: &ContentHash,
        bc_provenance_sha256: &str,
    ) -> Option<&StructuralFemLedgerEntry> {
        self.entries
            .iter()
            .find(|e| e.model_hash == *model_hash && e.bc_provenance_sha256 == bc_provenance_sha256)
    }

    /// Inserts or updates a verified entry as most-recently-used, evicting the least-recently-used
    /// entry if capacity (`max_entries`, capped at [`STRUCTURAL_FEM_LEDGER_CAPACITY`]) is exceeded.
    pub fn upsert_verified(&mut self, entry: StructuralFemLedgerEntry) {
        let cap = self.max_entries.clamp(1, STRUCTURAL_FEM_LEDGER_CAPACITY);
        self.max_entries = cap;
        self.entries.retain(|e| {
            !(e.model_hash == entry.model_hash
                && e.bc_provenance_sha256 == entry.bc_provenance_sha256)
        });
        self.entries.push(entry);
        if self.entries.len() > cap {
            let overflow = self.entries.len() - cap;
            self.entries.drain(0..overflow);
        }
    }

    /// Promotes an existing matching entry to most-recently-used (LRU touch).
    pub fn touch(&mut self, model_hash: &ContentHash, bc_provenance_sha256: &str) -> bool {
        if let Some(pos) = self.entries.iter().position(|e| {
            e.model_hash == *model_hash && e.bc_provenance_sha256 == bc_provenance_sha256
        }) {
            let entry = self.entries.remove(pos);
            self.entries.push(entry);
            true
        } else {
            false
        }
    }

    /// Returns per-revision statuses where ONLY `active_key` (with `active_status`) is marked active;
    /// every other archived revision is explicitly reported as `EvidenceStatus::Stale`.
    pub fn revision_statuses(
        &self,
        active_key: Option<&StructuralFemRevisionKey>,
        active_status: Option<EvidenceStatus>,
    ) -> Vec<StructuralFemRevisionStatus> {
        self.entries
            .iter()
            .map(|e| {
                let key = e.key();
                let is_active = active_key.is_some_and(|ak| *ak == key)
                    && active_status.is_some_and(|st| st != EvidenceStatus::Stale);
                let status = if is_active {
                    active_status.unwrap_or(EvidenceStatus::Valid)
                } else {
                    EvidenceStatus::Stale
                };
                let (certificate_sha256, volume_mesh_sha256) = match e.fem_result.integrity.as_ref()
                {
                    Some(c) => (c.certificate_sha256.clone(), c.volume_mesh_sha256.clone()),
                    None => (String::new(), None),
                };
                StructuralFemRevisionStatus {
                    key,
                    brep_solid_sha256: e.brep_solid_sha256.clone(),
                    certificate_sha256,
                    volume_mesh_sha256,
                    is_active,
                    status,
                    max_displacement_mm: e.fem_result.max_displacement_mm,
                    max_von_mises_mpa: e.fem_result.max_von_mises_mpa,
                    num_dofs: e.fem_result.num_dofs,
                    brep_mass_kg: e.brep_mass_kg,
                    meshing_ms: e.fem_result.meshing_ms,
                    solve_ms: e.fem_result.solve_ms,
                    elapsed_ms: e.fem_result.elapsed_ms,
                }
            })
            .collect()
    }
}

/// Structured cause explaining why structural FEM evidence is stale or blocked against the live model.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum FemStaleReason {
    ModelGeometryChanged,
    MaterialChanged,
    LoadOrBoundaryChanged,
    MeshConfigChanged,
    BcProvenanceMismatch,
    NoMatchingLedgerEntry,
    IntegrityOrBindingFailed(String),
    ModelBindingUnavailable(String),
}

impl FemStaleReason {
    pub fn label_de(&self) -> String {
        match self {
            Self::ModelGeometryChanged => {
                "Geometrie/Parameter geaendert (Modell-/B-Rep-Hash weicht ab)".into()
            }
            Self::MaterialChanged => "Werkstoff geaendert".into(),
            Self::LoadOrBoundaryChanged => "Lastfall/Randbedingungen geaendert".into(),
            Self::MeshConfigChanged => "Netzkonfiguration (Mesher/Aufloesung) geaendert".into(),
            Self::BcProvenanceMismatch => "BC-Provenienz-Hash weicht ab".into(),
            Self::NoMatchingLedgerEntry => {
                "Kein verifizierter FEM-Eintrag fuer diese Revision/Konfiguration im Ledger".into()
            }
            Self::IntegrityOrBindingFailed(msg) => {
                format!("Integritaets-/Modellbindungspruefung fehlgeschlagen: {msg}")
            }
            Self::ModelBindingUnavailable(msg) => {
                format!("Live-Modellbindung nicht verfuegbar: {msg}")
            }
        }
    }
}

/// High-level synchronization outcome produced by [`EngineeringEvidenceGraph::sync_fem_evidence_for_live_model`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FemSyncStatus {
    /// Active FEM evidence already matched the live model & config and passed fresh verification.
    CurrentVerified,
    /// A matching archived revision from [`StructuralFemRevisionLedger`] passed fresh verification
    /// against the live rebuilt solid and was restored as the sole active revision.
    RestoredFromLedger,
    /// No verified matching entry exists for the live model/config; `NODE_STRUCTURAL_FEM` is marked
    /// `EvidenceStatus::Stale` and `release_allowed` is forced `false` fail-closed.
    Stale,
    /// No structural FEM evidence is attached or archived yet.
    NoFemEvidence,
}

/// Detailed result of [`EngineeringEvidenceGraph::sync_fem_evidence_for_live_model`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FemEvidenceSyncOutcome {
    pub status: FemSyncStatus,
    pub live_model_hash: ContentHash,
    pub live_brep_solid_sha256: String,
    pub live_bc_provenance_sha256: String,
    pub active_revision_key: Option<StructuralFemRevisionKey>,
    pub active_fem_status: Option<EvidenceStatus>,
    pub stale_reasons: Vec<FemStaleReason>,
    pub release_decision: ReleaseDecision,
    pub ledger_revisions: Vec<StructuralFemRevisionStatus>,
    /// Populated when a verified matching FEM result is active/restored so callers (Desktop UI, MCP)
    /// can synchronize active viewport/session FEM state without re-solving.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub restored_fem_result: Option<crate::fem::FemResult>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub restored_fem_config: Option<crate::fem::FemConfig>,
}

/// Unified G5 structural FEM telemetry summary combining numeric metrics, Tet10 Bernstein Jacobian
/// certification, cryptographic binding hashes, and strict Pillar 3 non-physical-validation honesty.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StructuralFemTelemetrySummary {
    pub status: EvidenceStatus,
    pub verdict: VerificationVerdict,
    pub validation: ValidationLevel,
    pub externally_physically_validated: bool,
    pub mesher_used: String,
    pub num_elements: usize,
    pub num_nodes: usize,
    pub num_dofs: usize,
    pub brep_mass_kg: f64,
    pub brep_volume_mm3: f64,
    pub max_displacement_mm: f64,
    pub max_von_mises_mpa: f64,
    pub min_safety_factor: f64,
    pub guard_banded_safety_factor: f64,
    pub equilibrium_error_rel: f64,
    pub moment_equilibrium_error_rel: f64,
    pub meshing_ms: f64,
    pub solve_ms: f64,
    pub elapsed_ms: f64,
    pub model_revision_sha256: Option<String>,
    pub brep_solid_sha256: String,
    pub input_geometry_sha256: String,
    pub material_sha256: String,
    pub tnp_registry_sha256: String,
    pub bc_provenance_sha256: String,
    pub volume_mesh_sha256: Option<String>,
    pub discrete_bc_sha256: Option<String>,
    pub certificate_sha256: String,
    pub tet10_jacobian_cert: Option<crate::fem::Tet10MeshCertificationSummary>,
}

/// Cryptographically sealed, out-of-band persistence envelope storing an [`EngineeringEvidenceGraph`]
/// plus its bounded structural FEM revision ledger entries for `.hcad` (via
/// [`HCAD_EVIDENCE_ENVELOPE_KEY`]) and `.hcproj` (via [`HCPROJ_EVIDENCE_ENTRY_PATH`]).
///
/// ## Integrity Model & Forward-Compatibility Policy
/// - **Canonical semantic payload seal (`envelope_sha256`, `graph_certificate_sha256`, optional
///   `certificate_hmac_sha256`):** Covers the canonicalized semantic Rust payload produced by
///   `crate::cache::canonical_serde` (key-sorted JSON with explicit IEEE-754 `-0.0 -> +0.0`
///   normalization). Any semantic modification to fields, metrics, hashes, or non-zero floats fails
///   closed in [`Self::verify_integrity`], whereas pure JSON formatting differences (whitespace,
///   object key ordering, or `-0.0` vs `0.0`) remain semantically equivalent.
/// - **Raw-byte integrity (`.hcproj` vs `.hcad`):** Exact raw-byte immutability of persisted
///   `evidence.json` (including whitespace and `-0.0` spelling) is enforced by `.hcproj`'s
///   `manifest.json` `sha256_inventory`; standalone `.hcad` relies on canonical semantic sealing
///   paired with strict RFC 8259 pre-validation ([`validate_strict_json_str`]) and recursive
///   duplicate-key rejection.
/// - **Zero silent smuggling / forward-compatibility:** All sealed envelope structs enforce
///   `#[serde(deny_unknown_fields)]` within `schema_version == 1`. Introducing new fields in a
///   future release requires bumping [`PERSISTED_EVIDENCE_ENVELOPE_SCHEMA_VERSION`] rather than
///   silently discarding unhashed unknown fields.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PersistedEvidenceEnvelope {
    pub schema_version: u32,
    pub active_graph: EngineeringEvidenceGraph,
    #[serde(default, deserialize_with = "deserialize_bounded_fem_ledger_entries")]
    pub fem_ledger_entries: Vec<StructuralFemLedgerEntry>,
    pub envelope_sha256: String,
}

impl PersistedEvidenceEnvelope {
    /// Captures and cryptographically seals `graph` and its bounded structural FEM ledger entries.
    pub fn from_graph(graph: &EngineeringEvidenceGraph) -> Self {
        let mut active_graph = graph.clone();
        if !active_graph.verify_certificate_integrity() {
            active_graph.recompute_certificate();
        }
        let fem_ledger_entries = active_graph.artifacts.structural_fem_ledger.entries.clone();
        let mut env = Self {
            schema_version: PERSISTED_EVIDENCE_ENVELOPE_SCHEMA_VERSION,
            active_graph,
            fem_ledger_entries,
            envelope_sha256: String::new(),
        };
        env.envelope_sha256 = env.compute_envelope_sha256();
        env
    }

    /// Synchronizes `fem_ledger_entries` with `active_graph.artifacts.structural_fem_ledger`,
    /// ensures `active_graph`'s certificate is valid, and recomputes `envelope_sha256`.
    pub fn seal(&mut self) {
        self.schema_version = PERSISTED_EVIDENCE_ENVELOPE_SCHEMA_VERSION;
        if self.fem_ledger_entries.len() > STRUCTURAL_FEM_LEDGER_CAPACITY {
            let overflow = self.fem_ledger_entries.len() - STRUCTURAL_FEM_LEDGER_CAPACITY;
            self.fem_ledger_entries.drain(0..overflow);
        }
        self.active_graph
            .artifacts
            .structural_fem_ledger
            .max_entries = STRUCTURAL_FEM_LEDGER_CAPACITY;
        self.active_graph.artifacts.structural_fem_ledger.entries = self.fem_ledger_entries.clone();
        if !self.active_graph.verify_certificate_integrity() {
            self.active_graph.recompute_certificate();
        }
        self.envelope_sha256 = self.compute_envelope_sha256();
    }

    /// Computes the deterministic canonical SHA-256 digest over `schema_version`, `active_graph`,
    /// and `fem_ledger_entries`.
    pub fn compute_envelope_sha256(&self) -> String {
        #[derive(Serialize)]
        struct EnvelopePayload<'a> {
            domain: &'static str,
            schema_version: u32,
            active_graph: &'a EngineeringEvidenceGraph,
            fem_ledger_entries: &'a [StructuralFemLedgerEntry],
        }
        let payload = EnvelopePayload {
            domain: "hainbuch-persisted-evidence-envelope-v1",
            schema_version: self.schema_version,
            active_graph: &self.active_graph,
            fem_ledger_entries: &self.fem_ledger_entries,
        };
        ContentHash::from_json(&payload).0
    }

    /// Strictly verifies finite physical float values (`f32`/`f64`), envelope schema version,
    /// canonical SHA-256 seal, inner graph certificate integrity, ledger capacity & consistency,
    /// and every archived FEM entry's Schema v3 integrity.
    pub fn verify_integrity(&self) -> Result<(), String> {
        validate_all_floats_finite(self).map_err(|e| {
            format!("PersistedEvidenceEnvelope enthaelt nicht-endliche Gleitkommawerte: {e}")
        })?;
        if self.schema_version != PERSISTED_EVIDENCE_ENVELOPE_SCHEMA_VERSION {
            return Err(format!(
                "Nicht unterstuetzte PersistedEvidenceEnvelope schema_version {} (erwartet {}).",
                self.schema_version, PERSISTED_EVIDENCE_ENVELOPE_SCHEMA_VERSION
            ));
        }
        if self.envelope_sha256.len() != 64
            || !self.envelope_sha256.bytes().all(|b| b.is_ascii_hexdigit())
        {
            return Err("Ungueltiges envelope_sha256 Format (erwartet 64 Hex-Zeichen).".into());
        }
        let expected = self.compute_envelope_sha256();
        if self.envelope_sha256 != expected {
            return Err(format!(
                "PersistedEvidenceEnvelope SHA-256 Pruefsummenfehler (Manipulation erkannt: erwartet {}, gespeichert {}).",
                &expected[..12],
                &self.envelope_sha256[..self.envelope_sha256.len().min(12)]
            ));
        }
        if !self.active_graph.verify_certificate_integrity() {
            return Err(
                "Eingebetteter EngineeringEvidenceGraph hat ein ungueltiges oder manipuliertes graph_certificate_sha256."
                    .into(),
            );
        }
        if self.fem_ledger_entries.len() > STRUCTURAL_FEM_LEDGER_CAPACITY
            || self
                .active_graph
                .artifacts
                .structural_fem_ledger
                .entries
                .len()
                > STRUCTURAL_FEM_LEDGER_CAPACITY
        {
            return Err(format!(
                "StructuralFemRevisionLedger ueberschreitet Kapazitaetslimit ({STRUCTURAL_FEM_LEDGER_CAPACITY})."
            ));
        }
        let env_ledger_hash = ContentHash::from_json(&self.fem_ledger_entries);
        let graph_ledger_hash =
            ContentHash::from_json(&self.active_graph.artifacts.structural_fem_ledger.entries);
        if env_ledger_hash != graph_ledger_hash {
            return Err(
                "Inkonsistenz zwischen PersistedEvidenceEnvelope.fem_ledger_entries und active_graph.artifacts.structural_fem_ledger."
                    .into(),
            );
        }
        for (idx, entry) in self.fem_ledger_entries.iter().enumerate() {
            let integ = entry.fem_result.verify_integrity_detailed();
            if !integ.valid {
                return Err(format!(
                    "Ledger-Eintrag #{idx} fehlgeschlagen bei FemIntegrityCertificate-Pruefung: {}",
                    integ.errors.join(" | ")
                ));
            }
            let Some(ref cert) = entry.fem_result.integrity else {
                return Err(format!(
                    "Ledger-Eintrag #{idx} besitzt kein FemIntegrityCertificate."
                ));
            };
            if cert.schema_version < crate::fem::FEM_INTEGRITY_SCHEMA_VERSION {
                return Err(format!(
                    "Ledger-Eintrag #{idx} hat veraltetes Zertifikat Schema v{} (< v{}).",
                    cert.schema_version,
                    crate::fem::FEM_INTEGRITY_SCHEMA_VERSION
                ));
            }
            if cert.model_revision_sha256.as_deref() != Some(entry.model_hash.as_str())
                || cert.brep_solid_sha256 != entry.brep_solid_sha256
                || cert.input_geometry_sha256 != entry.geometry_sha256
                || cert.material_sha256 != entry.material_sha256
                || cert.tnp_registry_sha256 != entry.tnp_registry_sha256
                || cert.bc_provenance_sha256 != entry.bc_provenance_sha256
            {
                return Err(format!(
                    "Ledger-Eintrag #{idx} Metadaten stimmen nicht mit FemIntegrityCertificate ueberein."
                ));
            }
        }
        Ok(())
    }

    /// Verifies cryptographic integrity fail-closed and unwraps the inner [`EngineeringEvidenceGraph`].
    pub fn into_verified_graph(self) -> Result<EngineeringEvidenceGraph, String> {
        self.verify_integrity()?;
        Ok(self.active_graph)
    }

    /// Serializes this envelope to JSON after verifying cryptographic integrity fail-closed.
    pub fn to_json_string(&self) -> Result<String, String> {
        self.verify_integrity()?;
        serde_json::to_string(self)
            .map_err(|e| format!("Evidenz-Umschlag Serialisierung fehlgeschlagen: {e}"))
    }

    /// Serializes this envelope to UTF-8 JSON bytes after verifying cryptographic integrity fail-closed.
    pub fn to_json_vec(&self) -> Result<Vec<u8>, String> {
        self.to_json_string().map(String::into_bytes)
    }

    /// Parses a [`PersistedEvidenceEnvelope`] from JSON after strict RFC 8259 pre-validation
    /// (bounded size, depth, collection caps, recursive duplicate-key rejection including
    /// escaped-equivalent keys) using `serde_json` direct typed 0-ULP `f64`/`f32` deserialization
    /// (via `serde_json/float_roundtrip`, NEVER routed through `serde_json::Value`), then verifies
    /// finite floats and cryptographic integrity fail-closed.
    pub fn from_json_str(s: &str) -> Result<Self, String> {
        validate_strict_json_str(s, MAX_ENVELOPE_JSON_BYTES, MAX_STRICT_JSON_DEPTH)?;
        let env: Self = serde_json::from_str(s).map_err(|e| {
            format!("Evidenz-Umschlag Deserialisierung fehlgeschlagen (fail-closed): {e}")
        })?;
        env.verify_integrity()?;
        Ok(env)
    }

    /// UTF-8 byte-slice variant of [`Self::from_json_str`].
    pub fn from_json_slice(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() > MAX_ENVELOPE_JSON_BYTES {
            return Err(format!(
                "Evidenz-Umschlag ueberschreitet Groessenlimit ({} > {MAX_ENVELOPE_JSON_BYTES} Bytes).",
                bytes.len()
            ));
        }
        let s = std::str::from_utf8(bytes)
            .map_err(|e| format!("Ungueltiges UTF-8 im Evidenz-Umschlag: {e}"))?;
        Self::from_json_str(s)
    }
}

/// Maximum JSON container nesting depth enforced consistently by [`validate_strict_json_str`] and
/// [`extract_hcad_evidence_envelope_json`].
pub const MAX_STRICT_JSON_DEPTH: usize = 128;

/// Maximum serialized UTF-8 byte size accepted for a single [`PersistedEvidenceEnvelope`]
/// (`64 MiB`), generous for multi-revision Tet10 FEM/B-Rep payloads while bounding adversarial DoS
/// before deserialization.
pub const MAX_ENVELOPE_JSON_BYTES: usize = 64 * 1024 * 1024;

/// Maximum UTF-8 byte size accepted by [`extract_hcad_evidence_envelope_json`] for a `.hcad`
/// document (`128 MiB`, matching `.hcproj` archive limits).
pub const MAX_HCAD_JSON_BYTES: usize = 128 * 1024 * 1024;

/// Maximum member count allowed inside any single JSON object during strict validation (`262,144`),
/// accommodating large CAD/TNP maps while capping adversarial `HashSet`/`BTreeMap` allocation DoS.
pub const MAX_STRICT_JSON_OBJECT_MEMBERS: usize = 262_144;

/// Maximum element count allowed inside any single JSON array during strict validation (`8,388,608`),
/// accommodating dense multi-million-DOF FEM meshes/stress vectors while capping adversarial DoS.
pub const MAX_STRICT_JSON_ARRAY_ELEMENTS: usize = 8_388_608;

/// Maximum total JSON values/containers scanned across a single document (`16,777,216`).
pub const MAX_STRICT_JSON_TOTAL_VALUES: usize = 16_777_216;

/// Validates `input` as strict RFC 8259 JSON with bounded byte size (`<= max_bytes`), bounded
/// container depth (`<= max_depth`), bounded collection/value counts, strict `\uXXXX` hex digits
/// & UTF-16 surrogate validation, finite IEEE-754 `f64` number bounds, and **recursive duplicate
/// object-key rejection at EVERY nesting level** (including escaped-equivalent keys such as `"a"`
/// vs `"\u0061"`).
pub fn validate_strict_json_str(
    input: &str,
    max_bytes: usize,
    max_depth: usize,
) -> Result<(), String> {
    validate_strict_json_str_with_limits(
        input,
        max_bytes,
        max_depth,
        MAX_STRICT_JSON_OBJECT_MEMBERS,
        MAX_STRICT_JSON_ARRAY_ELEMENTS,
        MAX_STRICT_JSON_TOTAL_VALUES,
    )
}

/// Configurable-cap variant of [`validate_strict_json_str`] allowing custom per-object member,
/// per-array element, and total-value bounds.
pub fn validate_strict_json_str_with_limits(
    input: &str,
    max_bytes: usize,
    max_depth: usize,
    max_object_members: usize,
    max_array_elements: usize,
    max_total_values: usize,
) -> Result<(), String> {
    strict_json::validate_strict(
        input,
        max_bytes,
        max_depth,
        max_object_members,
        max_array_elements,
        max_total_values,
    )
}

/// Extracts and strips the optional out-of-band [`HCAD_EVIDENCE_ENVELOPE_KEY`] top-level member
/// from a `.hcad` JSON object in a single strict RFC 8259 pass WITHOUT routing the envelope
/// through `serde_json::Value` (preserving exact decimal text for 0-ULP `f64`/`f32` parsing).
///
/// Fails closed on oversized inputs (`> MAX_HCAD_JSON_BYTES`) or envelopes
/// (`> MAX_ENVELOPE_JSON_BYTES`), leading BOM, non-RFC whitespace, trailing tokens (including
/// after `{}`), nesting depth `> MAX_STRICT_JSON_DEPTH`, malformed escapes/surrogates/numbers,
/// duplicate keys at ANY nesting level (including escaped-equivalent envelope keys), and
/// non-object envelope values (such as `"hainbuch_evidence_envelope": null`).
pub fn extract_hcad_evidence_envelope_json(
    input: &str,
) -> Result<(String, Option<String>), String> {
    strict_json::extract_top_level_object_field(
        input,
        HCAD_EVIDENCE_ENVELOPE_KEY,
        MAX_HCAD_JSON_BYTES,
        MAX_ENVELOPE_JSON_BYTES,
        MAX_STRICT_JSON_DEPTH,
    )
}

/// Walks any `Serialize` value with zero heap allocation on the happy path and fails closed on
/// the first non-finite `f32` or `f64` (`NaN`, `+inf`, `-inf`), catching e.g. `serde_json`
/// narrowing large finite decimals (`3.5e38`) into `f32::INFINITY`.
pub fn validate_all_floats_finite<T: Serialize>(value: &T) -> Result<(), String> {
    finite_float_validator::validate(value)
}

fn deserialize_bounded_fem_ledger_entries<'de, D>(
    deserializer: D,
) -> Result<Vec<StructuralFemLedgerEntry>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    struct BoundedLedgerVisitor;

    impl<'de> serde::de::Visitor<'de> for BoundedLedgerVisitor {
        type Value = Vec<StructuralFemLedgerEntry>;

        fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(
                formatter,
                "Liste von hoechstens {STRUCTURAL_FEM_LEDGER_CAPACITY} StructuralFemLedgerEntry-Eintraegen"
            )
        }

        fn visit_seq<A>(self, mut seq: A) -> Result<Self::Value, A::Error>
        where
            A: serde::de::SeqAccess<'de>,
        {
            let cap_hint = seq
                .size_hint()
                .unwrap_or(0)
                .min(STRUCTURAL_FEM_LEDGER_CAPACITY);
            let mut entries = Vec::with_capacity(cap_hint);
            while entries.len() < STRUCTURAL_FEM_LEDGER_CAPACITY {
                match seq.next_element::<StructuralFemLedgerEntry>()? {
                    Some(entry) => entries.push(entry),
                    None => return Ok(entries),
                }
            }
            if seq.next_element::<serde::de::IgnoredAny>()?.is_some() {
                return Err(serde::de::Error::custom(format!(
                    "StructuralFemRevisionLedger ueberschreitet Kapazitaetslimit ({STRUCTURAL_FEM_LEDGER_CAPACITY})."
                )));
            }
            Ok(entries)
        }
    }

    deserializer.deserialize_seq(BoundedLedgerVisitor)
}

/// Zero-`unsafe`, zero-panic, single-pass RFC 8259 strict JSON scanner & top-level raw field
/// extractor enforcing recursive duplicate-key rejection, strict 4-hex-digit `\uXXXX` / UTF-16
/// surrogate validation, finite `f64` number bounds, depth limits, and collection DoS caps.
mod strict_json {
    use super::{
        MAX_STRICT_JSON_ARRAY_ELEMENTS, MAX_STRICT_JSON_OBJECT_MEMBERS,
        MAX_STRICT_JSON_TOTAL_VALUES,
    };
    use std::borrow::Cow;
    use std::collections::HashSet;

    const HARD_MAX_RECURSION_DEPTH: usize = 512;

    pub(super) fn validate_strict(
        input: &str,
        max_bytes: usize,
        max_depth: usize,
        max_object_members: usize,
        max_array_elements: usize,
        max_total_values: usize,
    ) -> Result<(), String> {
        let mut scanner = StrictJsonScanner::new(
            input,
            max_bytes,
            max_depth,
            max_object_members,
            max_array_elements,
            max_total_values,
        )?;
        scanner.scan_value()?;
        scanner.skip_ws();
        if scanner.pos != scanner.bytes.len() {
            return Err(format!(
                "Unerwartete nachfolgende Zeichen im JSON an Byte-Offset {}.",
                scanner.pos
            ));
        }
        Ok(())
    }

    pub(super) fn extract_top_level_object_field(
        input: &str,
        target_key: &str,
        max_input_bytes: usize,
        max_extracted_bytes: usize,
        max_depth: usize,
    ) -> Result<(String, Option<String>), String> {
        let mut scanner = StrictJsonScanner::new(
            input,
            max_input_bytes,
            max_depth,
            MAX_STRICT_JSON_OBJECT_MEMBERS,
            MAX_STRICT_JSON_ARRAY_ELEMENTS,
            MAX_STRICT_JSON_TOTAL_VALUES,
        )?;
        scanner.skip_ws();
        if scanner.peek() != Some(b'{') {
            return Err(scanner.err("Top-Level-JSON muss ein Objekt ('{...}') sein"));
        }
        scanner.bump_total_values()?;
        scanner.enter_depth()?;
        scanner.pos += 1;
        scanner.skip_ws();
        if scanner.peek() == Some(b'}') {
            scanner.pos += 1;
            scanner.leave_depth();
            scanner.skip_ws();
            if scanner.pos != scanner.bytes.len() {
                return Err(format!(
                    "Unerwartete nachfolgende Zeichen nach Top-Level-Objekt an Byte-Offset {}.",
                    scanner.pos
                ));
            }
            return Ok((input.to_string(), None));
        }

        let mut seen: HashSet<Cow<'_, str>> = HashSet::new();
        let mut kept_entries: Vec<&str> = Vec::new();
        let mut extracted_val: Option<&str> = None;
        let mut member_count: usize = 0;

        loop {
            member_count += 1;
            if member_count > scanner.max_object_members {
                scanner.leave_depth();
                return Err(scanner.err(format!(
                    "Maximale Anzahl JSON-Objektfelder ({}) ueberschritten",
                    scanner.max_object_members
                )));
            }
            scanner.skip_ws();
            let entry_start = scanner.pos;
            let key = scanner.parse_key_cow()?;
            if let Some(existing) = seen.get(&key) {
                let msg = format!("Doppelter JSON-Objektschluessel '{existing}' abgelehnt");
                scanner.leave_depth();
                return Err(scanner.err(msg));
            }
            let is_target = key.as_ref() == target_key;
            seen.insert(key);
            scanner.skip_ws();
            scanner.expect_byte(b':')?;
            scanner.skip_ws();
            let val_start = scanner.pos;
            scanner.scan_value()?;
            let val_end = scanner.pos;

            if is_target {
                let raw_val = &input[val_start..val_end];
                if !raw_val.starts_with('{') {
                    scanner.leave_depth();
                    return Err(format!(
                        "Ungueltiger Evidenz-Umschlag ('{target_key}' muss ein JSON-Objekt sein)."
                    ));
                }
                if raw_val.len() > max_extracted_bytes {
                    scanner.leave_depth();
                    return Err(format!(
                        "Evidenz-Umschlag ('{target_key}') ueberschreitet Groessenlimit ({} > {max_extracted_bytes} Bytes).",
                        raw_val.len()
                    ));
                }
                extracted_val = Some(raw_val);
            } else {
                kept_entries.push(&input[entry_start..val_end]);
            }

            scanner.skip_ws();
            match scanner.peek() {
                Some(b',') => {
                    scanner.pos += 1;
                }
                Some(b'}') => {
                    scanner.pos += 1;
                    scanner.leave_depth();
                    break;
                }
                _ => {
                    scanner.leave_depth();
                    return Err(scanner.err("Ungueltiges JSON-Objekt-Trennzeichen"));
                }
            }
        }
        scanner.skip_ws();
        if scanner.pos != scanner.bytes.len() {
            return Err(format!(
                "Unerwartete nachfolgende Zeichen nach Top-Level-Objekt an Byte-Offset {}.",
                scanner.pos
            ));
        }

        let Some(raw_env) = extracted_val else {
            return Ok((input.to_string(), None));
        };
        let mut rebuilt = String::with_capacity(input.len().saturating_sub(raw_env.len()) + 2);
        rebuilt.push('{');
        for (idx, ent) in kept_entries.iter().enumerate() {
            if idx > 0 {
                rebuilt.push(',');
            }
            rebuilt.push_str(ent);
        }
        rebuilt.push('}');
        Ok((rebuilt, Some(raw_env.to_string())))
    }

    struct StrictJsonScanner<'a> {
        input: &'a str,
        bytes: &'a [u8],
        pos: usize,
        depth: usize,
        max_depth: usize,
        max_object_members: usize,
        max_array_elements: usize,
        max_total_values: usize,
        total_values: usize,
    }

    impl<'a> StrictJsonScanner<'a> {
        fn new(
            input: &'a str,
            max_bytes: usize,
            max_depth: usize,
            max_object_members: usize,
            max_array_elements: usize,
            max_total_values: usize,
        ) -> Result<Self, String> {
            if input.len() > max_bytes {
                return Err(format!(
                    "JSON-Eingabe ueberschreitet Groessenlimit ({} > {max_bytes} Bytes).",
                    input.len()
                ));
            }
            if max_depth > HARD_MAX_RECURSION_DEPTH {
                return Err(format!(
                    "JSON max_depth ({max_depth}) ueberschreitet Sicherheitslimit ({HARD_MAX_RECURSION_DEPTH})."
                ));
            }
            if input.starts_with('\u{FEFF}') {
                return Err("Ungueltiges fuehrendes UTF-8 BOM (U+FEFF) im JSON abgelehnt.".into());
            }
            Ok(Self {
                input,
                bytes: input.as_bytes(),
                pos: 0,
                depth: 0,
                max_depth,
                max_object_members,
                max_array_elements,
                max_total_values,
                total_values: 0,
            })
        }

        fn err(&self, msg: impl Into<String>) -> String {
            format!("JSON-Fehler bei Byte-Offset {}: {}", self.pos, msg.into())
        }

        #[inline]
        fn peek(&self) -> Option<u8> {
            self.bytes.get(self.pos).copied()
        }

        fn skip_ws(&mut self) {
            while let Some(b) = self.peek() {
                if matches!(b, b' ' | b'\t' | b'\n' | b'\r') {
                    self.pos += 1;
                } else {
                    break;
                }
            }
        }

        fn expect_byte(&mut self, expected: u8) -> Result<(), String> {
            if self.peek() == Some(expected) {
                self.pos += 1;
                Ok(())
            } else {
                Err(self.err(format!("erwartet '{}'", expected as char)))
            }
        }

        fn enter_depth(&mut self) -> Result<(), String> {
            self.depth += 1;
            if self.depth > self.max_depth {
                return Err(self.err(format!(
                    "Maximale JSON-Verschachtelungstiefe ({}) ueberschritten",
                    self.max_depth
                )));
            }
            Ok(())
        }

        fn leave_depth(&mut self) {
            self.depth = self.depth.saturating_sub(1);
        }

        fn bump_total_values(&mut self) -> Result<(), String> {
            self.total_values += 1;
            if self.total_values > self.max_total_values {
                return Err(self.err(format!(
                    "Maximale Anzahl JSON-Werte ({}) ueberschritten",
                    self.max_total_values
                )));
            }
            Ok(())
        }

        fn consume_literal(&mut self, lit: &[u8]) -> Result<(), String> {
            if self.bytes.get(self.pos..self.pos + lit.len()) == Some(lit) {
                self.pos += lit.len();
                Ok(())
            } else {
                Err(self.err("ungueltiges JSON-Literal"))
            }
        }

        /// Strictly parses exactly 4 ASCII hexadecimal digits (`4HEXDIG`, RFC 8259 §7).
        /// Explicitly rejects leading `+`/`-` signs (e.g. `\u+041`) and whitespace.
        fn parse_hex4(&mut self) -> Result<u16, String> {
            let slice = self
                .bytes
                .get(self.pos..self.pos + 4)
                .ok_or_else(|| self.err("abgeschnittene \\uXXXX Unicode-Escape-Sequenz"))?;
            let mut val: u16 = 0;
            for &b in slice {
                let digit = match b {
                    b'0'..=b'9' => u16::from(b - b'0'),
                    b'a'..=b'f' => u16::from(b - b'a' + 10),
                    b'A'..=b'F' => u16::from(b - b'A' + 10),
                    _ => {
                        return Err(self
                            .err("ungueltige Hex-Ziffer in \\uXXXX (nur 0-9, a-f, A-F erlaubt)"));
                    }
                };
                val = (val << 4) | digit;
            }
            self.pos += 4;
            Ok(val)
        }

        fn parse_unicode_escape(&mut self) -> Result<char, String> {
            let code = self.parse_hex4()?;
            if (0xD800..=0xDBFF).contains(&code) {
                if self.bytes.get(self.pos..self.pos + 2) != Some(b"\\u") {
                    return Err(self.err("fehlender Low-Surrogate nach High-Surrogate"));
                }
                self.pos += 2;
                let low = self.parse_hex4()?;
                if !(0xDC00..=0xDFFF).contains(&low) {
                    return Err(self.err("ungueltiger Low-Surrogate"));
                }
                let combined =
                    0x10000 + (((u32::from(code) - 0xD800) << 10) | (u32::from(low) - 0xDC00));
                char::from_u32(combined).ok_or_else(|| self.err("ungueltiger Unicode-Codepoint"))
            } else if (0xDC00..=0xDFFF).contains(&code) {
                Err(self.err("isolierter Low-Surrogate abgelehnt"))
            } else {
                char::from_u32(u32::from(code))
                    .ok_or_else(|| self.err("ungueltiger Unicode-Codepoint"))
            }
        }

        fn parse_escape_char(&mut self) -> Result<char, String> {
            let Some(esc) = self.peek() else {
                return Err(self.err("abgeschnittene Escape-Sequenz"));
            };
            self.pos += 1;
            match esc {
                b'"' => Ok('"'),
                b'\\' => Ok('\\'),
                b'/' => Ok('/'),
                b'b' => Ok('\u{0008}'),
                b'f' => Ok('\u{000C}'),
                b'n' => Ok('\n'),
                b'r' => Ok('\r'),
                b't' => Ok('\t'),
                b'u' => self.parse_unicode_escape(),
                _ => Err(self.err("ungueltige JSON-Escape-Sequenz")),
            }
        }

        /// Parses a JSON object key into a zero-copy `Cow::Borrowed` when unescaped, or a decoded
        /// `Cow::Owned` when escapes are present, so escaped-equivalent keys collide cleanly.
        fn parse_key_cow(&mut self) -> Result<Cow<'a, str>, String> {
            self.skip_ws();
            self.expect_byte(b'"')?;
            let start = self.pos;
            while let Some(b) = self.peek() {
                if b == b'"' {
                    let s = &self.input[start..self.pos];
                    self.pos += 1;
                    return Ok(Cow::Borrowed(s));
                }
                if b == b'\\' {
                    break;
                }
                if b < 0x20 {
                    return Err(self.err("unmaskiertes Steuerzeichen in JSON-String"));
                }
                self.pos += 1;
            }
            if self.peek().is_none() {
                return Err(self.err("nicht geschlossener JSON-String"));
            }
            let mut out = String::from(&self.input[start..self.pos]);
            loop {
                match self.peek() {
                    Some(b'"') => {
                        self.pos += 1;
                        return Ok(Cow::Owned(out));
                    }
                    Some(b'\\') => {
                        self.pos += 1;
                        let ch = self.parse_escape_char()?;
                        out.push(ch);
                    }
                    Some(c) if c < 0x20 => {
                        return Err(self.err("unmaskiertes Steuerzeichen in JSON-String"));
                    }
                    Some(_) => {
                        let chunk_start = self.pos;
                        while let Some(b) = self.peek() {
                            if b == b'"' || b == b'\\' {
                                break;
                            }
                            if b < 0x20 {
                                return Err(self.err("unmaskiertes Steuerzeichen in JSON-String"));
                            }
                            self.pos += 1;
                        }
                        out.push_str(&self.input[chunk_start..self.pos]);
                    }
                    None => return Err(self.err("nicht geschlossener JSON-String")),
                }
            }
        }

        /// Validates a JSON string value in-place with zero heap allocation.
        fn skip_string(&mut self) -> Result<(), String> {
            self.expect_byte(b'"')?;
            loop {
                match self.peek() {
                    Some(b'"') => {
                        self.pos += 1;
                        return Ok(());
                    }
                    Some(b'\\') => {
                        self.pos += 1;
                        let _ = self.parse_escape_char()?;
                    }
                    Some(c) if c < 0x20 => {
                        return Err(self.err("unmaskiertes Steuerzeichen in JSON-String"));
                    }
                    Some(_) => {
                        self.pos += 1;
                    }
                    None => return Err(self.err("nicht geschlossener JSON-String")),
                }
            }
        }

        /// Scans a strict RFC 8259 §6 number token and rejects numbers that overflow finite `f64`
        /// (e.g. `1e309`, `-1e309`, or 310-digit integers `"9".repeat(310)`).
        fn scan_number(&mut self) -> Result<(), String> {
            let start = self.pos;
            let mut is_float = false;
            if self.peek() == Some(b'-') {
                self.pos += 1;
            }
            let int_start = self.pos;
            match self.peek() {
                Some(b'0') => {
                    self.pos += 1;
                    if matches!(self.peek(), Some(b'0'..=b'9')) {
                        return Err(self.err("fuehrende Nullen in JSON-Zahl abgelehnt"));
                    }
                }
                Some(b'1'..=b'9') => {
                    self.pos += 1;
                    while matches!(self.peek(), Some(b'0'..=b'9')) {
                        self.pos += 1;
                    }
                }
                _ => return Err(self.err("ungueltige JSON-Zahl")),
            }
            let int_digits = self.pos - int_start;
            if self.peek() == Some(b'.') {
                is_float = true;
                self.pos += 1;
                if !matches!(self.peek(), Some(b'0'..=b'9')) {
                    return Err(self.err("fehlende Nachkommastellen in JSON-Zahl"));
                }
                while matches!(self.peek(), Some(b'0'..=b'9')) {
                    self.pos += 1;
                }
            }
            if matches!(self.peek(), Some(b'e' | b'E')) {
                is_float = true;
                self.pos += 1;
                if matches!(self.peek(), Some(b'+' | b'-')) {
                    self.pos += 1;
                }
                if !matches!(self.peek(), Some(b'0'..=b'9')) {
                    return Err(self.err("fehlender Exponent in JSON-Zahl"));
                }
                while matches!(self.peek(), Some(b'0'..=b'9')) {
                    self.pos += 1;
                }
            }
            if is_float || int_digits > 19 {
                let tok = &self.input[start..self.pos];
                match tok.parse::<f64>() {
                    Ok(v) if v.is_finite() => {}
                    _ => {
                        return Err(self.err(format!(
                            "nicht-endliche oder ueberlaufende JSON-Zahl '{tok}' abgelehnt"
                        )));
                    }
                }
            }
            Ok(())
        }

        fn scan_value(&mut self) -> Result<(), String> {
            self.skip_ws();
            self.bump_total_values()?;
            match self.peek() {
                Some(b'n') => self.consume_literal(b"null"),
                Some(b't') => self.consume_literal(b"true"),
                Some(b'f') => self.consume_literal(b"false"),
                Some(b'"') => self.skip_string(),
                Some(b'-' | b'0'..=b'9') => self.scan_number(),
                Some(b'[') => {
                    self.enter_depth()?;
                    self.pos += 1;
                    self.skip_ws();
                    if self.peek() == Some(b']') {
                        self.pos += 1;
                        self.leave_depth();
                        return Ok(());
                    }
                    let mut elem_count: usize = 0;
                    loop {
                        elem_count += 1;
                        if elem_count > self.max_array_elements {
                            self.leave_depth();
                            return Err(self.err(format!(
                                "Maximale Anzahl JSON-Array-Elemente ({}) ueberschritten",
                                self.max_array_elements
                            )));
                        }
                        if let Err(e) = self.scan_value() {
                            self.leave_depth();
                            return Err(e);
                        }
                        self.skip_ws();
                        match self.peek() {
                            Some(b',') => self.pos += 1,
                            Some(b']') => {
                                self.pos += 1;
                                self.leave_depth();
                                return Ok(());
                            }
                            _ => {
                                self.leave_depth();
                                return Err(self.err("erwartet ',' oder ']' in JSON-Array"));
                            }
                        }
                    }
                }
                Some(b'{') => {
                    self.enter_depth()?;
                    self.pos += 1;
                    self.skip_ws();
                    if self.peek() == Some(b'}') {
                        self.pos += 1;
                        self.leave_depth();
                        return Ok(());
                    }
                    let mut seen: HashSet<Cow<'a, str>> = HashSet::new();
                    let mut member_count: usize = 0;
                    loop {
                        member_count += 1;
                        if member_count > self.max_object_members {
                            self.leave_depth();
                            return Err(self.err(format!(
                                "Maximale Anzahl JSON-Objektfelder ({}) ueberschritten",
                                self.max_object_members
                            )));
                        }
                        let key = match self.parse_key_cow() {
                            Ok(k) => k,
                            Err(e) => {
                                self.leave_depth();
                                return Err(e);
                            }
                        };
                        if let Some(existing) = seen.get(&key) {
                            let msg =
                                format!("Doppelter JSON-Objektschluessel '{existing}' abgelehnt");
                            self.leave_depth();
                            return Err(self.err(msg));
                        }
                        seen.insert(key);
                        self.skip_ws();
                        if let Err(e) = self.expect_byte(b':') {
                            self.leave_depth();
                            return Err(e);
                        }
                        if let Err(e) = self.scan_value() {
                            self.leave_depth();
                            return Err(e);
                        }
                        self.skip_ws();
                        match self.peek() {
                            Some(b',') => self.pos += 1,
                            Some(b'}') => {
                                self.pos += 1;
                                self.leave_depth();
                                return Ok(());
                            }
                            _ => {
                                self.leave_depth();
                                return Err(self.err("erwartet ',' oder '}' in JSON-Objekt"));
                            }
                        }
                    }
                }
                _ => Err(self.err("unerwartetes Zeichen bei JSON-Wert")),
            }
        }
    }
}

/// Zero-allocation `serde::Serializer` verifying that EVERY `f32` and `f64` reachable from a
/// serialized struct is finite (`!is_nan() && !is_infinite()`).
mod finite_float_validator {
    use serde::ser::{
        self, SerializeMap, SerializeSeq, SerializeStruct, SerializeStructVariant, SerializeTuple,
        SerializeTupleStruct, SerializeTupleVariant,
    };
    use serde::Serialize;
    use std::fmt;

    #[derive(Debug, Clone)]
    struct NonFiniteError(String);

    impl fmt::Display for NonFiniteError {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str(&self.0)
        }
    }

    impl std::error::Error for NonFiniteError {}

    impl ser::Error for NonFiniteError {
        fn custom<T: fmt::Display>(msg: T) -> Self {
            Self(msg.to_string())
        }
    }

    pub(super) fn validate<T: Serialize>(value: &T) -> Result<(), String> {
        value.serialize(FiniteFloatSerializer).map_err(|e| e.0)
    }

    #[derive(Clone, Copy)]
    struct FiniteFloatSerializer;

    struct CompoundCheck;

    impl ser::Serializer for FiniteFloatSerializer {
        type Ok = ();
        type Error = NonFiniteError;
        type SerializeSeq = CompoundCheck;
        type SerializeTuple = CompoundCheck;
        type SerializeTupleStruct = CompoundCheck;
        type SerializeTupleVariant = CompoundCheck;
        type SerializeMap = CompoundCheck;
        type SerializeStruct = CompoundCheck;
        type SerializeStructVariant = CompoundCheck;

        fn serialize_bool(self, _v: bool) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_i8(self, _v: i8) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_i16(self, _v: i16) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_i32(self, _v: i32) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_i64(self, _v: i64) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_i128(self, _v: i128) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_u8(self, _v: u8) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_u16(self, _v: u16) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_u32(self, _v: u32) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_u64(self, _v: u64) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_u128(self, _v: u128) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_f32(self, v: f32) -> Result<(), NonFiniteError> {
            if v.is_finite() {
                Ok(())
            } else {
                Err(NonFiniteError(format!(
                    "nicht-endlicher f32-Wert ({v}) abgelehnt"
                )))
            }
        }
        fn serialize_f64(self, v: f64) -> Result<(), NonFiniteError> {
            if v.is_finite() {
                Ok(())
            } else {
                Err(NonFiniteError(format!(
                    "nicht-endlicher f64-Wert ({v}) abgelehnt"
                )))
            }
        }
        fn serialize_char(self, _v: char) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_str(self, _v: &str) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_bytes(self, _v: &[u8]) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_none(self) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_some<T: ?Sized + Serialize>(self, value: &T) -> Result<(), NonFiniteError> {
            value.serialize(self)
        }
        fn serialize_unit(self) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_unit_struct(self, _name: &'static str) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_unit_variant(
            self,
            _name: &'static str,
            _variant_index: u32,
            _variant: &'static str,
        ) -> Result<(), NonFiniteError> {
            Ok(())
        }
        fn serialize_newtype_struct<T: ?Sized + Serialize>(
            self,
            _name: &'static str,
            value: &T,
        ) -> Result<(), NonFiniteError> {
            value.serialize(self)
        }
        fn serialize_newtype_variant<T: ?Sized + Serialize>(
            self,
            _name: &'static str,
            _variant_index: u32,
            variant: &'static str,
            value: &T,
        ) -> Result<(), NonFiniteError> {
            value
                .serialize(self)
                .map_err(|e| NonFiniteError(format!("{variant}.{e}")))
        }
        fn serialize_seq(self, _len: Option<usize>) -> Result<CompoundCheck, NonFiniteError> {
            Ok(CompoundCheck)
        }
        fn serialize_tuple(self, _len: usize) -> Result<CompoundCheck, NonFiniteError> {
            Ok(CompoundCheck)
        }
        fn serialize_tuple_struct(
            self,
            _name: &'static str,
            _len: usize,
        ) -> Result<CompoundCheck, NonFiniteError> {
            Ok(CompoundCheck)
        }
        fn serialize_tuple_variant(
            self,
            _name: &'static str,
            _variant_index: u32,
            _variant: &'static str,
            _len: usize,
        ) -> Result<CompoundCheck, NonFiniteError> {
            Ok(CompoundCheck)
        }
        fn serialize_map(self, _len: Option<usize>) -> Result<CompoundCheck, NonFiniteError> {
            Ok(CompoundCheck)
        }
        fn serialize_struct(
            self,
            _name: &'static str,
            _len: usize,
        ) -> Result<CompoundCheck, NonFiniteError> {
            Ok(CompoundCheck)
        }
        fn serialize_struct_variant(
            self,
            _name: &'static str,
            _variant_index: u32,
            _variant: &'static str,
            _len: usize,
        ) -> Result<CompoundCheck, NonFiniteError> {
            Ok(CompoundCheck)
        }
    }

    impl SerializeSeq for CompoundCheck {
        type Ok = ();
        type Error = NonFiniteError;
        fn serialize_element<T: ?Sized + Serialize>(
            &mut self,
            value: &T,
        ) -> Result<(), NonFiniteError> {
            value.serialize(FiniteFloatSerializer)
        }
        fn end(self) -> Result<(), NonFiniteError> {
            Ok(())
        }
    }

    impl SerializeTuple for CompoundCheck {
        type Ok = ();
        type Error = NonFiniteError;
        fn serialize_element<T: ?Sized + Serialize>(
            &mut self,
            value: &T,
        ) -> Result<(), NonFiniteError> {
            value.serialize(FiniteFloatSerializer)
        }
        fn end(self) -> Result<(), NonFiniteError> {
            Ok(())
        }
    }

    impl SerializeTupleStruct for CompoundCheck {
        type Ok = ();
        type Error = NonFiniteError;
        fn serialize_field<T: ?Sized + Serialize>(
            &mut self,
            value: &T,
        ) -> Result<(), NonFiniteError> {
            value.serialize(FiniteFloatSerializer)
        }
        fn end(self) -> Result<(), NonFiniteError> {
            Ok(())
        }
    }

    impl SerializeTupleVariant for CompoundCheck {
        type Ok = ();
        type Error = NonFiniteError;
        fn serialize_field<T: ?Sized + Serialize>(
            &mut self,
            value: &T,
        ) -> Result<(), NonFiniteError> {
            value.serialize(FiniteFloatSerializer)
        }
        fn end(self) -> Result<(), NonFiniteError> {
            Ok(())
        }
    }

    impl SerializeMap for CompoundCheck {
        type Ok = ();
        type Error = NonFiniteError;
        fn serialize_key<T: ?Sized + Serialize>(&mut self, key: &T) -> Result<(), NonFiniteError> {
            key.serialize(FiniteFloatSerializer)
        }
        fn serialize_value<T: ?Sized + Serialize>(
            &mut self,
            value: &T,
        ) -> Result<(), NonFiniteError> {
            value.serialize(FiniteFloatSerializer)
        }
        fn end(self) -> Result<(), NonFiniteError> {
            Ok(())
        }
    }

    impl SerializeStruct for CompoundCheck {
        type Ok = ();
        type Error = NonFiniteError;
        fn serialize_field<T: ?Sized + Serialize>(
            &mut self,
            key: &'static str,
            value: &T,
        ) -> Result<(), NonFiniteError> {
            value
                .serialize(FiniteFloatSerializer)
                .map_err(|e| NonFiniteError(format!("{key}.{e}")))
        }
        fn end(self) -> Result<(), NonFiniteError> {
            Ok(())
        }
    }

    impl SerializeStructVariant for CompoundCheck {
        type Ok = ();
        type Error = NonFiniteError;
        fn serialize_field<T: ?Sized + Serialize>(
            &mut self,
            key: &'static str,
            value: &T,
        ) -> Result<(), NonFiniteError> {
            value
                .serialize(FiniteFloatSerializer)
                .map_err(|e| NonFiniteError(format!("{key}.{e}")))
        }
        fn end(self) -> Result<(), NonFiniteError> {
            Ok(())
        }
    }
}

/// Cached typed payloads held alongside the provenance DAG so incremental refreshes avoid
/// redundant OCCT ray-casting, balancing, Campbell, clamping, or Monte-Carlo runs.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub structural_fem: Option<EngineeringEvidence<crate::fem::FemResult>>,
    /// Bounded LRU revision-keyed structural FEM ledger preserving verified solves across
    /// Undo/Redo and cold `.hcad`/`.hcproj` persistence without destroying prior revisions.
    #[serde(default, skip_serializing_if = "StructuralFemRevisionLedger::is_empty")]
    pub structural_fem_ledger: StructuralFemRevisionLedger,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thermal_fem: Option<EngineeringEvidence<crate::fem_physics::ThermalAnalysisResult>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thermomechanical_fem:
        Option<EngineeringEvidence<crate::fem_physics::ThermoMechanicalResult>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub modal_fem: Option<EngineeringEvidence<crate::fem::ModalAnalysisResult>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub buckling_fem: Option<EngineeringEvidence<crate::fem_physics::BucklingAnalysisResult>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub elastoplastic_fem: Option<EngineeringEvidence<crate::fem_physics::ElastoplasticResult>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contact_fem: Option<EngineeringEvidence<crate::fem_physics::MultiBodyContactResult>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nbody_contact_fem: Option<EngineeringEvidence<crate::fem_physics::NBodyContactResult>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nlgeom_fem: Option<EngineeringEvidence<crate::fem_physics::NlgeomResult>>,
    /// Diagnostic-only slot: any presence ALWAYS triggers fail-closed `MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exploratory_multiphysics_fem:
        Option<EngineeringEvidence<crate::fem::MultiPhysicsIntegrityCertificate>>,
}

/// Full Engineering Evidence Graph tracking root inputs, analysis nodes, transitive staleness,
/// uncertainty budgets, documented limitations, and cryptographic release-gate provenance.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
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
    /// Deterministic canonical SHA-256 digest of the [`EngineeringScenario`] evaluated by this graph.
    #[serde(default)]
    pub scenario_sha256: String,
    /// Deterministic v3 canonical OCCT B-Rep solid SHA-256 of the active model revision.
    #[serde(default)]
    pub fem_brep_solid_sha256: String,
    /// Deterministic v2 full mesh coordinates/indices/topology SHA-256 of the active model revision.
    #[serde(default)]
    pub fem_geometry_sha256: String,
    /// Deterministic v2 material specification SHA-256 of the active model revision.
    #[serde(default)]
    pub fem_material_sha256: String,
    /// Deterministic v2 TNP registry SHA-256 of the active model revision.
    #[serde(default)]
    pub fem_tnp_registry_sha256: String,
    /// Authoritative expected structural FEM load case & boundary configuration for this graph
    /// (populated from `EngineeringScenario.structural_fem_load_case`, `set_expected_fem_load_case`,
    /// or `attach_fem_evidence` and sealed into the cryptographic graph certificate).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_fem_config: Option<crate::fem::FemConfig>,
    /// Deterministic v2 SHA-256 of `expected_fem_config` resolved against the active `(mesh, tnp_registry)`.
    #[serde(default)]
    pub expected_fem_bc_sha256: String,
    /// Tracks whether `expected_fem_config` is governed by `EngineeringScenario.structural_fem_load_case`.
    #[serde(default)]
    pub expected_fem_bc_from_scenario: bool,
    /// Authoritative expected 3D thermal FEM configuration and its Schema v3 physics config digest.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_thermal_fem_config: Option<crate::fem::ThermalFemConfig>,
    #[serde(default)]
    pub expected_thermal_fem_config_sha256: String,
    /// Authoritative expected coupled 3D thermo-mechanical FEM configuration and its Schema v3 digest.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_thermomechanical_fem_config: Option<crate::fem::ThermoMechanicalFemConfig>,
    #[serde(default)]
    pub expected_thermomechanical_fem_config_sha256: String,
    /// Authoritative expected 3D modal FEM configuration and its Schema v3 digest.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_modal_fem_config: Option<crate::fem::ModalFemConfig>,
    #[serde(default)]
    pub expected_modal_fem_config_sha256: String,
    /// Authoritative expected 3D linear buckling FEM configuration and its Schema v3 digest.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_buckling_fem_config: Option<crate::fem::BucklingFemConfig>,
    #[serde(default)]
    pub expected_buckling_fem_config_sha256: String,
    /// Authoritative expected 3D J2 elastoplastic FEM configuration and its Schema v3 digest.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_elastoplastic_fem_config: Option<crate::fem::ElastoplasticFemConfig>,
    #[serde(default)]
    pub expected_elastoplastic_fem_config_sha256: String,
    /// Authoritative expected 2-/N-body frictional contact FEM configuration and its Schema v3 digest
    /// (binding ALL participating CAD B-Reps, world poses, materials, provenance trust & contact params).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_contact_fem_config: Option<crate::fem::MultiBodyContactFemConfig>,
    #[serde(default)]
    pub expected_contact_fem_config_sha256: String,
    /// Authoritative expected 3D Total-Lagrangian NLGEOM FEM configuration and its Schema v3 digest.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_nlgeom_fem_config: Option<crate::fem::NlgeomFemConfig>,
    #[serde(default)]
    pub expected_nlgeom_fem_config_sha256: String,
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
/// Semantic alias for [`NODE_MONTE_CARLO`] matching scenario invalidation specs.
pub const NODE_TOLERANCE_MONTE_CARLO: &str = NODE_MONTE_CARLO;
pub const NODE_STRUCTURAL_FEM: &str = "analysis.structural_fem";
pub const NODE_THERMAL_FEM: &str = "analysis.thermal_fem";
pub const NODE_THERMOMECHANICAL_FEM: &str = "analysis.thermomechanical_fem";
pub const NODE_MODAL_FEM: &str = "analysis.modal_fem";
pub const NODE_BUCKLING_FEM: &str = "analysis.buckling_fem";
pub const NODE_ELASTOPLASTIC_FEM: &str = "analysis.elastoplastic_fem";
pub const NODE_CONTACT_FEM: &str = "analysis.contact_fem";
pub const NODE_NLGEOM_FEM: &str = "analysis.nlgeom_fem";
pub const NODE_EXPLORATORY_MULTIPHYSICS_FEM: &str = "analysis.exploratory_multiphysics_fem";
pub const NODE_RELEASE_GATE: &str = "gate.workholding_release";

/// Authoritative composite identity binding a live CAD document/B-Rep revision, optional active
/// structural FEM result certificate, live [`EngineeringScenario`], and [`ValidationPolicy`] into
/// a single deterministic SHA-256 freshness fingerprint.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct EvidenceWorkspaceIdentity {
    pub doc_name: String,
    pub model_revision_sha256: String,
    pub brep_solid_sha256: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fem_result_cert_sha256: Option<String>,
    pub scenario_sha256: String,
    pub policy_name: String,
    pub policy_digest_sha256: String,
    pub combined_sha256: String,
}

impl EvidenceWorkspaceIdentity {
    /// Computes a deterministic [`EvidenceWorkspaceIdentity`] from live model/FEM fingerprints,
    /// [`EngineeringScenario`], and [`ValidationPolicy`].
    pub fn compute(
        doc_name: impl Into<String>,
        model_revision_sha256: impl Into<String>,
        brep_solid_sha256: impl Into<String>,
        fem_result_cert_sha256: Option<String>,
        scenario: &EngineeringScenario,
        policy: &ValidationPolicy,
    ) -> Self {
        let doc_name = doc_name.into();
        let model_revision_sha256 = model_revision_sha256.into();
        let brep_solid_sha256 = brep_solid_sha256.into();
        let scenario_sha256 = scenario.scenario_digest_sha256();
        let policy_name = policy.name.clone();
        let policy_digest_sha256 = policy.policy_digest_sha256();
        let combined_sha256 = compute_evidence_scenario_identity(
            &doc_name,
            &model_revision_sha256,
            &brep_solid_sha256,
            fem_result_cert_sha256.as_deref(),
            &scenario_sha256,
            &policy_name,
            &policy_digest_sha256,
        );
        Self {
            doc_name,
            model_revision_sha256,
            brep_solid_sha256,
            fem_result_cert_sha256,
            scenario_sha256,
            policy_name,
            policy_digest_sha256,
            combined_sha256,
        }
    }

    /// Returns exact German drift reasons comparing this captured identity against `live`.
    /// An empty vector means both identities match 100%.
    pub fn diff_reasons_de(&self, live: &Self) -> Vec<String> {
        let mut reasons = Vec::new();
        if self.doc_name != live.doc_name {
            reasons.push(format!(
                "Aktives Dokument gewechselt ('{}' -> '{}')",
                self.doc_name, live.doc_name
            ));
        }
        if self.model_revision_sha256 != live.model_revision_sha256
            || self.brep_solid_sha256 != live.brep_solid_sha256
        {
            reasons.push("3D-Modell oder B-Rep-Geometrie/Werkstoff geaendert".into());
        }
        if self.fem_result_cert_sha256 != live.fem_result_cert_sha256 {
            reasons.push("3D-FEM-Ergebniszertifikat geaendert oder abgeloest".into());
        }
        if self.scenario_sha256 != live.scenario_sha256 {
            reasons.push("Betriebsszenario, Anforderungen oder OEM-Spezifikation geaendert".into());
        }
        if self.policy_name != live.policy_name
            || self.policy_digest_sha256 != live.policy_digest_sha256
        {
            reasons.push(format!(
                "Freigabe-Policy geaendert ('{}' -> '{}')",
                self.policy_name, live.policy_name
            ));
        }
        if reasons.is_empty() && self.combined_sha256 != live.combined_sha256 {
            reasons.push("Gesamt-Identitaets-Hash abgewichen".into());
        }
        reasons
    }
}

/// Computes a deterministic composite SHA-256 freshness digest binding document name, model
/// revision, B-Rep solid, optional FEM result certificate, scenario digest, and validation policy.
pub fn compute_evidence_scenario_identity(
    doc_name: &str,
    model_revision_sha256: &str,
    brep_solid_sha256: &str,
    fem_result_cert_sha256: Option<&str>,
    scenario_sha256: &str,
    policy_name: &str,
    policy_digest_sha256: &str,
) -> String {
    #[derive(Serialize)]
    struct IdentityPayload<'a> {
        domain: &'static str,
        doc_name: &'a str,
        model_revision_sha256: &'a str,
        brep_solid_sha256: &'a str,
        fem_result_cert_sha256: Option<&'a str>,
        scenario_sha256: &'a str,
        policy_name: &'a str,
        policy_digest_sha256: &'a str,
    }
    ContentHash::from_json(&IdentityPayload {
        domain: "hainbuch-evidence-workspace-identity-v1",
        doc_name,
        model_revision_sha256,
        brep_solid_sha256,
        fem_result_cert_sha256,
        scenario_sha256,
        policy_name,
        policy_digest_sha256,
    })
    .0
}

struct RootHashes {
    geometry: ContentHash,
    material: ContentHash,
    thermal: ContentHash,
    kinematics: ContentHash,
    clamping_loads: ContentHash,
    requirements: ContentHash,
    fem_brep_solid_sha256: String,
    fem_geometry_sha256: String,
    fem_material_sha256: String,
    fem_tnp_registry_sha256: String,
    geometry_fingerprint_error: Option<String>,
    material_fingerprint_error: Option<String>,
    material_verified: bool,
    material_drift_reason: Option<String>,
}

struct DocumentModelFingerprints {
    model_hash: ContentHash,
    brep_solid_sha256: String,
    geometry_sha256: String,
    tnp_registry_sha256: String,
}

fn quantize_for_hash(v: f64) -> f64 {
    if v.is_finite() {
        (v * 1e6).round()
    } else {
        v
    }
}

fn compute_document_model_fingerprints_from_parts(
    doc: &PartDocument,
    geometry_stale: bool,
    blocked_feature_ids: &[crate::FeatureId],
    solid: Option<&hainbuch_kernel::BrepSolid>,
    mesh: &hainbuch_kernel::RenderMesh,
    mass_props: &hainbuch_kernel::MassProperties,
    tnp_registry: &crate::tnp::TnpRegistry,
) -> Result<DocumentModelFingerprints, String> {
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
        fem_brep_solid_sha256: &'a str,
        fem_geometry_sha256: &'a str,
        fem_tnp_registry_sha256: &'a str,
    }
    let has_solid = solid.is_some();
    let fem_brep_solid_sha256 = match solid {
        Some(s) => crate::fem::compute_brep_solid_fingerprint_v3(s)?,
        None => String::new(),
    };
    let fem_geometry_sha256 = crate::fem::compute_fem_geometry_fingerprint_v2(mesh, mass_props)?;
    let fem_tnp_registry_sha256 =
        crate::fem::compute_fem_tnp_registry_fingerprint_v2(Some(tnp_registry))?;
    let geom_payload = GeomRootPayload {
        features: &doc.features,
        parameters: &doc.parameters,
        parameter_bindings: &doc.parameter_bindings,
        rollback_count: doc.rollback_count,
        geometry_stale,
        blocked_feature_ids,
        has_solid,
        volume_mm3: quantize_for_hash(mass_props.volume_mm3),
        surface_area_mm2: quantize_for_hash(mass_props.surface_area_mm2),
        bbox_min: mass_props.bbox_min.map(quantize_for_hash),
        bbox_max: mass_props.bbox_max.map(quantize_for_hash),
        face_count: mesh.faces.len(),
        edge_count: mesh.edges.len(),
        fem_brep_solid_sha256: &fem_brep_solid_sha256,
        fem_geometry_sha256: &fem_geometry_sha256,
        fem_tnp_registry_sha256: &fem_tnp_registry_sha256,
    };
    Ok(DocumentModelFingerprints {
        model_hash: ContentHash::from_json(&geom_payload),
        brep_solid_sha256: fem_brep_solid_sha256,
        geometry_sha256: fem_geometry_sha256,
        tnp_registry_sha256: fem_tnp_registry_sha256,
    })
}

fn domain_separated_model_hash_error(
    doc: &PartDocument,
    has_solid: bool,
    err: &str,
) -> ContentHash {
    #[derive(Serialize)]
    struct ModelHashErrorPayload<'a> {
        domain: &'static str,
        part_name: &'a str,
        has_solid: bool,
        feature_count: usize,
        error: &'a str,
    }
    ContentHash::from_json(&ModelHashErrorPayload {
        domain: "hainbuch-document-model-hash-fingerprint-error-v1",
        part_name: &doc.name,
        has_solid,
        feature_count: doc.features.len(),
        error: err,
    })
}

/// Fallible authoritative canonical document/model revision hash shared by
/// [`EngineeringEvidenceGraph::model_hash`] and [`crate::fem::capture_fem_model_binding`].
///
/// Fails closed (`Err`) if B-Rep solid, mesh/mass geometry, or TNP registry fingerprinting fails
/// instead of silently substituting empty digest strings.
pub fn try_compute_document_model_hash(
    doc: &PartDocument,
    build: &RebuildOutput,
) -> Result<ContentHash, String> {
    try_compute_document_model_hash_from_parts(
        doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        build.solid.as_ref(),
        &build.mesh,
        &build.mass_props,
        &build.tnp_registry,
    )
}

/// Fallible part-by-part variant of [`try_compute_document_model_hash`] returning an explicit
/// `Result` without silent empty-hash fallbacks.
pub fn try_compute_document_model_hash_from_parts(
    doc: &PartDocument,
    geometry_stale: bool,
    blocked_feature_ids: &[crate::FeatureId],
    solid: Option<&hainbuch_kernel::BrepSolid>,
    mesh: &hainbuch_kernel::RenderMesh,
    mass_props: &hainbuch_kernel::MassProperties,
    tnp_registry: &crate::tnp::TnpRegistry,
) -> Result<ContentHash, String> {
    compute_document_model_fingerprints_from_parts(
        doc,
        geometry_stale,
        blocked_feature_ids,
        solid,
        mesh,
        mass_props,
        tnp_registry,
    )
    .map(|fp| fp.model_hash)
}

/// Computes the single authoritative canonical document/model revision hash shared by
/// [`EngineeringEvidenceGraph::model_hash`] and [`crate::fem::capture_fem_model_binding`].
///
/// Binds the full parametric feature tree, parameters, parameter bindings, rollback state,
/// staleness/blocked flags, B-Rep mass properties, deterministic v2 full mesh/topology fingerprint,
/// and deterministic v2 TNP registry fingerprint. Prefer [`try_compute_document_model_hash`] for
/// explicit `Result` propagation; on fingerprint failure this wrapper emits a domain-separated
/// error-tagged hash instead of silently substituting empty component digests.
pub fn compute_document_model_hash(doc: &PartDocument, build: &RebuildOutput) -> ContentHash {
    compute_document_model_hash_from_parts(
        doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        build.solid.as_ref(),
        &build.mesh,
        &build.mass_props,
        &build.tnp_registry,
    )
}

/// Part-by-part variant of [`compute_document_model_hash`] for controllers (e.g. Desktop UI)
/// that hold unpacked `RebuildOutput` components without duplicating the B-Rep solid.
pub fn compute_document_model_hash_from_parts(
    doc: &PartDocument,
    geometry_stale: bool,
    blocked_feature_ids: &[crate::FeatureId],
    solid: Option<&hainbuch_kernel::BrepSolid>,
    mesh: &hainbuch_kernel::RenderMesh,
    mass_props: &hainbuch_kernel::MassProperties,
    tnp_registry: &crate::tnp::TnpRegistry,
) -> ContentHash {
    match try_compute_document_model_hash_from_parts(
        doc,
        geometry_stale,
        blocked_feature_ids,
        solid,
        mesh,
        mass_props,
        tnp_registry,
    ) {
        Ok(hash) => hash,
        Err(err) => domain_separated_model_hash_error(doc, solid.is_some(), &err),
    }
}

fn compute_root_hashes(
    doc: &PartDocument,
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
) -> RootHashes {
    #[derive(Serialize)]
    struct MatRootPayload {
        material: crate::MaterialKind,
        material_status: crate::document::MaterialAssignmentStatus,
        density_g_cm3: f64,
        youngs_modulus_mpa: f64,
        poissons_ratio: f64,
        yield_strength_mpa: f64,
        thermal_expansion_per_k: f64,
        #[serde(skip_serializing_if = "Option::is_none")]
        linked_source_drift_detected: Option<bool>,
        #[serde(skip_serializing_if = "Option::is_none")]
        linked_source_live_sha256: Option<String>,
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

    let (
        geometry_hash,
        fem_brep_solid_sha256,
        fem_geometry_sha256,
        fem_tnp_registry_sha256,
        geometry_fingerprint_error,
    ) = match compute_document_model_fingerprints_from_parts(
        doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        build.solid.as_ref(),
        &build.mesh,
        &build.mass_props,
        &build.tnp_registry,
    ) {
        Ok(fp) => (
            fp.model_hash,
            fp.brep_solid_sha256,
            fp.geometry_sha256,
            fp.tnp_registry_sha256,
            None,
        ),
        Err(err) => (
            domain_separated_model_hash_error(doc, build.solid.is_some(), &err),
            String::new(),
            String::new(),
            String::new(),
            Some(err),
        ),
    };
    let link_audit = doc.audit_linked_cad_sources(Some(build));
    let material_verified = doc.has_verified_material() && link_audit.effective_material_verified;
    let effective_material_status = if material_verified {
        link_audit.effective_material_status
    } else {
        crate::document::MaterialAssignmentStatus::UnassignedUnknown
    };
    let material_drift_reason = if link_audit.drift_detected {
        link_audit.drift_reason.clone()
    } else {
        None
    };
    let (fem_material_sha256, material_fingerprint_error) = if !material_verified {
        (String::new(), None)
    } else {
        match crate::fem::compute_fem_material_fingerprint_v2(doc.material) {
            Ok(h) => (h, None),
            Err(err) => (String::new(), Some(err)),
        }
    };
    let mat_payload = MatRootPayload {
        material: doc.material,
        material_status: effective_material_status,
        density_g_cm3: doc.material.density_g_cm3(),
        youngs_modulus_mpa: doc.material.youngs_modulus_mpa(),
        poissons_ratio: doc.material.poissons_ratio(),
        yield_strength_mpa: doc.material.yield_strength_mpa(),
        thermal_expansion_per_k: doc.material.thermal_expansion_per_k(),
        linked_source_drift_detected: link_audit
            .has_linked_sources
            .then_some(link_audit.drift_detected),
        linked_source_live_sha256: if link_audit.has_linked_sources {
            link_audit.detected_live_source_sha256.clone()
        } else {
            None
        },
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
        geometry: geometry_hash,
        material: ContentHash::from_json(&mat_payload),
        thermal: ContentHash::from_json(&thermal_payload),
        kinematics: ContentHash::from_json(&kin_payload),
        clamping_loads: ContentHash::from_json(&loads_payload),
        requirements: ContentHash::from_json(&req_payload),
        fem_brep_solid_sha256,
        fem_geometry_sha256,
        fem_material_sha256,
        fem_tnp_registry_sha256,
        geometry_fingerprint_error,
        material_fingerprint_error,
        material_verified,
        material_drift_reason,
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

fn canonical_force_bits(force_n: [f64; 3]) -> [u64; 3] {
    force_n.map(|v| {
        if v == 0.0 {
            0.0_f64.to_bits()
        } else {
            v.to_bits()
        }
    })
}

fn sorted_unique_u32(ids: &[u32]) -> Vec<u32> {
    let mut out = ids.to_vec();
    out.sort_unstable();
    out.dedup();
    out
}

fn fem_mesh_config_changed(a: &crate::fem::FemConfig, b: &crate::fem::FemConfig) -> bool {
    a.mesher != b.mesher || a.grid_resolution != b.grid_resolution
}

fn fem_load_or_bc_changed(a: &crate::fem::FemConfig, b: &crate::fem::FemConfig) -> bool {
    a.fixed_side != b.fixed_side
        || a.load_side != b.load_side
        || canonical_force_bits(a.force_n) != canonical_force_bits(b.force_n)
        || sorted_unique_u32(&a.fixed_face_ids) != sorted_unique_u32(&b.fixed_face_ids)
        || sorted_unique_u32(&a.load_face_ids) != sorted_unique_u32(&b.load_face_ids)
        || ContentHash::from_json(&a.fixed_refs) != ContentHash::from_json(&b.fixed_refs)
        || ContentHash::from_json(&a.load_refs) != ContentHash::from_json(&b.load_refs)
}

fn classify_fem_drift_reasons(
    fem_res: &crate::fem::FemResult,
    live_binding: &crate::fem::FemModelBindingContext,
    live_bc_sha256: &str,
    solved_cfg: Option<&crate::fem::FemConfig>,
    expected_cfg: &crate::fem::FemConfig,
    doc_material: crate::MaterialKind,
) -> Vec<FemStaleReason> {
    let mut reasons = Vec::new();
    let integ = fem_res.verify_integrity_detailed();
    if !integ.valid {
        reasons.push(FemStaleReason::IntegrityOrBindingFailed(
            integ.errors.join(" | "),
        ));
    }
    let Some(ref cert) = fem_res.integrity else {
        if reasons.is_empty() {
            reasons.push(FemStaleReason::IntegrityOrBindingFailed(
                "FemIntegrityCertificate fehlt.".into(),
            ));
        }
        return reasons;
    };
    if cert.model_revision_sha256.as_deref() != Some(live_binding.model_hash())
        || cert.brep_solid_sha256 != live_binding.brep_solid_sha256()
        || cert.input_geometry_sha256 != live_binding.geometry_sha256()
        || cert.tnp_registry_sha256 != live_binding.tnp_registry_sha256()
    {
        reasons.push(FemStaleReason::ModelGeometryChanged);
    }
    if cert.material_sha256 != live_binding.material_sha256()
        || expected_cfg.material != doc_material
        || solved_cfg.is_some_and(|sc| sc.material != expected_cfg.material)
    {
        reasons.push(FemStaleReason::MaterialChanged);
    }
    if let Some(sc) = solved_cfg {
        if fem_load_or_bc_changed(sc, expected_cfg) {
            reasons.push(FemStaleReason::LoadOrBoundaryChanged);
        }
        if fem_mesh_config_changed(sc, expected_cfg) {
            reasons.push(FemStaleReason::MeshConfigChanged);
        }
    }
    if cert.bc_provenance_sha256 != live_bc_sha256
        && !reasons.iter().any(|r| {
            matches!(
                r,
                FemStaleReason::MaterialChanged
                    | FemStaleReason::LoadOrBoundaryChanged
                    | FemStaleReason::MeshConfigChanged
                    | FemStaleReason::ModelGeometryChanged
            )
        })
    {
        reasons.push(FemStaleReason::BcProvenanceMismatch);
    }
    if reasons.is_empty() {
        reasons.push(FemStaleReason::NoMatchingLedgerEntry);
    }
    reasons
}

/// Evaluates whether a [`crate::fem::FemResult`] is strictly fresh, integrity-intact, numerically
/// verified, and cryptographically bound to the live unpacked model parts and `expected_cfg`.
///
/// Returns `Ok(())` ONLY when ALL Schema v3 integrity, model-binding, BC-provenance, and numerical
/// equilibrium checks pass against the live B-Rep solid; otherwise returns `Err(reasons)` detailing
/// every exact drift cause (geometry, material, load/BC, mesh config, integrity, or unavailable solid).
#[allow(clippy::too_many_arguments)]
pub fn evaluate_fem_result_freshness_from_parts(
    doc: &PartDocument,
    geometry_stale: bool,
    blocked_feature_ids: &[crate::FeatureId],
    solid: Option<&hainbuch_kernel::BrepSolid>,
    mesh: &hainbuch_kernel::RenderMesh,
    mass_props: &hainbuch_kernel::MassProperties,
    tnp_registry: &crate::tnp::TnpRegistry,
    fem_res: &crate::fem::FemResult,
    solved_cfg: Option<&crate::fem::FemConfig>,
    expected_cfg: &crate::fem::FemConfig,
) -> Result<(), Vec<FemStaleReason>> {
    let Some(solid_ref) = solid else {
        return Err(vec![FemStaleReason::ModelBindingUnavailable(
            "Kein aktiver 3D-B-Rep-Solid vorhanden.".into(),
        )]);
    };
    let live_binding = match crate::fem::capture_fem_model_binding_from_parts(
        doc,
        geometry_stale,
        blocked_feature_ids,
        solid_ref,
        mesh,
        mass_props,
        tnp_registry,
    ) {
        Ok(b) => b,
        Err(err) => return Err(vec![FemStaleReason::ModelBindingUnavailable(err)]),
    };
    if expected_cfg.material != doc.material {
        return Err(vec![FemStaleReason::MaterialChanged]);
    }
    let live_bc_sha256 = match crate::fem::compute_fem_bc_provenance_fingerprint_v2(
        expected_cfg,
        mesh,
        Some(tnp_registry),
    ) {
        Ok(h) => h,
        Err(err) => return Err(vec![FemStaleReason::IntegrityOrBindingFailed(err)]),
    };
    let binding_ok = fem_res
        .verify_model_binding(&live_binding, expected_cfg, mesh, Some(tnp_registry))
        .is_ok();
    let num_ok = fem_res.status != crate::fem::FemStatus::Valid
        || fem_res.verify_numerical_invariants().valid;
    if binding_ok && num_ok {
        Ok(())
    } else {
        let mut reasons = classify_fem_drift_reasons(
            fem_res,
            &live_binding,
            &live_bc_sha256,
            solved_cfg,
            expected_cfg,
            doc.material,
        );
        if !num_ok {
            let num = fem_res.verify_numerical_invariants();
            reasons.push(FemStaleReason::IntegrityOrBindingFailed(
                num.errors.join(" | "),
            ));
        }
        Err(reasons)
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
    if let Some(ref a) = artifacts.structural_fem {
        insert_entry(&mut manifest, NODE_STRUCTURAL_FEM, a);
    }
    if let Some(ref a) = artifacts.thermal_fem {
        insert_entry(&mut manifest, NODE_THERMAL_FEM, a);
    }
    if let Some(ref a) = artifacts.thermomechanical_fem {
        insert_entry(&mut manifest, NODE_THERMOMECHANICAL_FEM, a);
    }
    if let Some(ref a) = artifacts.modal_fem {
        insert_entry(&mut manifest, NODE_MODAL_FEM, a);
    }
    if let Some(ref a) = artifacts.buckling_fem {
        insert_entry(&mut manifest, NODE_BUCKLING_FEM, a);
    }
    if let Some(ref a) = artifacts.elastoplastic_fem {
        insert_entry(&mut manifest, NODE_ELASTOPLASTIC_FEM, a);
    }
    if let Some(ref a) = artifacts.contact_fem {
        insert_entry(&mut manifest, NODE_CONTACT_FEM, a);
    }
    if let Some(ref a) = artifacts.nbody_contact_fem {
        let key = if artifacts.contact_fem.is_some() {
            "analysis.contact_fem.nbody_conflict"
        } else {
            NODE_CONTACT_FEM
        };
        insert_entry(&mut manifest, key, a);
    }
    if let Some(ref a) = artifacts.nlgeom_fem {
        insert_entry(&mut manifest, NODE_NLGEOM_FEM, a);
    }
    if let Some(ref a) = artifacts.exploratory_multiphysics_fem {
        insert_entry(&mut manifest, NODE_EXPLORATORY_MULTIPHYSICS_FEM, a);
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
            scenario_sha256: scenario.scenario_digest_sha256(),
            fem_brep_solid_sha256: String::new(),
            fem_geometry_sha256: String::new(),
            fem_material_sha256: String::new(),
            fem_tnp_registry_sha256: String::new(),
            expected_fem_config: None,
            expected_fem_bc_sha256: String::new(),
            expected_fem_bc_from_scenario: false,
            expected_thermal_fem_config: None,
            expected_thermal_fem_config_sha256: String::new(),
            expected_thermomechanical_fem_config: None,
            expected_thermomechanical_fem_config_sha256: String::new(),
            expected_modal_fem_config: None,
            expected_modal_fem_config_sha256: String::new(),
            expected_buckling_fem_config: None,
            expected_buckling_fem_config_sha256: String::new(),
            expected_elastoplastic_fem_config: None,
            expected_elastoplastic_fem_config_sha256: String::new(),
            expected_contact_fem_config: None,
            expected_contact_fem_config_sha256: String::new(),
            expected_nlgeom_fem_config: None,
            expected_nlgeom_fem_config_sha256: String::new(),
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

    /// Selectively invalidates ONLY scenario-dependent nodes (`NODE_THERMAL`, `NODE_KINEMATICS`,
    /// `NODE_CLAMPING_LOADS`, `NODE_REQUIREMENTS`, `NODE_CLAMPING`, `NODE_WALL_THICKNESS`,
    /// `NODE_BALANCING`, `NODE_ROTORDYNAMICS`, `NODE_MONTE_CARLO` / `NODE_TOLERANCE_MONTE_CARLO`,
    /// `NODE_RELEASE_GATE`) while **PRESERVING `NODE_STRUCTURAL_FEM` `Valid`** whenever the
    /// geometry, B-Rep solid, material, and FEM load case did not change.
    pub fn invalidate_scenario_dependent_nodes(&mut self, reason: &str) -> Vec<String> {
        let scenario_roots = [
            NODE_THERMAL,
            NODE_KINEMATICS,
            NODE_CLAMPING_LOADS,
            NODE_REQUIREMENTS,
        ];
        let mut invalidated = self.invalidate_nodes(&scenario_roots);
        let explicit_targets = [
            NODE_CLAMPING,
            NODE_WALL_THICKNESS,
            NODE_BALANCING,
            NODE_ROTORDYNAMICS,
            NODE_MONTE_CARLO,
            NODE_RELEASE_GATE,
        ];
        let mut extra_changed = false;
        for nid in explicit_targets {
            if let Some(node) = self.nodes.get_mut(nid) {
                if node.status != EvidenceStatus::Stale {
                    node.status = EvidenceStatus::Stale;
                    extra_changed = true;
                }
                if !invalidated.iter().any(|x| x == nid) {
                    invalidated.push(nid.to_string());
                }
            }
        }
        let reason_trimmed = reason.trim();
        if !reason_trimmed.is_empty() {
            let msg = format!("Szenario-Invalidierung: {reason_trimmed}");
            if !self.limiting_factors.iter().any(|l| l == &msg) {
                self.limiting_factors.push(msg);
                extra_changed = true;
            }
            if let Some(gate) = self.nodes.get_mut(NODE_RELEASE_GATE) {
                gate.summary_de = format!("STALE (Szenario geaendert: {reason_trimmed})");
                extra_changed = true;
            }
        }
        if !invalidated.is_empty() || extra_changed {
            self.release_allowed = false;
            self.overall_verdict = VerificationVerdict::NotVerified;
            self.recompute_certificate();
        }
        invalidated.sort();
        invalidated.dedup();
        invalidated
    }

    /// Deterministically checks whether this graph is cryptographically intact, free of stale
    /// core nodes, and current for the exact `(doc, solid, scenario)` triple.
    pub fn is_current_for_scenario(
        &self,
        doc: &PartDocument,
        solid: Option<&hainbuch_kernel::BrepSolid>,
        scenario: &EngineeringScenario,
    ) -> bool {
        if self.part_name != doc.name
            || self.scenario_sha256.is_empty()
            || self.scenario_sha256 != scenario.scenario_digest_sha256()
            || !self.verify_certificate_integrity()
        {
            return false;
        }
        let Some(solid_ref) = solid else {
            return false;
        };
        let Ok(live_brep_sha) = crate::fem::compute_brep_solid_fingerprint_v3(solid_ref) else {
            return false;
        };
        if self.fem_brep_solid_sha256.is_empty() || self.fem_brep_solid_sha256 != live_brep_sha {
            return false;
        }
        if !doc.has_verified_material()
            || !doc
                .audit_linked_cad_sources(None)
                .effective_material_verified
        {
            return false;
        }
        let Ok(live_mat_sha) = crate::fem::compute_fem_material_fingerprint_v2(doc.material) else {
            return false;
        };
        if self.fem_material_sha256.is_empty() || self.fem_material_sha256 != live_mat_sha {
            return false;
        }
        let core_ids = [
            NODE_GEOMETRY,
            NODE_MATERIAL,
            NODE_THERMAL,
            NODE_KINEMATICS,
            NODE_CLAMPING_LOADS,
            NODE_REQUIREMENTS,
            NODE_WALL_THICKNESS,
            NODE_BALANCING,
            NODE_ROTORDYNAMICS,
            NODE_CLAMPING,
            NODE_MONTE_CARLO,
            NODE_RELEASE_GATE,
        ];
        core_ids.iter().all(|nid| {
            self.nodes
                .get(*nid)
                .is_some_and(|n| n.status != EvidenceStatus::Stale)
        })
    }

    /// Full build-bound freshness check verifying exact `model_hash`, non-stale geometry,
    /// `scenario_sha256`, certificate integrity, and non-stale core nodes.
    pub fn is_current_for_build(
        &self,
        doc: &PartDocument,
        build: &RebuildOutput,
        scenario: &EngineeringScenario,
    ) -> bool {
        if build.geometry_stale
            || !self.is_current_for_scenario(doc, build.solid.as_ref(), scenario)
        {
            return false;
        }
        matches!(
            try_compute_document_model_hash(doc, build),
            Ok(live_hash) if live_hash == self.model_hash
        )
    }

    /// Explicitly summarizes all unverified evidentiary gaps (missing 3D FEM, unverified OEM
    /// source document, missing physical test-rig calibration) so reports & UIs never imply
    /// silent approval of absent verification stages.
    pub fn unverified_verification_gaps_de(&self) -> Vec<String> {
        let mut gaps = Vec::new();
        if self.nodes.get(NODE_MATERIAL).is_none_or(|n| {
            n.status != EvidenceStatus::Valid || n.verdict != VerificationVerdict::Pass
        }) || self.fem_material_sha256.is_empty()
        {
            gaps.push(
                "Werkstoffzuweisung (input.material_spec): Nicht verifiziert (MaterialAssignmentStatus::UnassignedUnknown — explizite Werkstoffzuweisung erforderlich)."
                    .into(),
            );
        }
        match self.nodes.get(NODE_STRUCTURAL_FEM) {
            None => gaps.push(
                "3D-Struktur-FEM (analysis.structural_fem): Nicht verifiziert (kein modellgebundener FEM-Nachweis angehaengt)."
                    .into(),
            ),
            Some(n) if n.status != EvidenceStatus::Valid || n.verdict != VerificationVerdict::Pass => {
                gaps.push(format!(
                    "3D-Struktur-FEM (analysis.structural_fem): Nicht verifiziert (Status {:?} / Verdict {:?}).",
                    n.status, n.verdict
                ));
            }
            Some(_) => {}
        }
        match self.manufacturer_spec.as_ref() {
            None => gaps.push(
                "Hersteller-Datenblatt (OEM-Quelle): Nicht verifiziert (keine OEM-Spezifikation gebunden)."
                    .into(),
            ),
            Some(spec) if !spec.is_verified_source_document() => gaps.push(format!(
                "Hersteller-Datenblatt (OEM-Quelle): Nicht verifiziert ({}).",
                spec.provenance_label_de()
            )),
            Some(_) => {}
        }
        let clamp_phys = self
            .nodes
            .get(NODE_CLAMPING)
            .is_some_and(|n| n.validation == ValidationLevel::PhysicallyValidated);
        let bal_phys = self
            .nodes
            .get(NODE_BALANCING)
            .is_some_and(|n| n.validation == ValidationLevel::PhysicallyValidated);
        if !clamp_phys || !bal_phys {
            gaps.push(
                "Physische Pruefstandsvalidierung (DIN 6386 / ISO 21940-11): Nicht verifiziert (keine vollstaendigen physischen Messreihen hinterlegt)."
                    .into(),
            );
        }
        gaps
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
        self.scenario_sha256 = scenario.scenario_digest_sha256();
        let roots = compute_root_hashes(doc, build, scenario);
        self.model_hash = roots.geometry.clone();
        self.fem_brep_solid_sha256 = roots.fem_brep_solid_sha256.clone();
        self.fem_geometry_sha256 = roots.fem_geometry_sha256.clone();
        self.fem_material_sha256 = roots.fem_material_sha256.clone();
        self.fem_tnp_registry_sha256 = roots.fem_tnp_registry_sha256.clone();
        let mut fem_bc_fingerprint_error: Option<String> = None;
        if let Some(ref scfg) = scenario.structural_fem_load_case {
            self.expected_fem_config = Some(scfg.clone());
            self.expected_fem_bc_from_scenario = true;
            if scfg.material == doc.material {
                match crate::fem::compute_fem_bc_provenance_fingerprint_v2(
                    scfg,
                    &build.mesh,
                    Some(&build.tnp_registry),
                ) {
                    Ok(h) => self.expected_fem_bc_sha256 = h,
                    Err(err) => {
                        self.expected_fem_bc_sha256.clear();
                        fem_bc_fingerprint_error = Some(err);
                    }
                }
            } else {
                self.expected_fem_bc_sha256.clear();
            }
        } else if self.expected_fem_bc_from_scenario {
            self.expected_fem_config = None;
            self.expected_fem_bc_sha256.clear();
            self.expected_fem_bc_from_scenario = false;
        } else if let Some(ref cfg) = self.expected_fem_config {
            if cfg.material == doc.material {
                match crate::fem::compute_fem_bc_provenance_fingerprint_v2(
                    cfg,
                    &build.mesh,
                    Some(&build.tnp_registry),
                ) {
                    Ok(h) => self.expected_fem_bc_sha256 = h,
                    Err(err) => {
                        self.expected_fem_bc_sha256.clear();
                        fem_bc_fingerprint_error = Some(err);
                    }
                }
            } else {
                self.expected_fem_bc_sha256.clear();
            }
        }
        let mut mp_cfg_fingerprint_errors: Vec<(&'static str, String)> = Vec::new();
        if let Some(ref cfg) = self.expected_thermal_fem_config {
            if cfg.base.material == doc.material {
                match crate::fem::compute_thermal_physics_config_fingerprint_v3(
                    cfg,
                    &build.mesh,
                    &build.mass_props,
                    Some(&build.tnp_registry),
                ) {
                    Ok(h) => self.expected_thermal_fem_config_sha256 = h,
                    Err(err) => {
                        self.expected_thermal_fem_config_sha256.clear();
                        mp_cfg_fingerprint_errors.push((NODE_THERMAL_FEM, err));
                    }
                }
            } else {
                self.expected_thermal_fem_config_sha256.clear();
            }
        }
        if let Some(ref cfg) = self.expected_thermomechanical_fem_config {
            if cfg.base.material == doc.material {
                match crate::fem::compute_thermomechanical_physics_config_fingerprint_v3(
                    cfg,
                    &build.mesh,
                    &build.mass_props,
                    Some(&build.tnp_registry),
                ) {
                    Ok(h) => self.expected_thermomechanical_fem_config_sha256 = h,
                    Err(err) => {
                        self.expected_thermomechanical_fem_config_sha256.clear();
                        mp_cfg_fingerprint_errors.push((NODE_THERMOMECHANICAL_FEM, err));
                    }
                }
            } else {
                self.expected_thermomechanical_fem_config_sha256.clear();
            }
        }
        if let Some(ref cfg) = self.expected_modal_fem_config {
            if cfg.base.material == doc.material {
                match crate::fem::compute_modal_physics_config_fingerprint_v3(
                    cfg,
                    &build.mesh,
                    &build.mass_props,
                    Some(&build.tnp_registry),
                ) {
                    Ok(h) => self.expected_modal_fem_config_sha256 = h,
                    Err(err) => {
                        self.expected_modal_fem_config_sha256.clear();
                        mp_cfg_fingerprint_errors.push((NODE_MODAL_FEM, err));
                    }
                }
            } else {
                self.expected_modal_fem_config_sha256.clear();
            }
        }
        if let Some(ref cfg) = self.expected_buckling_fem_config {
            if cfg.base.material == doc.material {
                match crate::fem::compute_buckling_physics_config_fingerprint_v3(
                    cfg,
                    &build.mesh,
                    &build.mass_props,
                    Some(&build.tnp_registry),
                ) {
                    Ok(h) => self.expected_buckling_fem_config_sha256 = h,
                    Err(err) => {
                        self.expected_buckling_fem_config_sha256.clear();
                        mp_cfg_fingerprint_errors.push((NODE_BUCKLING_FEM, err));
                    }
                }
            } else {
                self.expected_buckling_fem_config_sha256.clear();
            }
        }
        if let Some(ref cfg) = self.expected_elastoplastic_fem_config {
            if cfg.base.material == doc.material {
                match crate::fem::compute_elastoplastic_physics_config_fingerprint_v3(
                    cfg,
                    &build.mesh,
                    &build.mass_props,
                    Some(&build.tnp_registry),
                ) {
                    Ok(h) => self.expected_elastoplastic_fem_config_sha256 = h,
                    Err(err) => {
                        self.expected_elastoplastic_fem_config_sha256.clear();
                        mp_cfg_fingerprint_errors.push((NODE_ELASTOPLASTIC_FEM, err));
                    }
                }
            } else {
                self.expected_elastoplastic_fem_config_sha256.clear();
            }
        }
        if let Some(ref cfg) = self.expected_nlgeom_fem_config {
            if cfg.base.material == doc.material {
                match crate::fem::compute_nlgeom_physics_config_fingerprint_v3(
                    cfg,
                    &build.mesh,
                    &build.mass_props,
                    Some(&build.tnp_registry),
                ) {
                    Ok(h) => self.expected_nlgeom_fem_config_sha256 = h,
                    Err(err) => {
                        self.expected_nlgeom_fem_config_sha256.clear();
                        mp_cfg_fingerprint_errors.push((NODE_NLGEOM_FEM, err));
                    }
                }
            } else {
                self.expected_nlgeom_fem_config_sha256.clear();
            }
        }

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
                prev.input_hash != **hash || prev.status != EvidenceStatus::Valid
            });
            if changed {
                changed_roots.push((*id).to_string());
            }
        }
        let changed_refs: Vec<&str> = changed_roots.iter().map(String::as_str).collect();
        let invalidated_ids = self.invalidate_nodes(&changed_refs);

        // Update root input nodes to Valid with fresh hashes (unless geometry is stale due to
        // blocked cyclic/invalid parameter bindings, material is unassigned/unknown, or
        // geometry/material fingerprinting failed closed).
        for (id, hash, desc) in &root_specs {
            let mut rec = make_root_node(id, hash, &roots.geometry, desc);
            if *id == NODE_GEOMETRY {
                if let Some(ref fp_err) = roots.geometry_fingerprint_error {
                    rec.status = EvidenceStatus::SolverError;
                    rec.verdict = VerificationVerdict::SolverError;
                    rec.solver_verdict = VerificationVerdict::SolverError;
                    rec.summary_de =
                        format!("Geometrie-Fingerabdruck fehlgeschlagen (fail-closed): {fp_err}");
                } else if build.geometry_stale {
                    rec.status = EvidenceStatus::Stale;
                    rec.verdict = VerificationVerdict::NotVerified;
                    rec.solver_verdict = VerificationVerdict::NotVerified;
                    rec.summary_de = format!(
                        "Geometrie veraltet: {} Feature(s) wegen DAG-Zyklus oder ungültiger Parameterbindung blockiert ({:?}).",
                        build.blocked_feature_ids.len(),
                        build.blocked_feature_ids
                    );
                }
            } else if *id == NODE_MATERIAL {
                if let Some(ref mat_err) = roots.material_fingerprint_error {
                    rec.status = EvidenceStatus::SolverError;
                    rec.verdict = VerificationVerdict::SolverError;
                    rec.solver_verdict = VerificationVerdict::SolverError;
                    rec.key_metrics.insert("material_verified".into(), 0.0);
                    rec.summary_de =
                        format!("Werkstoff-Fingerabdruck fehlgeschlagen (fail-closed): {mat_err}");
                } else if !roots.material_verified {
                    rec.status = EvidenceStatus::NotVerified;
                    rec.verdict = VerificationVerdict::NotVerified;
                    rec.solver_verdict = VerificationVerdict::NotVerified;
                    rec.key_metrics.insert("material_verified".into(), 0.0);
                    rec.summary_de = match roots.material_drift_reason {
                        Some(ref reason) => format!(
                            "MATERIAL_UNASSIGNED_UNKNOWN (LINKED_CAD_SOURCE_DRIFT): Verknuepfte externe CAD-Werkstoffprovenienz ungueltig/veraltet — {reason}"
                        ),
                        None => "MATERIAL_UNASSIGNED_UNKNOWN: Werkstoff nicht zugewiesen/verifiziert (MaterialAssignmentStatus::UnassignedUnknown) — explizite Werkstoffzuweisung erforderlich; kein stillschweigender Stahl-Fallback.".into(),
                    };
                } else {
                    rec.key_metrics.insert("material_verified".into(), 1.0);
                }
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
                    .is_some_and(|n| n.status == EvidenceStatus::Valid)
            });
        // Explicitly mark any attached NODE_STRUCTURAL_FEM Stale if its stored v3 binding hashes
        // no longer match the refreshed document revision, B-Rep solid, mesh geometry, material,
        // TNP registry, authoritative expected BC load case, or discrete volume-mesh/DOF proofs.
        let fem_binding_stale = self.artifacts.structural_fem.as_ref().is_some_and(|art| {
            let Some(ref cert) = art.result.integrity else {
                return true;
            };
            let discrete_missing = art.result.status == crate::fem::FemStatus::Valid
                && (cert.volume_mesh_sha256.is_none() || cert.discrete_bc_sha256.is_none());
            build.geometry_stale
                || cert.schema_version < crate::fem::FEM_INTEGRITY_SCHEMA_VERSION
                || cert.model_revision_sha256.as_deref() != Some(self.model_hash.as_str())
                || cert.brep_solid_sha256 != self.fem_brep_solid_sha256
                || cert.input_geometry_sha256 != self.fem_geometry_sha256
                || cert.material_sha256 != self.fem_material_sha256
                || cert.tnp_registry_sha256 != self.fem_tnp_registry_sha256
                || cert.bc_provenance_sha256 != self.expected_fem_bc_sha256
                || discrete_missing
                || self.fem_brep_solid_sha256.is_empty()
                || self.fem_geometry_sha256.is_empty()
                || self.fem_material_sha256.is_empty()
                || self.fem_tnp_registry_sha256.is_empty()
                || self.expected_fem_bc_sha256.is_empty()
                || self.expected_fem_config.is_none()
        });
        if fem_binding_stale {
            if let Some(fem_node) = self.nodes.get_mut(NODE_STRUCTURAL_FEM) {
                fem_node.status = EvidenceStatus::Stale;
            }
        }

        let mp_cert_stale = |cert_opt: Option<&crate::fem::MultiPhysicsIntegrityCertificate>,
                             expected_kind: crate::fem::MultiPhysicsSolverKind,
                             expected_cfg_present: bool,
                             expected_cfg_sha: &str|
         -> bool {
            let Some(cert) = cert_opt else {
                return true;
            };
            build.geometry_stale
                || cert.schema_version < crate::fem::MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION
                || cert.solver_kind != expected_kind
                || !cert.release_binding_supported
                || cert.model_hash.as_deref() != Some(self.model_hash.as_str())
                || cert.brep_solid_sha256 != self.fem_brep_solid_sha256
                || cert.geometry_mesh_sha256 != self.fem_geometry_sha256
                || cert.material_fingerprint_sha256 != self.fem_material_sha256
                || cert.tnp_registry_sha256 != self.fem_tnp_registry_sha256
                || cert.physics_config_sha256 != expected_cfg_sha
                || cert.discrete_volume_mesh_sha256.is_none()
                || cert.discrete_bc_sha256.is_none()
                || self.fem_brep_solid_sha256.is_empty()
                || self.fem_geometry_sha256.is_empty()
                || self.fem_material_sha256.is_empty()
                || self.fem_tnp_registry_sha256.is_empty()
                || expected_cfg_sha.is_empty()
                || !expected_cfg_present
        };
        if self.artifacts.thermal_fem.as_ref().is_some_and(|a| {
            mp_cert_stale(
                a.result.integrity.as_ref(),
                crate::fem::MultiPhysicsSolverKind::Thermal,
                self.expected_thermal_fem_config.is_some(),
                &self.expected_thermal_fem_config_sha256,
            )
        }) {
            if let Some(n) = self.nodes.get_mut(NODE_THERMAL_FEM) {
                n.status = EvidenceStatus::Stale;
            }
        }
        if self
            .artifacts
            .thermomechanical_fem
            .as_ref()
            .is_some_and(|a| {
                mp_cert_stale(
                    a.result.integrity.as_ref(),
                    crate::fem::MultiPhysicsSolverKind::ThermoMechanical,
                    self.expected_thermomechanical_fem_config.is_some(),
                    &self.expected_thermomechanical_fem_config_sha256,
                )
            })
        {
            if let Some(n) = self.nodes.get_mut(NODE_THERMOMECHANICAL_FEM) {
                n.status = EvidenceStatus::Stale;
            }
        }
        if self.artifacts.modal_fem.as_ref().is_some_and(|a| {
            mp_cert_stale(
                a.result.integrity.as_ref(),
                crate::fem::MultiPhysicsSolverKind::Modal,
                self.expected_modal_fem_config.is_some(),
                &self.expected_modal_fem_config_sha256,
            )
        }) {
            if let Some(n) = self.nodes.get_mut(NODE_MODAL_FEM) {
                n.status = EvidenceStatus::Stale;
            }
        }
        if self.artifacts.buckling_fem.as_ref().is_some_and(|a| {
            mp_cert_stale(
                a.result.integrity.as_ref(),
                crate::fem::MultiPhysicsSolverKind::Buckling,
                self.expected_buckling_fem_config.is_some(),
                &self.expected_buckling_fem_config_sha256,
            )
        }) {
            if let Some(n) = self.nodes.get_mut(NODE_BUCKLING_FEM) {
                n.status = EvidenceStatus::Stale;
            }
        }
        if self.artifacts.elastoplastic_fem.as_ref().is_some_and(|a| {
            mp_cert_stale(
                a.result.integrity.as_deref(),
                crate::fem::MultiPhysicsSolverKind::Elastoplastic,
                self.expected_elastoplastic_fem_config.is_some(),
                &self.expected_elastoplastic_fem_config_sha256,
            )
        }) {
            if let Some(n) = self.nodes.get_mut(NODE_ELASTOPLASTIC_FEM) {
                n.status = EvidenceStatus::Stale;
            }
        }
        let contact_cert_stale = match (
            self.artifacts.contact_fem.as_ref(),
            self.artifacts.nbody_contact_fem.as_ref(),
        ) {
            (Some(_), Some(_)) => true,
            (Some(a), None) => mp_cert_stale(
                a.result.integrity.as_deref(),
                crate::fem::MultiPhysicsSolverKind::MultibodyContact,
                self.expected_contact_fem_config.is_some(),
                &self.expected_contact_fem_config_sha256,
            ),
            (None, Some(a)) => mp_cert_stale(
                a.result.integrity.as_deref(),
                crate::fem::MultiPhysicsSolverKind::MultibodyContact,
                self.expected_contact_fem_config.is_some(),
                &self.expected_contact_fem_config_sha256,
            ),
            (None, None) => false,
        };
        if contact_cert_stale {
            if let Some(n) = self.nodes.get_mut(NODE_CONTACT_FEM) {
                n.status = EvidenceStatus::Stale;
            }
        }
        if self.artifacts.nlgeom_fem.as_ref().is_some_and(|a| {
            mp_cert_stale(
                a.result.integrity.as_deref(),
                crate::fem::MultiPhysicsSolverKind::Nlgeom,
                self.expected_nlgeom_fem_config.is_some(),
                &self.expected_nlgeom_fem_config_sha256,
            )
        }) {
            if let Some(n) = self.nodes.get_mut(NODE_NLGEOM_FEM) {
                n.status = EvidenceStatus::Stale;
            }
        }

        let mp_specs: [(&str, bool); 7] = [
            (NODE_THERMAL_FEM, self.expected_thermal_fem_config.is_some()),
            (
                NODE_THERMOMECHANICAL_FEM,
                self.expected_thermomechanical_fem_config.is_some(),
            ),
            (NODE_MODAL_FEM, self.expected_modal_fem_config.is_some()),
            (
                NODE_BUCKLING_FEM,
                self.expected_buckling_fem_config.is_some(),
            ),
            (
                NODE_ELASTOPLASTIC_FEM,
                self.expected_elastoplastic_fem_config.is_some(),
            ),
            (NODE_CONTACT_FEM, self.expected_contact_fem_config.is_some()),
            (NODE_NLGEOM_FEM, self.expected_nlgeom_fem_config.is_some()),
        ];
        let mp_blocks_gate = !mp_cfg_fingerprint_errors.is_empty()
            || self.nodes.contains_key(NODE_EXPLORATORY_MULTIPHYSICS_FEM)
            || self.artifacts.exploratory_multiphysics_fem.is_some()
            || mp_specs.iter().any(|&(nid, expected)| {
                (expected && !self.nodes.contains_key(nid))
                    || self.nodes.get(nid).is_some_and(|n| {
                        n.status != EvidenceStatus::Valid || n.verdict != VerificationVerdict::Pass
                    })
            });

        let fem_expected_missing =
            self.expected_fem_config.is_some() && !self.nodes.contains_key(NODE_STRUCTURAL_FEM);
        let fem_blocks_gate = fem_expected_missing
            || fem_bc_fingerprint_error.is_some()
            || mp_blocks_gate
            || self.nodes.get(NODE_STRUCTURAL_FEM).is_some_and(|n| {
                n.status != EvidenceStatus::Valid || n.verdict != VerificationVerdict::Pass
            });
        let any_analysis_recomputed = !recomputed_ids.is_empty();
        let gate_reusable = !any_analysis_recomputed
            && !fem_blocks_gate
            && all_roots_fresh
            && can_reuse(self, NODE_RELEASE_GATE, &gate_input, &gate_solver);
        if gate_reusable {
            reused_ids.push(NODE_RELEASE_GATE.to_string());
        } else {
            recomputed_ids.push(NODE_RELEASE_GATE.to_string());
            let mut limiting = Vec::new();
            let mut verdicts = Vec::new();
            let mut min_validation = ValidationLevel::PhysicallyValidated;
            if let Some(ref fp_err) = roots.geometry_fingerprint_error {
                verdicts.push(VerificationVerdict::SolverError);
                limiting.push(format!(
                    "{NODE_GEOMETRY}: Geometrie-Fingerabdruck fehlgeschlagen (fail-closed): {fp_err}"
                ));
            } else if build.geometry_stale {
                verdicts.push(VerificationVerdict::NotVerified);
                limiting.push(format!(
                    "{NODE_GEOMETRY}: Parametrische Geometrie veraltet ({} blockierte(s) Feature(s) wegen Zyklus oder ungültiger Parameterbindung)",
                    build.blocked_feature_ids.len()
                ));
            }
            if let Some(ref mat_err) = roots.material_fingerprint_error {
                verdicts.push(VerificationVerdict::SolverError);
                limiting.push(format!(
                    "{NODE_MATERIAL}: Werkstoff-Fingerabdruck fehlgeschlagen (fail-closed): {mat_err}"
                ));
            } else if !roots.material_verified {
                verdicts.push(VerificationVerdict::NotVerified);
                limiting.push(match roots.material_drift_reason {
                    Some(ref reason) => format!(
                        "{NODE_MATERIAL}: MATERIAL_UNASSIGNED_UNKNOWN (LINKED_CAD_SOURCE_DRIFT) — {reason}"
                    ),
                    None => format!(
                        "{NODE_MATERIAL}: MATERIAL_UNASSIGNED_UNKNOWN — Werkstoff nicht verifiziert (MaterialAssignmentStatus::UnassignedUnknown); explizite Werkstoffzuweisung erforderlich."
                    ),
                });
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
            if let Some(ref clamp_art) = self.artifacts.clamping {
                let rep = &clamp_art.result;
                if !rep.worst_case_passed
                    || !rep.worst_case_grip_passed
                    || !rep.worst_case_crush_passed
                    || !rep.worst_case_force_limit_passed
                    || rep.rss_pass_but_worst_case_fail
                {
                    verdicts.push(VerificationVerdict::Fail);
                    let msg = format!(
                        "{NODE_CLAMPING}: CLAMPING_WORST_CASE_FAILED (S_grip_wc={:.2}, S_grip_rss={:.2}, S_crush_wc={:.2})",
                        rep.worst_case_grip_safety_factor,
                        rep.gum_rss_grip_safety_factor,
                        rep.worst_case_crush_safety_factor
                    );
                    if !limiting.iter().any(|l| l.starts_with(NODE_CLAMPING)) {
                        limiting.push(msg);
                    }
                }
            }
            if let Some(ref fem_art) = self.artifacts.structural_fem {
                if compute::structural_fem_physical_validity_hard_failed(&fem_art.result) {
                    verdicts.push(VerificationVerdict::Fail);
                    let msg = format!(
                        "{NODE_STRUCTURAL_FEM}: FEM_PHYSICAL_VALIDITY_FAILED ({:?}, overall={:?})",
                        fem_art.result.physical_validity.verdict, fem_art.result.overall_verdict
                    );
                    if !limiting.iter().any(|l| l.starts_with(NODE_STRUCTURAL_FEM)) {
                        limiting.push(msg);
                    }
                } else if compute::structural_fem_physical_validity_non_voxel_unverified(
                    &fem_art.result,
                ) {
                    verdicts.push(VerificationVerdict::NotVerified);
                    let msg = format!(
                        "{NODE_STRUCTURAL_FEM}: FEM_PHYSICAL_VALIDITY_NOT_VERIFIED ({:?})",
                        fem_art.result.physical_validity.verdict
                    );
                    if !limiting.iter().any(|l| l.starts_with(NODE_STRUCTURAL_FEM)) {
                        limiting.push(msg);
                    }
                }
            }
            if let Some(ref bc_err) = fem_bc_fingerprint_error {
                verdicts.push(VerificationVerdict::SolverError);
                limiting.push(format!(
                    "{NODE_STRUCTURAL_FEM}: FEM-Lastfall-Fingerabdruck fehlgeschlagen (fail-closed): {bc_err}"
                ));
            }
            if let Some(fem_node) = self.nodes.get(NODE_STRUCTURAL_FEM) {
                if fem_node.validation < min_validation {
                    min_validation = fem_node.validation;
                }
                if fem_node.status == EvidenceStatus::Stale {
                    verdicts.push(VerificationVerdict::NotVerified);
                    limiting.push(format!(
                        "{NODE_STRUCTURAL_FEM}: FEM-Evidenz veraltet (Stale nach Geometrie-, Werkstoff- oder Lastfallaenderung)"
                    ));
                } else {
                    verdicts.push(fem_node.verdict);
                    if fem_node.verdict != VerificationVerdict::Pass
                        || fem_node.status != EvidenceStatus::Valid
                    {
                        limiting.push(format!("{NODE_STRUCTURAL_FEM}: {}", fem_node.summary_de));
                    }
                }
            } else if self.expected_fem_config.is_some() {
                min_validation = ValidationLevel::AnalyticalEstimate;
                verdicts.push(VerificationVerdict::NotVerified);
                limiting.push(format!(
                    "{NODE_STRUCTURAL_FEM}: Erwarteter FEM-Lastfall im EngineeringScenario konfiguriert, aber noch kein gueltiger FEM-Nachweis angehaengt."
                ));
            }
            for (nid, cfg_err) in &mp_cfg_fingerprint_errors {
                verdicts.push(VerificationVerdict::SolverError);
                limiting.push(format!(
                    "{nid}: MultiPhysics-Konfigurations-Fingerabdruck fehlgeschlagen (fail-closed): {cfg_err}"
                ));
            }
            for &(nid, expected) in &mp_specs {
                if let Some(mp_node) = self.nodes.get(nid) {
                    if mp_node.validation < min_validation {
                        min_validation = mp_node.validation;
                    }
                    if mp_node.status == EvidenceStatus::Stale {
                        verdicts.push(VerificationVerdict::NotVerified);
                        limiting.push(format!(
                            "{nid}: MultiPhysics-FEM-Evidenz veraltet (Stale nach Geometrie-, Werkstoff- oder Konfigurationsaenderung)"
                        ));
                    } else {
                        verdicts.push(mp_node.verdict);
                        if mp_node.verdict != VerificationVerdict::Pass
                            || mp_node.status != EvidenceStatus::Valid
                        {
                            limiting.push(format!("{nid}: {}", mp_node.summary_de));
                        }
                    }
                } else if expected {
                    min_validation = ValidationLevel::AnalyticalEstimate;
                    verdicts.push(VerificationVerdict::NotVerified);
                    limiting.push(format!(
                        "{nid}: Erwartete MultiPhysics-FEM-Konfiguration gesetzt, aber noch kein gueltiger Nachweis angehaengt."
                    ));
                }
            }
            if self.nodes.contains_key(NODE_EXPLORATORY_MULTIPHYSICS_FEM)
                || self.artifacts.exploratory_multiphysics_fem.is_some()
            {
                verdicts.push(VerificationVerdict::NotVerified);
                limiting.push(format!(
                    "{NODE_EXPLORATORY_MULTIPHYSICS_FEM}: {}: Explorativer MultiPhysics-Solver ist nicht freigabefaehig.",
                    crate::fem::MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE
                ));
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
                && !fem_blocks_gate
                && all_roots_fresh
                && analysis_ids.iter().all(|aid| {
                    self.nodes
                        .get(*aid)
                        .is_some_and(|n| n.status == EvidenceStatus::Valid)
                });
            let mut limitations = vec![
                "Software-Evidenz (IndependentlyBenchmarked / AnalyticalEstimate) ersetzt keine physische Spannkraftmessung (DIN 6386), Wuchtmaschinen-Pruefung (ISO 21940-11) oder Herstellerfreigabe.".into(),
                "4-DOF-Kreiselmodell bildet starren Rotor auf isotroper Lagersteifigkeit ab; flexible Rotor-FEM und anisotrope Spindellager bleiben zusaetzliche Pruefstufen.".into(),
            ];
            limitations.extend(self.unverified_verification_gaps_de());
            let fem_tag = if self.nodes.get(NODE_STRUCTURAL_FEM).is_some_and(|n| {
                n.status == EvidenceStatus::Valid && n.verdict == VerificationVerdict::Pass
            }) {
                "FEM: verifiziert"
            } else {
                "FEM: nicht verifiziert"
            };
            let oem_tag = if self
                .manufacturer_spec
                .as_ref()
                .is_some_and(ManufacturerSpecBinding::is_verified_source_document)
            {
                "OEM-Quelle: verifiziert"
            } else {
                "OEM-Quelle: nicht verifiziert"
            };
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
                        "PASS: Alle 5 Basis-Evidenzknoten gueltig (n={:.0} rpm, dT={:+.1} K; {fem_tag}, {oem_tag}); Policy- & physische Endabnahme vorbehalten.",
                        scenario.operating_rpm.0, scenario.delta_temp_k.0
                    )
                } else {
                    format!(
                        "{:?}: {} Begrenzung(en) blockieren die digitale Freigabe ({fem_tag}, {oem_tag}).",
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
            scenario_sha256: &'a str,
            fem_brep_solid_sha256: &'a str,
            fem_geometry_sha256: &'a str,
            fem_material_sha256: &'a str,
            fem_tnp_registry_sha256: &'a str,
            expected_fem_config: &'a Option<crate::fem::FemConfig>,
            expected_fem_bc_sha256: &'a str,
            expected_fem_bc_from_scenario: bool,
            expected_thermal_fem_config: &'a Option<crate::fem::ThermalFemConfig>,
            expected_thermal_fem_config_sha256: &'a str,
            expected_thermomechanical_fem_config: &'a Option<crate::fem::ThermoMechanicalFemConfig>,
            expected_thermomechanical_fem_config_sha256: &'a str,
            expected_modal_fem_config: &'a Option<crate::fem::ModalFemConfig>,
            expected_modal_fem_config_sha256: &'a str,
            expected_buckling_fem_config: &'a Option<crate::fem::BucklingFemConfig>,
            expected_buckling_fem_config_sha256: &'a str,
            expected_elastoplastic_fem_config: &'a Option<crate::fem::ElastoplasticFemConfig>,
            expected_elastoplastic_fem_config_sha256: &'a str,
            expected_contact_fem_config: &'a Option<crate::fem::MultiBodyContactFemConfig>,
            expected_contact_fem_config_sha256: &'a str,
            expected_nlgeom_fem_config: &'a Option<crate::fem::NlgeomFemConfig>,
            expected_nlgeom_fem_config_sha256: &'a str,
            structural_fem_ledger_sha256: &'a ContentHash,
            nodes: Vec<CanonicalNodePayload<'a>>,
        }

        let live_manifest = compute_live_artifact_manifest(&self.artifacts);
        let structural_fem_ledger_sha256 =
            ContentHash::from_json(&self.artifacts.structural_fem_ledger);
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
            scenario_sha256: &self.scenario_sha256,
            fem_brep_solid_sha256: &self.fem_brep_solid_sha256,
            fem_geometry_sha256: &self.fem_geometry_sha256,
            fem_material_sha256: &self.fem_material_sha256,
            fem_tnp_registry_sha256: &self.fem_tnp_registry_sha256,
            expected_fem_config: &self.expected_fem_config,
            expected_fem_bc_sha256: &self.expected_fem_bc_sha256,
            expected_fem_bc_from_scenario: self.expected_fem_bc_from_scenario,
            expected_thermal_fem_config: &self.expected_thermal_fem_config,
            expected_thermal_fem_config_sha256: &self.expected_thermal_fem_config_sha256,
            expected_thermomechanical_fem_config: &self.expected_thermomechanical_fem_config,
            expected_thermomechanical_fem_config_sha256: &self
                .expected_thermomechanical_fem_config_sha256,
            expected_modal_fem_config: &self.expected_modal_fem_config,
            expected_modal_fem_config_sha256: &self.expected_modal_fem_config_sha256,
            expected_buckling_fem_config: &self.expected_buckling_fem_config,
            expected_buckling_fem_config_sha256: &self.expected_buckling_fem_config_sha256,
            expected_elastoplastic_fem_config: &self.expected_elastoplastic_fem_config,
            expected_elastoplastic_fem_config_sha256: &self
                .expected_elastoplastic_fem_config_sha256,
            expected_contact_fem_config: &self.expected_contact_fem_config,
            expected_contact_fem_config_sha256: &self.expected_contact_fem_config_sha256,
            expected_nlgeom_fem_config: &self.expected_nlgeom_fem_config,
            expected_nlgeom_fem_config_sha256: &self.expected_nlgeom_fem_config_sha256,
            structural_fem_ledger_sha256: &structural_fem_ledger_sha256,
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
                        ("kHz", "Hz") => Some(1_000.0),
                        ("Hz", "kHz") => Some(1e-3),
                        ("degC", "K") | ("C", "K") | ("K", "degC") | ("K", "C") => Some(1.0),
                        ("GPa", "MPa") => Some(1_000.0),
                        ("kPa", "MPa") => Some(1e-3),
                        ("Pa", "MPa") => Some(1e-6),
                        ("N/mm2", "MPa") | ("N/mm²", "MPa") => Some(1.0),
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

        // Recompute release gate aggregate state from ALL root input nodes + all analysis nodes
        // (including NODE_STRUCTURAL_FEM whenever attached or expected by scenario/load case).
        let root_ids = [
            NODE_GEOMETRY,
            NODE_MATERIAL,
            NODE_THERMAL,
            NODE_KINEMATICS,
            NODE_CLAMPING_LOADS,
            NODE_REQUIREMENTS,
        ];
        let mut analysis_ids: Vec<&str> = vec![
            NODE_WALL_THICKNESS,
            NODE_BALANCING,
            NODE_ROTORDYNAMICS,
            NODE_CLAMPING,
            NODE_MONTE_CARLO,
        ];
        if self.nodes.contains_key(NODE_STRUCTURAL_FEM)
            || self.artifacts.structural_fem.is_some()
            || self.expected_fem_config.is_some()
        {
            analysis_ids.push(NODE_STRUCTURAL_FEM);
        }
        if self.nodes.contains_key(NODE_THERMAL_FEM)
            || self.artifacts.thermal_fem.is_some()
            || self.expected_thermal_fem_config.is_some()
        {
            analysis_ids.push(NODE_THERMAL_FEM);
        }
        if self.nodes.contains_key(NODE_THERMOMECHANICAL_FEM)
            || self.artifacts.thermomechanical_fem.is_some()
            || self.expected_thermomechanical_fem_config.is_some()
        {
            analysis_ids.push(NODE_THERMOMECHANICAL_FEM);
        }
        if self.nodes.contains_key(NODE_MODAL_FEM)
            || self.artifacts.modal_fem.is_some()
            || self.expected_modal_fem_config.is_some()
        {
            analysis_ids.push(NODE_MODAL_FEM);
        }
        if self.nodes.contains_key(NODE_BUCKLING_FEM)
            || self.artifacts.buckling_fem.is_some()
            || self.expected_buckling_fem_config.is_some()
        {
            analysis_ids.push(NODE_BUCKLING_FEM);
        }
        if self.nodes.contains_key(NODE_ELASTOPLASTIC_FEM)
            || self.artifacts.elastoplastic_fem.is_some()
            || self.expected_elastoplastic_fem_config.is_some()
        {
            analysis_ids.push(NODE_ELASTOPLASTIC_FEM);
        }
        if self.nodes.contains_key(NODE_CONTACT_FEM)
            || self.artifacts.contact_fem.is_some()
            || self.artifacts.nbody_contact_fem.is_some()
            || self.expected_contact_fem_config.is_some()
        {
            analysis_ids.push(NODE_CONTACT_FEM);
        }
        if self.nodes.contains_key(NODE_NLGEOM_FEM)
            || self.artifacts.nlgeom_fem.is_some()
            || self.expected_nlgeom_fem_config.is_some()
        {
            analysis_ids.push(NODE_NLGEOM_FEM);
        }
        let mut limiting = Vec::new();
        let mut verdicts = Vec::new();
        let mut min_validation = ValidationLevel::PhysicallyValidated;
        let mut all_roots_fresh = true;
        for rid in &root_ids {
            if let Some(rn) = self.nodes.get(*rid) {
                if rn.status == EvidenceStatus::SolverError
                    || rn.solver_verdict == VerificationVerdict::SolverError
                {
                    all_roots_fresh = false;
                    verdicts.push(VerificationVerdict::SolverError);
                    limiting.push(format!("{}: {}", rn.id.0, rn.summary_de));
                } else if rn.status == EvidenceStatus::Stale
                    || rn.status == EvidenceStatus::NotVerified
                {
                    all_roots_fresh = false;
                    verdicts.push(VerificationVerdict::NotVerified);
                    limiting.push(format!("{}: {}", rn.id.0, rn.summary_de));
                } else if rn.status == EvidenceStatus::Failed {
                    all_roots_fresh = false;
                    verdicts.push(VerificationVerdict::Fail);
                    limiting.push(format!("{}: {}", rn.id.0, rn.summary_de));
                }
            } else {
                all_roots_fresh = false;
                verdicts.push(VerificationVerdict::NotVerified);
                limiting.push(format!("{rid}: fehlender Eingabeknoten"));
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
                min_validation = ValidationLevel::AnalyticalEstimate;
                verdicts.push(VerificationVerdict::NotVerified);
                limiting.push(format!("{aid}: fehlender Evidenzknoten"));
            }
        }
        if let Some(ref clamp_art) = self.artifacts.clamping {
            let rep = &clamp_art.result;
            if !rep.worst_case_passed
                || !rep.worst_case_grip_passed
                || !rep.worst_case_crush_passed
                || !rep.worst_case_force_limit_passed
                || rep.rss_pass_but_worst_case_fail
            {
                verdicts.push(VerificationVerdict::Fail);
                let msg = format!(
                    "{NODE_CLAMPING}: CLAMPING_WORST_CASE_FAILED (S_grip_wc={:.2}, S_grip_rss={:.2}, S_crush_wc={:.2})",
                    rep.worst_case_grip_safety_factor,
                    rep.gum_rss_grip_safety_factor,
                    rep.worst_case_crush_safety_factor
                );
                if !limiting.iter().any(|l| l.starts_with(NODE_CLAMPING)) {
                    limiting.push(msg);
                }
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

    /// Sets or updates the authoritative expected structural FEM load case & boundary conditions
    /// on this Evidence Graph, sealing `expected_fem_config` and `expected_fem_bc_sha256` into
    /// the cryptographic graph certificate.
    ///
    /// If a structural FEM result is already attached whose `bc_provenance_sha256` no longer matches
    /// the updated load case, `NODE_STRUCTURAL_FEM` is immediately marked [`EvidenceStatus::Stale`]
    /// and `release_allowed` is set to `false` until a freshly solved matching FEM result is attached.
    pub fn set_expected_fem_load_case(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        config: &crate::fem::FemConfig,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        if self.model_hash.as_str() != live_binding.model_hash()
            || self.fem_brep_solid_sha256 != live_binding.brep_solid_sha256()
            || self.fem_geometry_sha256 != live_binding.geometry_sha256()
            || self.fem_material_sha256 != live_binding.material_sha256()
            || self.fem_tnp_registry_sha256 != live_binding.tnp_registry_sha256()
            || self
                .nodes
                .get(NODE_GEOMETRY)
                .is_some_and(|n| n.status == EvidenceStatus::Stale)
        {
            return Err(
                "Evidence Graph ist nicht synchron mit dem uebergebenen (PartDocument, RebuildOutput) — zuerst refresh_incremental() ausfuehren."
                    .into(),
            );
        }
        if config.material != doc.material {
            return Err(format!(
                "Erwartete FemConfig-Werkstoffspezifikation ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                config.material, doc.material
            ));
        }
        let new_bc_sha256 = crate::fem::compute_fem_bc_provenance_fingerprint_v2(
            config,
            &build.mesh,
            Some(&build.tnp_registry),
        )?;
        self.expected_fem_config = Some(config.clone());
        self.expected_fem_bc_sha256 = new_bc_sha256;
        self.expected_fem_bc_from_scenario = false;

        let fem_mismatch_or_missing = match self.artifacts.structural_fem.as_ref() {
            Some(art) => art
                .result
                .integrity
                .as_ref()
                .is_none_or(|c| c.bc_provenance_sha256 != self.expected_fem_bc_sha256),
            None => true,
        };
        if fem_mismatch_or_missing {
            if let Some(fem_node) = self.nodes.get_mut(NODE_STRUCTURAL_FEM) {
                fem_node.status = EvidenceStatus::Stale;
            }
            self.release_allowed = false;
            self.overall_verdict = VerificationVerdict::NotVerified;
            let msg = format!(
                "{NODE_STRUCTURAL_FEM}: Erwarteter FEM-Lastfall geaendert — bestehender FEM-Nachweis ist veraltet (Stale) oder fehlt."
            );
            if !self.limiting_factors.contains(&msg) {
                self.limiting_factors.push(msg);
            }
            if let Some(gate) = self.nodes.get_mut(NODE_RELEASE_GATE) {
                gate.verdict = VerificationVerdict::NotVerified;
                gate.solver_verdict = VerificationVerdict::NotVerified;
                gate.status = EvidenceStatus::NotVerified;
                gate.key_metrics.insert(
                    "limiting_factor_count".into(),
                    self.limiting_factors.len() as f64,
                );
            }
        }
        self.recompute_certificate();
        Ok(())
    }

    /// Attaches an integrity-sealed, pre-solve model-bound [`crate::fem::FemResult`] (Schema v3
    /// `FemIntegrityCertificate`) into this Evidence Graph as [`NODE_STRUCTURAL_FEM`], updating
    /// `NODE_RELEASE_GATE` and the cryptographic SHA-256 certificate.
    ///
    /// Requires a mandatory non-Optional `expected_config: &FemConfig` (cannot be bypassed with
    /// `None`) and binds it as authoritative expected BC evidence enforced at BOTH attach AND release.
    ///
    /// Fails closed (`Err`) without mutating the graph if:
    /// - `(doc, build)` is stale (`geometry_stale`), missing a solid, or out of sync with this graph,
    /// - `fem_res` fails v3 cryptographic integrity, has a legacy v0/v1/v2 certificate, lacks
    ///   `volume_mesh_sha256`/`discrete_bc_sha256` on `Valid`, or contains NaN/corrupted fields,
    /// - `fem_res` was not pre-solve bound to `(doc, build)` (unbound exploratory solve, foreign
    ///   B-Rep solid/model, stale revision, changed mesh/topology, changed material, or changed TNP),
    /// - `expected_config` disagrees with `doc.material`, with an already-configured authoritative
    ///   load case (`EngineeringScenario.structural_fem_load_case` / `set_expected_fem_load_case`),
    ///   or with `fem_res`'s `bc_provenance_sha256`,
    /// - `fem_res.status == FemStatus::Valid` but Pillar 2 6-DOF static equilibrium verification fails.
    pub fn attach_fem_evidence(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        fem_res: &crate::fem::FemResult,
        expected_config: &crate::fem::FemConfig,
        min_required_sf: f64,
    ) -> Result<(), String> {
        self.attach_fem_evidence_to_ledger(doc, build, fem_res, expected_config, min_required_sf)
            .map(|_| ())
    }

    /// Attaches a verified Schema v3 pre-solve model-bound [`crate::fem::FemResult`] into
    /// [`NODE_STRUCTURAL_FEM`] AND archives it into the bounded LRU [`StructuralFemRevisionLedger`]
    /// keyed by `(model_hash, bc_provenance_sha256)` so solving a new revision (e.g. `20 mm`) never
    /// destroys earlier verified revisions (e.g. `18 mm`).
    pub fn attach_fem_evidence_to_ledger(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        fem_res: &crate::fem::FemResult,
        expected_config: &crate::fem::FemConfig,
        min_required_sf: f64,
    ) -> Result<StructuralFemRevisionKey, String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        if self.model_hash.as_str() != live_binding.model_hash()
            || self.fem_brep_solid_sha256 != live_binding.brep_solid_sha256()
            || self.fem_geometry_sha256 != live_binding.geometry_sha256()
            || self.fem_material_sha256 != live_binding.material_sha256()
            || self.fem_tnp_registry_sha256 != live_binding.tnp_registry_sha256()
            || self
                .nodes
                .get(NODE_GEOMETRY)
                .is_some_and(|n| n.status == EvidenceStatus::Stale)
        {
            return Err(
                "Evidence Graph ist nicht synchron mit dem uebergebenen (PartDocument, RebuildOutput) — zuerst refresh_incremental() ausfuehren."
                    .into(),
            );
        }
        if expected_config.material != doc.material {
            return Err(format!(
                "Erwartete FemConfig-Werkstoffspezifikation ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                expected_config.material, doc.material
            ));
        }
        let expected_bc_sha256 = crate::fem::compute_fem_bc_provenance_fingerprint_v2(
            expected_config,
            &build.mesh,
            Some(&build.tnp_registry),
        )?;
        if self.expected_fem_config.is_some() && self.expected_fem_bc_sha256 != expected_bc_sha256 {
            return Err(
                "Uebergebene FemConfig stimmt nicht mit dem autoritativen erwarteten Lastfall des Evidence Graph / EngineeringScenario ueberein (zuerst EngineeringScenario.structural_fem_load_case oder set_expected_fem_load_case() aktualisieren)."
                    .into(),
            );
        }
        if let Err(errs) = fem_res.verify_model_binding(
            &live_binding,
            expected_config,
            &build.mesh,
            Some(&build.tnp_registry),
        ) {
            return Err(format!(
                "FEM-Modellbindung/Integritaet abgelehnt (fail-closed): {}",
                errs.join(" | ")
            ));
        }

        let brep_volume_mm3 = build.mass_props.volume_mm3;
        let brep_mass_kg = (brep_volume_mm3 * doc.material.density_g_cm3() * 1e-6).max(0.0);
        let (mut rec, mut art) = build_structural_fem_evidence(
            fem_res,
            &live_binding,
            &expected_bc_sha256,
            &self.model_hash,
            min_required_sf,
            brep_mass_kg,
            brep_volume_mm3,
        )?;
        Self::annotate_fem_provenance_trust(
            &mut rec,
            &mut art,
            fem_res.integrity.as_ref().and_then(|c| c.provenance_trust),
        );
        // Preserve append-only physical_validation_history on NODE_STRUCTURAL_FEM across re-attaches
        // so historical physical FAIL records on an unchanged input_hash can never be erased!
        if let Some(prev) = self.nodes.get(NODE_STRUCTURAL_FEM) {
            rec.physical_validation_history = prev.physical_validation_history.clone();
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
        }
        let rev_key = StructuralFemRevisionKey {
            model_hash: self.model_hash.clone(),
            bc_provenance_sha256: expected_bc_sha256.clone(),
        };
        let ledger_entry = StructuralFemLedgerEntry {
            model_hash: self.model_hash.clone(),
            brep_solid_sha256: live_binding.brep_solid_sha256().to_string(),
            geometry_sha256: live_binding.geometry_sha256().to_string(),
            material_sha256: live_binding.material_sha256().to_string(),
            tnp_registry_sha256: live_binding.tnp_registry_sha256().to_string(),
            bc_provenance_sha256: expected_bc_sha256.clone(),
            config: expected_config.clone(),
            min_required_sf,
            brep_mass_kg,
            fem_result: fem_res.clone(),
        };
        self.artifacts
            .structural_fem_ledger
            .upsert_verified(ledger_entry);
        self.expected_fem_config = Some(expected_config.clone());
        self.expected_fem_bc_sha256 = expected_bc_sha256;
        self.nodes.insert(NODE_STRUCTURAL_FEM.to_string(), rec);
        self.artifacts.structural_fem = Some(art);
        self.recompute_aggregate_release_gate();
        Ok(rev_key)
    }

    /// Synchronizes this Evidence Graph (and its bounded [`StructuralFemRevisionLedger`]) against
    /// the live rebuilt `(doc, build)` and declared `expected_cfg` / `scenario` / `policy`:
    ///
    /// - Refreshes root hashes and core engineering nodes incrementally.
    /// - Recomputes the exact live `(model_hash, brep_solid_sha256, material, bc_provenance_sha256)`.
    /// - If the ledger contains an entry matching the exact live `(model_hash, bc_provenance_sha256)`
    ///   AND that entry passes FRESH fail-closed `verify_integrity_detailed()`,
    ///   `verify_model_binding(&live_binding, eff_cfg, &build.mesh, Some(&build.tnp_registry))`,
    ///   and `verify_numerical_invariants()` against the live rebuilt solid -> restores ONLY that
    ///   exact matching revision as active (while keeping all other archived revisions explicitly
    ///   `Stale`!).
    /// - Otherwise (parameter edit, load/BC/material/mesh-config edit without re-solve, missing or
    ///   tampered ledger entry) -> immediately marks [`NODE_STRUCTURAL_FEM`] `EvidenceStatus::Stale`
    ///   with explicit [`FemStaleReason`] diagnostics and forces `release_allowed = false` fail-closed.
    pub fn sync_fem_evidence_for_live_model(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        expected_cfg: Option<&crate::fem::FemConfig>,
        scenario: &EngineeringScenario,
        policy: &ValidationPolicy,
    ) -> FemEvidenceSyncOutcome {
        let prev_expected_cfg = self.expected_fem_config.clone();
        let prev_active_cert_sha = self
            .artifacts
            .structural_fem
            .as_ref()
            .and_then(|a| a.result.integrity.as_ref())
            .map(|c| c.certificate_sha256.clone());
        let prev_active_was_fresh = self
            .nodes
            .get(NODE_STRUCTURAL_FEM)
            .is_some_and(|n| n.status != EvidenceStatus::Stale);

        // When `scenario.structural_fem_load_case` is absent and caller supplied `expected_cfg`,
        // bind that live config as the expected load case BEFORE `refresh_incremental` recomputes
        // `expected_fem_bc_sha256` against `(build.mesh, build.tnp_registry)`.
        let mut scenario_cfg_conflict = false;
        if let Some(ref scfg) = scenario.structural_fem_load_case {
            if let Some(caller_cfg) = expected_cfg {
                let sc_bc = crate::fem::compute_fem_bc_provenance_fingerprint_v2(
                    scfg,
                    &build.mesh,
                    Some(&build.tnp_registry),
                );
                let ca_bc = crate::fem::compute_fem_bc_provenance_fingerprint_v2(
                    caller_cfg,
                    &build.mesh,
                    Some(&build.tnp_registry),
                );
                if sc_bc.is_err() || ca_bc.is_err() || sc_bc != ca_bc {
                    scenario_cfg_conflict = true;
                }
            }
        } else if let Some(cfg) = expected_cfg {
            self.expected_fem_config = Some(cfg.clone());
            self.expected_fem_bc_from_scenario = false;
        }

        let _ = self.refresh_incremental(doc, build, scenario);

        let live_model_hash = self.model_hash.clone();
        let live_brep_solid_sha256 = self.fem_brep_solid_sha256.clone();
        let live_bc_sha256 = self.expected_fem_bc_sha256.clone();
        let eff_cfg_opt = self.expected_fem_config.clone();

        // Fail-closed helper marking NODE_STRUCTURAL_FEM Stale and evaluating release policy.
        let finalize_stale = |graph: &mut Self,
                              reasons: Vec<FemStaleReason>,
                              has_any_fem: bool|
         -> FemEvidenceSyncOutcome {
            if has_any_fem {
                if let Some(fem_node) = graph.nodes.get_mut(NODE_STRUCTURAL_FEM) {
                    fem_node.status = EvidenceStatus::Stale;
                }
                graph.recompute_aggregate_release_gate();
                let reason_text = reasons
                    .iter()
                    .map(FemStaleReason::label_de)
                    .collect::<Vec<_>>()
                    .join("; ");
                if !reason_text.is_empty() {
                    let msg = format!("{NODE_STRUCTURAL_FEM}: STALE ({reason_text})");
                    if !graph.limiting_factors.contains(&msg) {
                        graph.limiting_factors.push(msg);
                    }
                    graph.release_allowed = false;
                    if graph.overall_verdict == VerificationVerdict::Pass {
                        graph.overall_verdict = VerificationVerdict::NotVerified;
                    }
                    if let Some(gate) = graph.nodes.get_mut(NODE_RELEASE_GATE) {
                        gate.verdict = graph.overall_verdict;
                        gate.solver_verdict = graph.overall_verdict;
                        gate.status = verdict_to_status(graph.overall_verdict);
                        gate.key_metrics.insert(
                            "limiting_factor_count".into(),
                            graph.limiting_factors.len() as f64,
                        );
                    }
                    graph.recompute_certificate();
                }
            }
            let release_decision = graph.evaluate_release(policy);
            let active_fem_status = graph.nodes.get(NODE_STRUCTURAL_FEM).map(|n| n.status);
            let ledger_revisions = graph
                .artifacts
                .structural_fem_ledger
                .revision_statuses(None, active_fem_status);
            FemEvidenceSyncOutcome {
                status: if has_any_fem {
                    FemSyncStatus::Stale
                } else {
                    FemSyncStatus::NoFemEvidence
                },
                live_model_hash: live_model_hash.clone(),
                live_brep_solid_sha256: live_brep_solid_sha256.clone(),
                live_bc_provenance_sha256: live_bc_sha256.clone(),
                active_revision_key: None,
                active_fem_status,
                stale_reasons: reasons,
                release_decision,
                ledger_revisions,
                restored_fem_result: None,
                restored_fem_config: None,
            }
        };

        let has_any_fem = self.nodes.contains_key(NODE_STRUCTURAL_FEM)
            || self.artifacts.structural_fem.is_some()
            || !self.artifacts.structural_fem_ledger.is_empty();

        if scenario_cfg_conflict {
            return finalize_stale(
                self,
                vec![FemStaleReason::BcProvenanceMismatch],
                has_any_fem,
            );
        }

        let live_binding = match crate::fem::capture_fem_model_binding(doc, build) {
            Ok(b) => b,
            Err(err) => {
                return finalize_stale(
                    self,
                    vec![FemStaleReason::ModelBindingUnavailable(err)],
                    has_any_fem,
                );
            }
        };

        let Some(ref eff_cfg) = eff_cfg_opt else {
            return finalize_stale(
                self,
                if has_any_fem {
                    vec![FemStaleReason::NoMatchingLedgerEntry]
                } else {
                    Vec::new()
                },
                has_any_fem,
            );
        };

        if eff_cfg.material != doc.material || live_bc_sha256.is_empty() {
            return finalize_stale(self, vec![FemStaleReason::MaterialChanged], has_any_fem);
        }

        // Check bounded revision ledger for an exact `(live_model_hash, live_bc_sha256)` match.
        let candidate_entry = self
            .artifacts
            .structural_fem_ledger
            .get(&live_model_hash, &live_bc_sha256)
            .cloned();

        if let Some(entry) = candidate_entry {
            let mut verify_errs: Vec<String> = Vec::new();
            let integ = entry.fem_result.verify_integrity_detailed();
            if !integ.valid {
                verify_errs.extend(integ.errors);
            }
            if let Err(binding_errs) = entry.fem_result.verify_model_binding(
                &live_binding,
                eff_cfg,
                &build.mesh,
                Some(&build.tnp_registry),
            ) {
                verify_errs.extend(binding_errs);
            }
            if entry.fem_result.status == crate::fem::FemStatus::Valid {
                let num = entry.fem_result.verify_numerical_invariants();
                if !num.valid {
                    verify_errs.extend(num.errors);
                }
            }
            if entry.model_hash != live_model_hash
                || entry.brep_solid_sha256 != live_binding.brep_solid_sha256()
                || entry.bc_provenance_sha256 != live_bc_sha256
            {
                verify_errs.push(
                    "Ledger-Eintrag Metadaten-Hash stimmt nicht mit Live-Modell ueberein.".into(),
                );
            }

            if verify_errs.is_empty() {
                let brep_volume_mm3 = build.mass_props.volume_mm3;
                let brep_mass_kg = (brep_volume_mm3 * doc.material.density_g_cm3() * 1e-6).max(0.0);
                match build_structural_fem_evidence(
                    &entry.fem_result,
                    &live_binding,
                    &live_bc_sha256,
                    &live_model_hash,
                    entry.min_required_sf,
                    brep_mass_kg,
                    brep_volume_mm3,
                ) {
                    Ok((mut rec, mut art)) => {
                        Self::annotate_fem_provenance_trust(
                            &mut rec,
                            &mut art,
                            entry
                                .fem_result
                                .integrity
                                .as_ref()
                                .and_then(|c| c.provenance_trust),
                        );
                        self.preserve_physical_history_for_node(NODE_STRUCTURAL_FEM, &mut rec);
                        let restored_cert_sha = entry
                            .fem_result
                            .integrity
                            .as_ref()
                            .map(|c| c.certificate_sha256.clone());
                        let was_already_current = prev_active_was_fresh
                            && prev_active_cert_sha.is_some()
                            && prev_active_cert_sha == restored_cert_sha;
                        let active_status = rec.status;
                        self.artifacts
                            .structural_fem_ledger
                            .touch(&live_model_hash, &live_bc_sha256);
                        self.expected_fem_config = Some(eff_cfg.clone());
                        self.expected_fem_bc_sha256 = live_bc_sha256.clone();
                        self.nodes.insert(NODE_STRUCTURAL_FEM.to_string(), rec);
                        self.artifacts.structural_fem = Some(art);
                        self.recompute_aggregate_release_gate();

                        let active_key = StructuralFemRevisionKey {
                            model_hash: live_model_hash.clone(),
                            bc_provenance_sha256: live_bc_sha256.clone(),
                        };
                        let release_decision = self.evaluate_release(policy);
                        let ledger_revisions = self
                            .artifacts
                            .structural_fem_ledger
                            .revision_statuses(Some(&active_key), Some(active_status));
                        return FemEvidenceSyncOutcome {
                            status: if was_already_current {
                                FemSyncStatus::CurrentVerified
                            } else {
                                FemSyncStatus::RestoredFromLedger
                            },
                            live_model_hash,
                            live_brep_solid_sha256,
                            live_bc_provenance_sha256: live_bc_sha256,
                            active_revision_key: Some(active_key),
                            active_fem_status: Some(active_status),
                            stale_reasons: Vec::new(),
                            release_decision,
                            ledger_revisions,
                            restored_fem_result: Some(entry.fem_result),
                            restored_fem_config: Some(entry.config),
                        };
                    }
                    Err(err) => {
                        verify_errs.push(err);
                    }
                }
            }

            return finalize_stale(
                self,
                vec![FemStaleReason::IntegrityOrBindingFailed(
                    verify_errs.join(" | "),
                )],
                true,
            );
        }

        // No ledger entry matches live `(model_hash, bc_provenance_sha256)`.
        // Classify exact drift reasons against the previously active FEM artifact (if any).
        let mut stale_reasons = Vec::new();
        if let Some(ref active_art) = self.artifacts.structural_fem {
            let prev_cfg_ref = active_art
                .result
                .integrity
                .as_ref()
                .and_then(|c| {
                    c.model_revision_sha256.as_ref().and_then(|mh| {
                        self.artifacts
                            .structural_fem_ledger
                            .get(&ContentHash(mh.clone()), &c.bc_provenance_sha256)
                            .map(|e| &e.config)
                    })
                })
                .or(prev_expected_cfg.as_ref());
            stale_reasons.extend(classify_fem_drift_reasons(
                &active_art.result,
                &live_binding,
                &live_bc_sha256,
                prev_cfg_ref,
                eff_cfg,
                doc.material,
            ));
        } else if has_any_fem {
            stale_reasons.push(FemStaleReason::NoMatchingLedgerEntry);
        }
        finalize_stale(self, stale_reasons, has_any_fem)
    }

    /// Returns the currently active `(model_hash, bc_provenance_sha256)` revision key if
    /// [`NODE_STRUCTURAL_FEM`] is present and NOT `EvidenceStatus::Stale`.
    pub fn active_structural_fem_revision_key(&self) -> Option<StructuralFemRevisionKey> {
        let node = self.nodes.get(NODE_STRUCTURAL_FEM)?;
        if node.status == EvidenceStatus::Stale {
            return None;
        }
        let cert = self
            .artifacts
            .structural_fem
            .as_ref()?
            .result
            .integrity
            .as_ref()?;
        let model_rev = cert.model_revision_sha256.as_ref()?;
        Some(StructuralFemRevisionKey {
            model_hash: ContentHash(model_rev.clone()),
            bc_provenance_sha256: cert.bc_provenance_sha256.clone(),
        })
    }

    /// Returns explicit Active vs. Stale statuses for every revision archived in the bounded
    /// structural FEM revision ledger.
    pub fn structural_fem_ledger_statuses(&self) -> Vec<StructuralFemRevisionStatus> {
        let active_key = self.active_structural_fem_revision_key();
        let active_status = self.nodes.get(NODE_STRUCTURAL_FEM).map(|n| n.status);
        self.artifacts
            .structural_fem_ledger
            .revision_statuses(active_key.as_ref(), active_status)
    }

    /// Extracts the unified G5 telemetry & provenance summary for the active [`NODE_STRUCTURAL_FEM`].
    pub fn structural_fem_telemetry(&self) -> Option<StructuralFemTelemetrySummary> {
        let node = self.nodes.get(NODE_STRUCTURAL_FEM)?;
        let art = self.artifacts.structural_fem.as_ref()?;
        let cert = art.result.integrity.as_ref()?;
        let guard_banded_sf = node
            .key_metrics
            .get("guard_banded_safety_factor")
            .copied()
            .unwrap_or(art.result.min_safety_factor);
        let brep_mass_kg = node.key_metrics.get("brep_mass_kg").copied().unwrap_or(0.0);
        let brep_volume_mm3 = node
            .key_metrics
            .get("brep_volume_mm3")
            .copied()
            .unwrap_or(0.0);
        let externally_physically_validated = node.validation
            == ValidationLevel::PhysicallyValidated
            && node.physical_validation.as_ref().is_some_and(|pv| {
                pv.passed_physical_test && pv.bound_input_hash == node.input_hash
            });
        Some(StructuralFemTelemetrySummary {
            status: node.status,
            verdict: node.verdict,
            validation: node.validation,
            externally_physically_validated,
            mesher_used: art.result.mesher_used.clone(),
            num_elements: art.result.num_elements,
            num_nodes: art.result.num_nodes,
            num_dofs: art.result.num_dofs,
            brep_mass_kg,
            brep_volume_mm3,
            max_displacement_mm: art.result.max_displacement_mm,
            max_von_mises_mpa: art.result.max_von_mises_mpa,
            min_safety_factor: art.result.min_safety_factor,
            guard_banded_safety_factor: guard_banded_sf,
            equilibrium_error_rel: art.result.equilibrium_error_rel,
            moment_equilibrium_error_rel: art.result.moment_equilibrium_error_rel,
            meshing_ms: art.result.meshing_ms,
            solve_ms: art.result.solve_ms,
            elapsed_ms: art.result.elapsed_ms,
            model_revision_sha256: cert.model_revision_sha256.clone(),
            brep_solid_sha256: cert.brep_solid_sha256.clone(),
            input_geometry_sha256: cert.input_geometry_sha256.clone(),
            material_sha256: cert.material_sha256.clone(),
            tnp_registry_sha256: cert.tnp_registry_sha256.clone(),
            bc_provenance_sha256: cert.bc_provenance_sha256.clone(),
            volume_mesh_sha256: cert.volume_mesh_sha256.clone(),
            discrete_bc_sha256: cert.discrete_bc_sha256.clone(),
            certificate_sha256: cert.certificate_sha256.clone(),
            tet10_jacobian_cert: cert.tet10_jacobian_cert,
        })
    }

    /// Creates a cryptographically sealed [`PersistedEvidenceEnvelope`] capturing this graph and its
    /// bounded structural FEM revision ledger for `.hcad` / `.hcproj` persistence.
    pub fn to_persisted_envelope(&self) -> PersistedEvidenceEnvelope {
        PersistedEvidenceEnvelope::from_graph(self)
    }

    fn verify_graph_synced_with_binding(
        &self,
        live_binding: &crate::fem::FemModelBindingContext,
    ) -> Result<(), String> {
        if self.model_hash.as_str() != live_binding.model_hash()
            || self.fem_brep_solid_sha256 != live_binding.brep_solid_sha256()
            || self.fem_geometry_sha256 != live_binding.geometry_sha256()
            || self.fem_material_sha256 != live_binding.material_sha256()
            || self.fem_tnp_registry_sha256 != live_binding.tnp_registry_sha256()
            || self
                .nodes
                .get(NODE_GEOMETRY)
                .is_some_and(|n| n.status == EvidenceStatus::Stale)
        {
            return Err(
                "Evidence Graph ist nicht synchron mit dem uebergebenen (PartDocument, RebuildOutput) — zuerst refresh_incremental() ausfuehren."
                    .into(),
            );
        }
        Ok(())
    }

    fn annotate_fem_provenance_trust<T>(
        rec: &mut EvidenceNodeRecord,
        art: &mut EngineeringEvidence<T>,
        provenance_trust: Option<hainbuch_kernel::MeshProvenanceTrust>,
    ) {
        let is_authoritative =
            provenance_trust == Some(hainbuch_kernel::MeshProvenanceTrust::AuthoritativeCoupled);
        rec.key_metrics.insert(
            "provenance_authoritative".into(),
            if is_authoritative { 1.0 } else { 0.0 },
        );
        if !is_authoritative {
            let assumption = ModelAssumption {
                id: "ASM-PROVENANCE-COLD-EXTERNAL".into(),
                description: format!(
                    "Externe/nicht-autoritative Mesh-Provenienz ({:?}) ist nur explorativ nutzbar und fuer freigaberelevante Richtlinien fail-closed gesperrt ({}).",
                    provenance_trust,
                    crate::fem::FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE
                ),
                conservative: false,
            };
            rec.assumptions.push(assumption.clone());
            art.assumptions.push(assumption);
        }
    }

    fn preserve_physical_history_for_node(&self, node_id: &str, rec: &mut EvidenceNodeRecord) {
        if let Some(prev) = self.nodes.get(node_id) {
            rec.physical_validation_history = prev.physical_validation_history.clone();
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
        }
    }

    fn mark_multiphysics_config_changed(&mut self, node_id: &str, mismatched_or_missing: bool) {
        if mismatched_or_missing {
            if let Some(node) = self.nodes.get_mut(node_id) {
                node.status = EvidenceStatus::Stale;
            }
            self.release_allowed = false;
            self.overall_verdict = VerificationVerdict::NotVerified;
            let msg = format!(
                "{node_id}: Erwartete MultiPhysics-Konfiguration geaendert — bestehender Nachweis ist veraltet (Stale) oder fehlt."
            );
            if !self.limiting_factors.contains(&msg) {
                self.limiting_factors.push(msg);
            }
            if let Some(gate) = self.nodes.get_mut(NODE_RELEASE_GATE) {
                gate.verdict = VerificationVerdict::NotVerified;
                gate.solver_verdict = VerificationVerdict::NotVerified;
                gate.status = EvidenceStatus::NotVerified;
                gate.key_metrics.insert(
                    "limiting_factor_count".into(),
                    self.limiting_factors.len() as f64,
                );
            }
        }
        self.recompute_certificate();
    }

    /// Recomputes `overall_verdict`, `release_allowed`, `limiting_factors`, `NODE_RELEASE_GATE`,
    /// and the cryptographic certificate across ALL roots, 5 core analyses, `NODE_STRUCTURAL_FEM`,
    /// and all attached/expected multi-physics FEM nodes.
    fn recompute_aggregate_release_gate(&mut self) {
        let root_ids = [
            NODE_GEOMETRY,
            NODE_MATERIAL,
            NODE_THERMAL,
            NODE_KINEMATICS,
            NODE_CLAMPING_LOADS,
            NODE_REQUIREMENTS,
        ];
        let mut analysis_ids: Vec<&str> = vec![
            NODE_WALL_THICKNESS,
            NODE_BALANCING,
            NODE_ROTORDYNAMICS,
            NODE_CLAMPING,
            NODE_MONTE_CARLO,
        ];
        if self.nodes.contains_key(NODE_STRUCTURAL_FEM)
            || self.artifacts.structural_fem.is_some()
            || self.expected_fem_config.is_some()
        {
            analysis_ids.push(NODE_STRUCTURAL_FEM);
        }
        if self.nodes.contains_key(NODE_THERMAL_FEM)
            || self.artifacts.thermal_fem.is_some()
            || self.expected_thermal_fem_config.is_some()
        {
            analysis_ids.push(NODE_THERMAL_FEM);
        }
        if self.nodes.contains_key(NODE_THERMOMECHANICAL_FEM)
            || self.artifacts.thermomechanical_fem.is_some()
            || self.expected_thermomechanical_fem_config.is_some()
        {
            analysis_ids.push(NODE_THERMOMECHANICAL_FEM);
        }
        if self.nodes.contains_key(NODE_MODAL_FEM)
            || self.artifacts.modal_fem.is_some()
            || self.expected_modal_fem_config.is_some()
        {
            analysis_ids.push(NODE_MODAL_FEM);
        }
        if self.nodes.contains_key(NODE_BUCKLING_FEM)
            || self.artifacts.buckling_fem.is_some()
            || self.expected_buckling_fem_config.is_some()
        {
            analysis_ids.push(NODE_BUCKLING_FEM);
        }
        if self.nodes.contains_key(NODE_ELASTOPLASTIC_FEM)
            || self.artifacts.elastoplastic_fem.is_some()
            || self.expected_elastoplastic_fem_config.is_some()
        {
            analysis_ids.push(NODE_ELASTOPLASTIC_FEM);
        }
        if self.nodes.contains_key(NODE_CONTACT_FEM)
            || self.artifacts.contact_fem.is_some()
            || self.artifacts.nbody_contact_fem.is_some()
            || self.expected_contact_fem_config.is_some()
        {
            analysis_ids.push(NODE_CONTACT_FEM);
        }
        if self.nodes.contains_key(NODE_NLGEOM_FEM)
            || self.artifacts.nlgeom_fem.is_some()
            || self.expected_nlgeom_fem_config.is_some()
        {
            analysis_ids.push(NODE_NLGEOM_FEM);
        }
        let all_roots_fresh = root_ids.iter().all(|rid| {
            self.nodes
                .get(*rid)
                .is_some_and(|n| n.status == EvidenceStatus::Valid)
        });
        let mut verdicts = Vec::new();
        let mut limiting = Vec::new();
        let mut min_validation = ValidationLevel::PhysicallyValidated;
        for rid in &root_ids {
            if let Some(rn) = self.nodes.get(*rid) {
                if rn.status == EvidenceStatus::SolverError
                    || rn.solver_verdict == VerificationVerdict::SolverError
                {
                    verdicts.push(VerificationVerdict::SolverError);
                    limiting.push(format!("{}: {}", rn.id.0, rn.summary_de));
                } else if rn.status == EvidenceStatus::Stale {
                    verdicts.push(VerificationVerdict::NotVerified);
                    limiting.push(format!("{}: Eingabeknoten veraltet (Stale)", rn.id.0));
                } else if rn.status == EvidenceStatus::NotVerified {
                    verdicts.push(VerificationVerdict::NotVerified);
                    limiting.push(format!("{}: {}", rn.id.0, rn.summary_de));
                } else if rn.status == EvidenceStatus::Failed {
                    verdicts.push(VerificationVerdict::Fail);
                    limiting.push(format!("{}: {}", rn.id.0, rn.summary_de));
                }
            } else {
                verdicts.push(VerificationVerdict::NotVerified);
                limiting.push(format!("{rid}: fehlender Eingabeknoten"));
            }
        }
        for aid in &analysis_ids {
            if let Some(n) = self.nodes.get(*aid) {
                if n.validation < min_validation {
                    min_validation = n.validation;
                }
                if n.status == EvidenceStatus::Stale {
                    verdicts.push(VerificationVerdict::NotVerified);
                    limiting.push(format!("{}: Evidenz veraltet (Stale)", n.id.0));
                } else {
                    verdicts.push(n.verdict);
                    if n.verdict != VerificationVerdict::Pass || n.status != EvidenceStatus::Valid {
                        limiting.push(format!("{}: {}", n.id.0, n.summary_de));
                    }
                }
            } else {
                min_validation = ValidationLevel::AnalyticalEstimate;
                verdicts.push(VerificationVerdict::NotVerified);
                limiting.push(format!("{aid}: fehlender Evidenzknoten"));
            }
        }
        if self.nodes.contains_key(NODE_EXPLORATORY_MULTIPHYSICS_FEM)
            || self.artifacts.exploratory_multiphysics_fem.is_some()
        {
            verdicts.push(VerificationVerdict::NotVerified);
            limiting.push(format!(
                "{NODE_EXPLORATORY_MULTIPHYSICS_FEM}: {}: Explorativer MultiPhysics-Solver blockiert Freigabe.",
                crate::fem::MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE
            ));
        }
        if let Some(ref clamp_art) = self.artifacts.clamping {
            let rep = &clamp_art.result;
            if !rep.worst_case_passed
                || !rep.worst_case_grip_passed
                || !rep.worst_case_crush_passed
                || !rep.worst_case_force_limit_passed
                || rep.rss_pass_but_worst_case_fail
            {
                verdicts.push(VerificationVerdict::Fail);
                let msg = format!(
                    "{NODE_CLAMPING}: CLAMPING_WORST_CASE_FAILED (S_grip_wc={:.2}, S_grip_rss={:.2}, S_crush_wc={:.2})",
                    rep.worst_case_grip_safety_factor,
                    rep.gum_rss_grip_safety_factor,
                    rep.worst_case_crush_safety_factor
                );
                if !limiting.iter().any(|l| l.starts_with(NODE_CLAMPING)) {
                    limiting.push(msg);
                }
            }
        }
        if let Some(ref fem_art) = self.artifacts.structural_fem {
            if compute::structural_fem_physical_validity_hard_failed(&fem_art.result) {
                verdicts.push(VerificationVerdict::Fail);
                let msg = format!(
                    "{NODE_STRUCTURAL_FEM}: FEM_PHYSICAL_VALIDITY_FAILED ({:?}, overall={:?})",
                    fem_art.result.physical_validity.verdict, fem_art.result.overall_verdict
                );
                if !limiting.iter().any(|l| l.starts_with(NODE_STRUCTURAL_FEM)) {
                    limiting.push(msg);
                }
            } else if compute::structural_fem_physical_validity_non_voxel_unverified(
                &fem_art.result,
            ) {
                verdicts.push(VerificationVerdict::NotVerified);
                let msg = format!(
                    "{NODE_STRUCTURAL_FEM}: FEM_PHYSICAL_VALIDITY_NOT_VERIFIED ({:?})",
                    fem_art.result.physical_validity.verdict
                );
                if !limiting.iter().any(|l| l.starts_with(NODE_STRUCTURAL_FEM)) {
                    limiting.push(msg);
                }
            }
        }
        let overall = if verdicts.contains(&VerificationVerdict::SolverError) {
            VerificationVerdict::SolverError
        } else if verdicts.contains(&VerificationVerdict::Fail) {
            VerificationVerdict::Fail
        } else if verdicts.contains(&VerificationVerdict::NotVerified) {
            VerificationVerdict::NotVerified
        } else {
            VerificationVerdict::Pass
        };
        let all_valid = analysis_ids.iter().all(|aid| {
            self.nodes
                .get(*aid)
                .is_some_and(|n| n.status == EvidenceStatus::Valid)
        });
        let has_exploratory = self.nodes.contains_key(NODE_EXPLORATORY_MULTIPHYSICS_FEM)
            || self.artifacts.exploratory_multiphysics_fem.is_some();
        self.overall_verdict = overall;
        self.release_allowed = overall == VerificationVerdict::Pass
            && all_valid
            && all_roots_fresh
            && !has_exploratory;
        self.limiting_factors = limiting;
        if let Some(gate) = self.nodes.get_mut(NODE_RELEASE_GATE) {
            gate.validation = min_validation;
            gate.verdict = overall;
            gate.solver_verdict = overall;
            gate.status = verdict_to_status(overall);
            gate.key_metrics.insert(
                "limiting_factor_count".into(),
                self.limiting_factors.len() as f64,
            );
        }
        self.recompute_certificate();
    }

    /// Sets or updates the authoritative expected 3D thermal FEM configuration on this graph.
    pub fn set_expected_thermal_fem_config(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        config: &crate::fem::ThermalFemConfig,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if config.base.material != doc.material {
            return Err(format!(
                "ThermalFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                config.base.material, doc.material
            ));
        }
        let cfg_sha = crate::fem::compute_thermal_physics_config_fingerprint_v3(
            config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        self.expected_thermal_fem_config = Some(config.clone());
        self.expected_thermal_fem_config_sha256 = cfg_sha;
        let mismatch = self.artifacts.thermal_fem.as_ref().is_none_or(|a| {
            a.result
                .integrity
                .as_ref()
                .is_none_or(|c| c.physics_config_sha256 != self.expected_thermal_fem_config_sha256)
        });
        self.mark_multiphysics_config_changed(NODE_THERMAL_FEM, mismatch);
        Ok(())
    }

    /// Sets or updates the authoritative expected coupled thermo-mechanical FEM configuration.
    pub fn set_expected_thermomechanical_fem_config(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        config: &crate::fem::ThermoMechanicalFemConfig,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if config.base.material != doc.material {
            return Err(format!(
                "ThermoMechanicalFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                config.base.material, doc.material
            ));
        }
        let cfg_sha = crate::fem::compute_thermomechanical_physics_config_fingerprint_v3(
            config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        self.expected_thermomechanical_fem_config = Some(config.clone());
        self.expected_thermomechanical_fem_config_sha256 = cfg_sha;
        let mismatch = self
            .artifacts
            .thermomechanical_fem
            .as_ref()
            .is_none_or(|a| {
                a.result.integrity.as_ref().is_none_or(|c| {
                    c.physics_config_sha256 != self.expected_thermomechanical_fem_config_sha256
                })
            });
        self.mark_multiphysics_config_changed(NODE_THERMOMECHANICAL_FEM, mismatch);
        Ok(())
    }

    /// Sets or updates the authoritative expected 3D modal FEM configuration.
    pub fn set_expected_modal_fem_config(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        config: &crate::fem::ModalFemConfig,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if config.base.material != doc.material {
            return Err(format!(
                "ModalFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                config.base.material, doc.material
            ));
        }
        let cfg_sha = crate::fem::compute_modal_physics_config_fingerprint_v3(
            config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        self.expected_modal_fem_config = Some(config.clone());
        self.expected_modal_fem_config_sha256 = cfg_sha;
        let mismatch = self.artifacts.modal_fem.as_ref().is_none_or(|a| {
            a.result
                .integrity
                .as_ref()
                .is_none_or(|c| c.physics_config_sha256 != self.expected_modal_fem_config_sha256)
        });
        self.mark_multiphysics_config_changed(NODE_MODAL_FEM, mismatch);
        Ok(())
    }

    /// Sets or updates the authoritative expected 3D linear buckling FEM configuration.
    pub fn set_expected_buckling_fem_config(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        config: &crate::fem::BucklingFemConfig,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if config.base.material != doc.material {
            return Err(format!(
                "BucklingFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                config.base.material, doc.material
            ));
        }
        let cfg_sha = crate::fem::compute_buckling_physics_config_fingerprint_v3(
            config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        self.expected_buckling_fem_config = Some(config.clone());
        self.expected_buckling_fem_config_sha256 = cfg_sha;
        let mismatch = self.artifacts.buckling_fem.as_ref().is_none_or(|a| {
            a.result
                .integrity
                .as_ref()
                .is_none_or(|c| c.physics_config_sha256 != self.expected_buckling_fem_config_sha256)
        });
        self.mark_multiphysics_config_changed(NODE_BUCKLING_FEM, mismatch);
        Ok(())
    }

    /// Attaches a Schema v3 integrity-sealed, snapshot-bound 3D steady-state thermal FEM result
    /// as [`NODE_THERMAL_FEM`]. Fails closed on any missing/tampered certificate, foreign/stale
    /// model, material drift, thermal/BC config drift, cross-kind swap, or failed heat balance.
    pub fn attach_thermal_fem_evidence(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        res: &crate::fem_physics::ThermalAnalysisResult,
        expected_config: &crate::fem::ThermalFemConfig,
        max_allowed_temp_c: Option<f64>,
        max_allowed_heat_flux_w_m2: Option<f64>,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if expected_config.base.material != doc.material {
            return Err(format!(
                "ThermalFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                expected_config.base.material, doc.material
            ));
        }
        let expected_cfg_sha = crate::fem::compute_thermal_physics_config_fingerprint_v3(
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        if self.expected_thermal_fem_config.is_some()
            && self.expected_thermal_fem_config_sha256 != expected_cfg_sha
        {
            return Err(
                "Uebergebene ThermalFemConfig stimmt nicht mit der erwarteten Konfiguration im Evidence Graph ueberein (zuerst set_expected_thermal_fem_config() aktualisieren)."
                    .into(),
            );
        }
        if let Err(errs) = res.verify_model_binding(
            &live_binding,
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        ) {
            return Err(format!(
                "Thermal-FEM-Bindung/Integritaet abgelehnt (fail-closed): {}",
                errs.join(" | ")
            ));
        }
        let (mut rec, mut art) = build_thermal_fem_evidence(
            res,
            &live_binding,
            &expected_cfg_sha,
            &self.model_hash,
            max_allowed_temp_c,
            max_allowed_heat_flux_w_m2,
        )?;
        Self::annotate_fem_provenance_trust(
            &mut rec,
            &mut art,
            res.integrity.as_ref().and_then(|c| c.provenance_trust),
        );
        self.preserve_physical_history_for_node(NODE_THERMAL_FEM, &mut rec);
        self.expected_thermal_fem_config = Some(expected_config.clone());
        self.expected_thermal_fem_config_sha256 = expected_cfg_sha;
        self.nodes.insert(NODE_THERMAL_FEM.to_string(), rec);
        self.artifacts.thermal_fem = Some(art);
        self.recompute_aggregate_release_gate();
        Ok(())
    }

    /// Attaches a Schema v3 integrity-sealed, snapshot-bound coupled 3D thermo-mechanical FEM
    /// result as [`NODE_THERMOMECHANICAL_FEM`]. Fails closed on any binding, material, thermal,
    /// config, solver-kind, tamper, or numerical-invariant violation.
    pub fn attach_thermomechanical_fem_evidence(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        res: &crate::fem_physics::ThermoMechanicalResult,
        expected_config: &crate::fem::ThermoMechanicalFemConfig,
        min_required_sf: f64,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if expected_config.base.material != doc.material {
            return Err(format!(
                "ThermoMechanicalFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                expected_config.base.material, doc.material
            ));
        }
        let expected_cfg_sha = crate::fem::compute_thermomechanical_physics_config_fingerprint_v3(
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        if self.expected_thermomechanical_fem_config.is_some()
            && self.expected_thermomechanical_fem_config_sha256 != expected_cfg_sha
        {
            return Err(
                "Uebergebene ThermoMechanicalFemConfig stimmt nicht mit der erwarteten Konfiguration im Evidence Graph ueberein (zuerst set_expected_thermomechanical_fem_config() aktualisieren)."
                    .into(),
            );
        }
        if let Err(errs) = res.verify_model_binding(
            &live_binding,
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        ) {
            return Err(format!(
                "ThermoMechanical-FEM-Bindung/Integritaet abgelehnt (fail-closed): {}",
                errs.join(" | ")
            ));
        }
        let (mut rec, mut art) = build_thermomechanical_fem_evidence(
            res,
            &live_binding,
            &expected_cfg_sha,
            &self.model_hash,
            doc.material.yield_strength_mpa(),
            min_required_sf,
        )?;
        Self::annotate_fem_provenance_trust(
            &mut rec,
            &mut art,
            res.integrity.as_ref().and_then(|c| c.provenance_trust),
        );
        self.preserve_physical_history_for_node(NODE_THERMOMECHANICAL_FEM, &mut rec);
        self.expected_thermomechanical_fem_config = Some(expected_config.clone());
        self.expected_thermomechanical_fem_config_sha256 = expected_cfg_sha;
        self.nodes
            .insert(NODE_THERMOMECHANICAL_FEM.to_string(), rec);
        self.artifacts.thermomechanical_fem = Some(art);
        self.recompute_aggregate_release_gate();
        Ok(())
    }

    /// Attaches a Schema v3 integrity-sealed, snapshot-bound 3D modal FEM result as
    /// [`NODE_MODAL_FEM`]. Fails closed on any binding, material (`E`, `nu`, `density`),
    /// `num_modes`/BC drift, solver-kind swap, result tamper, or numerical-invariant failure.
    pub fn attach_modal_fem_evidence(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        res: &crate::fem::ModalAnalysisResult,
        expected_config: &crate::fem::ModalFemConfig,
        min_first_natural_freq_hz: Option<f64>,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if expected_config.base.material != doc.material {
            return Err(format!(
                "ModalFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                expected_config.base.material, doc.material
            ));
        }
        let expected_cfg_sha = crate::fem::compute_modal_physics_config_fingerprint_v3(
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        if self.expected_modal_fem_config.is_some()
            && self.expected_modal_fem_config_sha256 != expected_cfg_sha
        {
            return Err(
                "Uebergebene ModalFemConfig stimmt nicht mit der erwarteten Konfiguration im Evidence Graph ueberein (zuerst set_expected_modal_fem_config() aktualisieren)."
                    .into(),
            );
        }
        if let Err(errs) = res.verify_model_binding(
            &live_binding,
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        ) {
            return Err(format!(
                "Modal-FEM-Bindung/Integritaet abgelehnt (fail-closed): {}",
                errs.join(" | ")
            ));
        }
        let (mut rec, mut art) = build_modal_fem_evidence(
            res,
            &live_binding,
            &expected_cfg_sha,
            &self.model_hash,
            min_first_natural_freq_hz,
        )?;
        Self::annotate_fem_provenance_trust(
            &mut rec,
            &mut art,
            res.integrity.as_ref().and_then(|c| c.provenance_trust),
        );
        self.preserve_physical_history_for_node(NODE_MODAL_FEM, &mut rec);
        self.expected_modal_fem_config = Some(expected_config.clone());
        self.expected_modal_fem_config_sha256 = expected_cfg_sha;
        self.nodes.insert(NODE_MODAL_FEM.to_string(), rec);
        self.artifacts.modal_fem = Some(art);
        self.recompute_aggregate_release_gate();
        Ok(())
    }

    /// Attaches a Schema v3 integrity-sealed, snapshot-bound 3D linear eigenvalue buckling FEM
    /// result as [`NODE_BUCKLING_FEM`]. Fails closed on any binding, material, load/`num_modes`/BC
    /// drift, solver-kind swap, result tamper, or eigen-residual failure.
    pub fn attach_buckling_fem_evidence(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        res: &crate::fem_physics::BucklingAnalysisResult,
        expected_config: &crate::fem::BucklingFemConfig,
        min_critical_load_factor: f64,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if expected_config.base.material != doc.material {
            return Err(format!(
                "BucklingFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                expected_config.base.material, doc.material
            ));
        }
        let expected_cfg_sha = crate::fem::compute_buckling_physics_config_fingerprint_v3(
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        if self.expected_buckling_fem_config.is_some()
            && self.expected_buckling_fem_config_sha256 != expected_cfg_sha
        {
            return Err(
                "Uebergebene BucklingFemConfig stimmt nicht mit der erwarteten Konfiguration im Evidence Graph ueberein (zuerst set_expected_buckling_fem_config() aktualisieren)."
                    .into(),
            );
        }
        if let Err(errs) = res.verify_model_binding(
            &live_binding,
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        ) {
            return Err(format!(
                "Buckling-FEM-Bindung/Integritaet abgelehnt (fail-closed): {}",
                errs.join(" | ")
            ));
        }
        let (mut rec, mut art) = build_buckling_fem_evidence(
            res,
            &live_binding,
            &expected_cfg_sha,
            &self.model_hash,
            min_critical_load_factor,
        )?;
        Self::annotate_fem_provenance_trust(
            &mut rec,
            &mut art,
            res.integrity.as_ref().and_then(|c| c.provenance_trust),
        );
        self.preserve_physical_history_for_node(NODE_BUCKLING_FEM, &mut rec);
        self.expected_buckling_fem_config = Some(expected_config.clone());
        self.expected_buckling_fem_config_sha256 = expected_cfg_sha;
        self.nodes.insert(NODE_BUCKLING_FEM.to_string(), rec);
        self.artifacts.buckling_fem = Some(art);
        self.recompute_aggregate_release_gate();
        Ok(())
    }

    /// Sets or updates the authoritative expected 3D J2 elastoplastic FEM configuration.
    pub fn set_expected_elastoplastic_fem_config(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        config: &crate::fem::ElastoplasticFemConfig,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if config.base.material != doc.material {
            return Err(format!(
                "ElastoplasticFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                config.base.material, doc.material
            ));
        }
        let cfg_sha = crate::fem::compute_elastoplastic_physics_config_fingerprint_v3(
            config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        self.expected_elastoplastic_fem_config = Some(config.clone());
        self.expected_elastoplastic_fem_config_sha256 = cfg_sha;
        let mismatch = self.artifacts.elastoplastic_fem.as_ref().is_none_or(|a| {
            a.result.integrity.as_deref().is_none_or(|c| {
                c.physics_config_sha256 != self.expected_elastoplastic_fem_config_sha256
            })
        });
        self.mark_multiphysics_config_changed(NODE_ELASTOPLASTIC_FEM, mismatch);
        Ok(())
    }

    /// Sets or updates the authoritative expected 2-/N-body contact FEM configuration bound to
    /// `contact_snapshot` (covering ALL participating B-Reps, world poses, materials, provenance,
    /// friction, bolt pretension, and contact tolerance).
    pub fn set_expected_contact_fem_config(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        contact_snapshot: &crate::fem::MultiBodyContactSnapshot,
        config: &crate::fem::MultiBodyContactFemConfig,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        let Some(anchor) = contact_snapshot.anchor_binding() else {
            return Err(
                "MultiBodyContactSnapshot ist nicht an ein Anker-PartDocument gebunden (capture_for_document_and_mates erforderlich)."
                    .into(),
            );
        };
        if anchor.model_hash() != live_binding.model_hash()
            || anchor.brep_solid_sha256() != live_binding.brep_solid_sha256()
            || anchor.geometry_sha256() != live_binding.geometry_sha256()
            || anchor.material_sha256() != live_binding.material_sha256()
            || anchor.tnp_registry_sha256() != live_binding.tnp_registry_sha256()
        {
            return Err(
                "MultiBodyContactSnapshot-Ankerbindung stimmt nicht mit (PartDocument, RebuildOutput) ueberein."
                    .into(),
            );
        }
        let cfg_sha =
            crate::fem::compute_contact_physics_config_fingerprint_v3(config, contact_snapshot)?;
        self.expected_contact_fem_config = Some(config.clone());
        self.expected_contact_fem_config_sha256 = cfg_sha;
        let mismatch =
            match (
                self.artifacts.contact_fem.as_ref(),
                self.artifacts.nbody_contact_fem.as_ref(),
            ) {
                (Some(a), None) => a.result.integrity.as_deref().is_none_or(|c| {
                    c.physics_config_sha256 != self.expected_contact_fem_config_sha256
                }),
                (None, Some(a)) => a.result.integrity.as_deref().is_none_or(|c| {
                    c.physics_config_sha256 != self.expected_contact_fem_config_sha256
                }),
                _ => true,
            };
        self.mark_multiphysics_config_changed(NODE_CONTACT_FEM, mismatch);
        Ok(())
    }

    /// Sets or updates the authoritative expected 3D Total-Lagrangian NLGEOM FEM configuration.
    pub fn set_expected_nlgeom_fem_config(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        config: &crate::fem::NlgeomFemConfig,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if config.base.material != doc.material {
            return Err(format!(
                "NlgeomFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                config.base.material, doc.material
            ));
        }
        let cfg_sha = crate::fem::compute_nlgeom_physics_config_fingerprint_v3(
            config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        self.expected_nlgeom_fem_config = Some(config.clone());
        self.expected_nlgeom_fem_config_sha256 = cfg_sha;
        let mismatch = self.artifacts.nlgeom_fem.as_ref().is_none_or(|a| {
            a.result
                .integrity
                .as_deref()
                .is_none_or(|c| c.physics_config_sha256 != self.expected_nlgeom_fem_config_sha256)
        });
        self.mark_multiphysics_config_changed(NODE_NLGEOM_FEM, mismatch);
        Ok(())
    }

    /// Attaches a Schema v3 integrity-sealed, snapshot-bound 3D J2 elastoplastic FEM result as
    /// [`NODE_ELASTOPLASTIC_FEM`]. Fails closed on any binding, hardening-curve, load-schedule,
    /// convergence, equilibrium, energy, or result-payload tampering violation.
    #[allow(clippy::too_many_arguments)]
    pub fn attach_elastoplastic_fem_evidence(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        res: &crate::fem_physics::ElastoplasticResult,
        expected_config: &crate::fem::ElastoplasticFemConfig,
        max_allowed_equiv_plastic_strain: Option<f64>,
        min_required_sf: Option<f64>,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if expected_config.base.material != doc.material {
            return Err(format!(
                "ElastoplasticFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                expected_config.base.material, doc.material
            ));
        }
        let expected_cfg_sha = crate::fem::compute_elastoplastic_physics_config_fingerprint_v3(
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        if self.expected_elastoplastic_fem_config.is_some()
            && self.expected_elastoplastic_fem_config_sha256 != expected_cfg_sha
        {
            return Err(
                "Uebergebene ElastoplasticFemConfig stimmt nicht mit der erwarteten Konfiguration im Evidence Graph ueberein (zuerst set_expected_elastoplastic_fem_config() aktualisieren)."
                    .into(),
            );
        }
        if let Err(errs) = res.verify_model_binding(
            &live_binding,
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        ) {
            return Err(format!(
                "Elastoplastic-FEM-Bindung/Integritaet abgelehnt (fail-closed): {}",
                errs.join(" | ")
            ));
        }
        let (mut rec, mut art) = build_elastoplastic_fem_evidence(
            res,
            &live_binding,
            &expected_cfg_sha,
            &self.model_hash,
            expected_config.effective_yield_stress_mpa(),
            max_allowed_equiv_plastic_strain,
            min_required_sf,
        )?;
        Self::annotate_fem_provenance_trust(
            &mut rec,
            &mut art,
            res.integrity.as_deref().and_then(|c| c.provenance_trust),
        );
        self.preserve_physical_history_for_node(NODE_ELASTOPLASTIC_FEM, &mut rec);
        self.expected_elastoplastic_fem_config = Some(expected_config.clone());
        self.expected_elastoplastic_fem_config_sha256 = expected_cfg_sha;
        self.nodes.insert(NODE_ELASTOPLASTIC_FEM.to_string(), rec);
        self.artifacts.elastoplastic_fem = Some(art);
        self.recompute_aggregate_release_gate();
        Ok(())
    }

    /// Attaches a Schema v3 integrity-sealed, multi-body snapshot-bound 2-body frictional contact
    /// FEM result as [`NODE_CONTACT_FEM`]. Fails closed on ANY mismatch in Body A/B B-Rep, world
    /// transforms, materials, provenance trust, friction/preload/tolerance, equilibrium, no-tension
    /// Signorini contact, Coulomb bound, or result-payload tampering.
    #[allow(clippy::too_many_arguments)]
    pub fn attach_multibody_contact_fem_evidence(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        contact_snapshot: &crate::fem::MultiBodyContactSnapshot,
        res: &crate::fem_physics::MultiBodyContactResult,
        expected_config: &crate::fem::MultiBodyContactFemConfig,
        max_allowed_contact_pressure_mpa: Option<f64>,
        min_required_sf: Option<f64>,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        let Some(anchor) = contact_snapshot.anchor_binding() else {
            return Err(
                "MultiBodyContactSnapshot ist nicht an ein Anker-PartDocument gebunden (capture_for_document_and_mates erforderlich)."
                    .into(),
            );
        };
        if anchor.model_hash() != live_binding.model_hash()
            || anchor.brep_solid_sha256() != live_binding.brep_solid_sha256()
            || anchor.geometry_sha256() != live_binding.geometry_sha256()
            || anchor.material_sha256() != live_binding.material_sha256()
            || anchor.tnp_registry_sha256() != live_binding.tnp_registry_sha256()
        {
            return Err(
                "MultiBodyContactSnapshot-Ankerbindung stimmt nicht mit (PartDocument, RebuildOutput) ueberein."
                    .into(),
            );
        }
        let expected_cfg_sha = crate::fem::compute_contact_physics_config_fingerprint_v3(
            expected_config,
            contact_snapshot,
        )?;
        if self.expected_contact_fem_config.is_some()
            && self.expected_contact_fem_config_sha256 != expected_cfg_sha
        {
            return Err(
                "Uebergebene MultiBodyContactFemConfig / Snapshot stimmt nicht mit der erwarteten Konfiguration im Evidence Graph ueberein (zuerst set_expected_contact_fem_config() aktualisieren)."
                    .into(),
            );
        }
        if let Err(errs) = res.verify_model_binding(contact_snapshot, expected_config) {
            return Err(format!(
                "Contact-FEM-Bindung/Integritaet abgelehnt (fail-closed): {}",
                errs.join(" | ")
            ));
        }
        let (mut rec, mut art) = build_multibody_contact_fem_evidence(
            res,
            &live_binding,
            contact_snapshot,
            &expected_cfg_sha,
            &self.model_hash,
            doc.material.yield_strength_mpa(),
            max_allowed_contact_pressure_mpa,
            min_required_sf,
        )?;
        Self::annotate_fem_provenance_trust(
            &mut rec,
            &mut art,
            res.integrity.as_deref().and_then(|c| c.provenance_trust),
        );
        self.preserve_physical_history_for_node(NODE_CONTACT_FEM, &mut rec);
        self.expected_contact_fem_config = Some(expected_config.clone());
        self.expected_contact_fem_config_sha256 = expected_cfg_sha;
        self.nodes.insert(NODE_CONTACT_FEM.to_string(), rec);
        self.artifacts.contact_fem = Some(art);
        self.artifacts.nbody_contact_fem = None;
        self.recompute_aggregate_release_gate();
        Ok(())
    }

    /// Attaches a Schema v3 integrity-sealed, multi-body snapshot-bound N-body frictional contact
    /// FEM result as [`NODE_CONTACT_FEM`].
    #[allow(clippy::too_many_arguments)]
    pub fn attach_nbody_contact_fem_evidence(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        contact_snapshot: &crate::fem::MultiBodyContactSnapshot,
        res: &crate::fem_physics::NBodyContactResult,
        expected_config: &crate::fem::MultiBodyContactFemConfig,
        min_required_sf: Option<f64>,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        let Some(anchor) = contact_snapshot.anchor_binding() else {
            return Err(
                "MultiBodyContactSnapshot ist nicht an ein Anker-PartDocument gebunden (capture_for_document_and_mates erforderlich)."
                    .into(),
            );
        };
        if anchor.model_hash() != live_binding.model_hash()
            || anchor.brep_solid_sha256() != live_binding.brep_solid_sha256()
            || anchor.geometry_sha256() != live_binding.geometry_sha256()
            || anchor.material_sha256() != live_binding.material_sha256()
            || anchor.tnp_registry_sha256() != live_binding.tnp_registry_sha256()
        {
            return Err(
                "MultiBodyContactSnapshot-Ankerbindung stimmt nicht mit (PartDocument, RebuildOutput) ueberein."
                    .into(),
            );
        }
        let expected_cfg_sha = crate::fem::compute_contact_physics_config_fingerprint_v3(
            expected_config,
            contact_snapshot,
        )?;
        if self.expected_contact_fem_config.is_some()
            && self.expected_contact_fem_config_sha256 != expected_cfg_sha
        {
            return Err(
                "Uebergebene MultiBodyContactFemConfig / Snapshot stimmt nicht mit der erwarteten Konfiguration im Evidence Graph ueberein (zuerst set_expected_contact_fem_config() aktualisieren)."
                    .into(),
            );
        }
        if let Err(errs) = res.verify_model_binding(contact_snapshot, expected_config) {
            return Err(format!(
                "N-Body-Contact-FEM-Bindung/Integritaet abgelehnt (fail-closed): {}",
                errs.join(" | ")
            ));
        }
        let (mut rec, mut art) = build_nbody_contact_fem_evidence(
            res,
            &live_binding,
            contact_snapshot,
            &expected_cfg_sha,
            &self.model_hash,
            doc.material.yield_strength_mpa(),
            min_required_sf,
        )?;
        Self::annotate_fem_provenance_trust(
            &mut rec,
            &mut art,
            res.integrity.as_deref().and_then(|c| c.provenance_trust),
        );
        self.preserve_physical_history_for_node(NODE_CONTACT_FEM, &mut rec);
        self.expected_contact_fem_config = Some(expected_config.clone());
        self.expected_contact_fem_config_sha256 = expected_cfg_sha;
        self.nodes.insert(NODE_CONTACT_FEM.to_string(), rec);
        self.artifacts.nbody_contact_fem = Some(art);
        self.artifacts.contact_fem = None;
        self.recompute_aggregate_release_gate();
        Ok(())
    }

    /// Attaches a Schema v3 integrity-sealed, snapshot-bound 3D Total-Lagrangian NLGEOM FEM result
    /// as [`NODE_NLGEOM_FEM`]. Fails closed on any binding, config, convergence, equilibrium,
    /// `min(det F) < 0.25`, or result-payload tampering violation.
    pub fn attach_nlgeom_fem_evidence(
        &mut self,
        doc: &PartDocument,
        build: &RebuildOutput,
        res: &crate::fem_physics::NlgeomResult,
        expected_config: &crate::fem::NlgeomFemConfig,
        min_required_sf: f64,
    ) -> Result<(), String> {
        let live_binding = crate::fem::capture_fem_model_binding(doc, build)?;
        self.verify_graph_synced_with_binding(&live_binding)?;
        if expected_config.base.material != doc.material {
            return Err(format!(
                "NlgeomFemConfig.base.material ({:?}) stimmt nicht mit PartDocument.material ({:?}) ueberein.",
                expected_config.base.material, doc.material
            ));
        }
        let expected_cfg_sha = crate::fem::compute_nlgeom_physics_config_fingerprint_v3(
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        )?;
        if self.expected_nlgeom_fem_config.is_some()
            && self.expected_nlgeom_fem_config_sha256 != expected_cfg_sha
        {
            return Err(
                "Uebergebene NlgeomFemConfig stimmt nicht mit der erwarteten Konfiguration im Evidence Graph ueberein (zuerst set_expected_nlgeom_fem_config() aktualisieren)."
                    .into(),
            );
        }
        if let Err(errs) = res.verify_model_binding(
            &live_binding,
            expected_config,
            &build.mesh,
            &build.mass_props,
            Some(&build.tnp_registry),
        ) {
            return Err(format!(
                "NLGEOM-FEM-Bindung/Integritaet abgelehnt (fail-closed): {}",
                errs.join(" | ")
            ));
        }
        let (mut rec, mut art) = build_nlgeom_fem_evidence(
            res,
            &live_binding,
            &expected_cfg_sha,
            &self.model_hash,
            doc.material.yield_strength_mpa(),
            min_required_sf,
        )?;
        Self::annotate_fem_provenance_trust(
            &mut rec,
            &mut art,
            res.integrity.as_deref().and_then(|c| c.provenance_trust),
        );
        self.preserve_physical_history_for_node(NODE_NLGEOM_FEM, &mut rec);
        self.expected_nlgeom_fem_config = Some(expected_config.clone());
        self.expected_nlgeom_fem_config_sha256 = expected_cfg_sha;
        self.nodes.insert(NODE_NLGEOM_FEM.to_string(), rec);
        self.artifacts.nlgeom_fem = Some(art);
        self.recompute_aggregate_release_gate();
        Ok(())
    }

    /// Strictly rejects any attempt to promote/attach an unbound exploratory multi-physics solver
    /// (`Elastoplastic`, `Nlgeom`, `MultibodyContact`) as release-eligible evidence in the graph.
    /// Always fails closed with explicit reason code `MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND`.
    pub fn attach_exploratory_multiphysics_evidence(
        &mut self,
        cert: &crate::fem::MultiPhysicsIntegrityCertificate,
    ) -> Result<(), String> {
        if !cert.solver_kind.release_binding_supported()
            || !cert.release_binding_supported
            || cert.release_classification
                != crate::fem::MultiPhysicsReleaseClassification::ReleaseBindable
        {
            return Err(format!(
                "{}: Explorativer MultiPhysics-Solver {:?} (release_binding_supported={}, classification={:?}) darf nicht als freigabefaehige Evidenz angehaengt werden.",
                crate::fem::MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE,
                cert.solver_kind,
                cert.release_binding_supported,
                cert.release_classification
            ));
        }
        Err(format!(
            "Solver {:?} muss ueber die typsichere attach_*_fem_evidence()-Methode mit verifiziertem Ergebnisobjekt angehaengt werden.",
            cert.solver_kind
        ))
    }

    /// Single authoritative release evaluator unifying policy governance, solver errors, physical
    /// validation discrepancies, staleness, and cryptographic certificate integrity.
    pub fn evaluate_release(&self, policy: &ValidationPolicy) -> ReleaseDecision {
        self.evaluate_release_with_registries(policy, None, None)
    }

    /// Release evaluator with optional cryptographic HMAC-SHA256 verification key. When
    /// `policy.require_signed_certificate` is enabled and `hmac_key` is supplied, the stored
    /// signature is cryptographically verified via [`Self::verify_certificate_signature`].
    pub fn evaluate_release_with_key(
        &self,
        policy: &ValidationPolicy,
        hmac_key: Option<&[u8]>,
    ) -> ReleaseDecision {
        self.evaluate_release_with_registries(policy, hmac_key, None)
    }

    /// Release evaluator verifying BOTH graph HMAC-SHA256 authenticity AND accredited laboratory
    /// calibration certificate signatures against `lab_registry`.
    pub fn evaluate_release_with_registries(
        &self,
        policy: &ValidationPolicy,
        hmac_key: Option<&[u8]>,
        lab_registry: Option<&TrustedCalibrationLabRegistry>,
    ) -> ReleaseDecision {
        let policy_report = self.evaluate_policy_with_registries(policy, hmac_key, lab_registry);
        let verdict = if self.overall_verdict == VerificationVerdict::SolverError
            || policy_report
                .violations
                .iter()
                .any(|v| v.code == "SOLVER_ERROR_PRESERVED")
        {
            VerificationVerdict::SolverError
        } else if self.overall_verdict == VerificationVerdict::Fail
            || policy_report.violations.iter().any(|v| {
                v.code == "PHYSICAL_TEST_FAILED"
                    || v.code == "CLAMPING_WORST_CASE_FAILED"
                    || v.code == "FEM_PHYSICAL_VALIDITY_FAILED"
                    || v.code == "MODAL_EIGEN_NOT_CONVERGED"
            })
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
        self.evaluate_policy_with_registries(policy, None, None)
    }

    /// Audits this Evidence Graph against [`ValidationPolicy`], optionally verifying the HMAC-SHA256
    /// certificate signature cryptographically when `hmac_key` is provided.
    pub fn evaluate_policy_with_key(
        &self,
        policy: &ValidationPolicy,
        hmac_key: Option<&[u8]>,
    ) -> PolicyEvaluationReport {
        self.evaluate_policy_with_registries(policy, hmac_key, None)
    }

    /// Audits this Evidence Graph against [`ValidationPolicy`], optionally verifying BOTH the
    /// graph's HMAC-SHA256 signature (`hmac_key`) AND accredited laboratory calibration signatures
    /// against `lab_registry` (plus live `FemIntegrityCertificate` checks whenever FEM evidence is
    /// attached or required).
    pub fn evaluate_policy_with_registries(
        &self,
        policy: &ValidationPolicy,
        hmac_key: Option<&[u8]>,
        lab_registry: Option<&TrustedCalibrationLabRegistry>,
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
                message_de: "Policy verlangt eine revisionsgebundene Herstellerspezifikation (ManufacturerSpecBinding mit verifiziertem Quelldokument & Datei-SHA256).".into(),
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
            if policy.require_manufacturer_spec {
                let prov_errs = spec.validate_provenance_for_release();
                if !prov_errs.is_empty() {
                    violations.push(PolicyViolation {
                        node_id: NODE_RELEASE_GATE.into(),
                        code: "MANUFACTURER_SPEC_PROVENANCE_UNVERIFIED".into(),
                        message_de: format!(
                            "Policy '{}' verlangt ein verifiziertes Hersteller-Quelldokument (VerifiedSourceDocument mit Datei-SHA256) fuer {} Rev. {} [{}]: {}",
                            policy.name,
                            spec.product_code,
                            spec.product_revision,
                            spec.provenance_label_de(),
                            prov_errs.join("; ")
                        ),
                    });
                }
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

        // Check all root input nodes for staleness (`policy.forbid_stale`) AND fingerprint/root SolverErrors
        // so stale or corrupt parametric geometry ALWAYS blocks policy pass fail-closed.
        let root_ids = [
            NODE_GEOMETRY,
            NODE_MATERIAL,
            NODE_THERMAL,
            NODE_KINEMATICS,
            NODE_CLAMPING_LOADS,
            NODE_REQUIREMENTS,
        ];
        for rid in &root_ids {
            if let Some(rn) = self.nodes.get(*rid) {
                if rn.status == EvidenceStatus::SolverError
                    || rn.solver_verdict == VerificationVerdict::SolverError
                {
                    violations.push(PolicyViolation {
                        node_id: rn.id.0.clone(),
                        code: "SOLVER_ERROR_PRESERVED".into(),
                        message_de: format!(
                            "Eingabeknoten '{}' meldet einen Fingerabdruck-/Solver-Fehler (fail-closed): {}",
                            rn.id.0, rn.summary_de
                        ),
                    });
                } else if policy.forbid_stale && rn.status == EvidenceStatus::Stale {
                    violations.push(PolicyViolation {
                        node_id: rn.id.0.clone(),
                        code: "STALE_EVIDENCE".into(),
                        message_de: format!(
                            "Eingabeknoten '{}' ist veraltet (Stale) — Neuberechnung/Behebung vor Freigabe erforderlich.",
                            rn.id.0
                        ),
                    });
                } else if *rid == NODE_MATERIAL
                    && (rn.status != EvidenceStatus::Valid
                        || rn.verdict != VerificationVerdict::Pass
                        || self.fem_material_sha256.is_empty())
                {
                    violations.push(PolicyViolation {
                        node_id: NODE_MATERIAL.into(),
                        code: "MATERIAL_UNASSIGNED_UNKNOWN".into(),
                        message_de: format!(
                            "Werkstoff ist nicht verifiziert (Status {:?} / Verdict {:?}) — explizite Werkstoffzuweisung erforderlich, Freigabe fail-closed blockiert: {}",
                            rn.status, rn.verdict, rn.summary_de
                        ),
                    });
                } else if rn.status == EvidenceStatus::NotVerified
                    || rn.status == EvidenceStatus::Failed
                {
                    violations.push(PolicyViolation {
                        node_id: rn.id.0.clone(),
                        code: "ROOT_INPUT_UNVERIFIED".into(),
                        message_de: format!(
                            "Eingabeknoten '{}' ist nicht verifiziert (Status {:?} / Verdict {:?}): {}",
                            rn.id.0, rn.status, rn.verdict, rn.summary_de
                        ),
                    });
                }
            } else if *rid == NODE_MATERIAL {
                violations.push(PolicyViolation {
                    node_id: NODE_MATERIAL.into(),
                    code: "MATERIAL_UNASSIGNED_UNKNOWN".into(),
                    message_de: "Werkstoff-Evidenzknoten (input.material_spec) fehlt — Freigabe fail-closed blockiert.".into(),
                });
            }
        }

        let has_fem_node = self.nodes.contains_key(NODE_STRUCTURAL_FEM);
        let has_fem_art = self.artifacts.structural_fem.is_some();
        let fem_required = policy.require_verified_fem
            || self.expected_fem_config.is_some()
            || policy.per_node_min_level.contains_key(NODE_STRUCTURAL_FEM)
            || policy
                .max_node_uncertainty
                .contains_key(NODE_STRUCTURAL_FEM)
            || policy
                .max_model_uncertainty
                .contains_key(NODE_STRUCTURAL_FEM)
            || policy
                .max_measurement_uncertainty
                .contains_key(NODE_STRUCTURAL_FEM);
        let include_fem = has_fem_node || has_fem_art || fem_required;

        let mp_node_required = |node_id: &str, policy_req: bool, expected_present: bool| -> bool {
            policy_req
                || expected_present
                || policy.per_node_min_level.contains_key(node_id)
                || policy.max_node_uncertainty.contains_key(node_id)
                || policy.max_model_uncertainty.contains_key(node_id)
                || policy.max_measurement_uncertainty.contains_key(node_id)
        };
        let has_thermal_node = self.nodes.contains_key(NODE_THERMAL_FEM);
        let has_thermal_art = self.artifacts.thermal_fem.is_some();
        let thermal_required = mp_node_required(
            NODE_THERMAL_FEM,
            policy.require_verified_thermal_fem,
            self.expected_thermal_fem_config.is_some(),
        );
        let include_thermal = has_thermal_node || has_thermal_art || thermal_required;

        let has_tm_node = self.nodes.contains_key(NODE_THERMOMECHANICAL_FEM);
        let has_tm_art = self.artifacts.thermomechanical_fem.is_some();
        let tm_required = mp_node_required(
            NODE_THERMOMECHANICAL_FEM,
            policy.require_verified_thermomechanical_fem,
            self.expected_thermomechanical_fem_config.is_some(),
        );
        let include_tm = has_tm_node || has_tm_art || tm_required;

        let has_modal_node = self.nodes.contains_key(NODE_MODAL_FEM);
        let has_modal_art = self.artifacts.modal_fem.is_some();
        let modal_required = mp_node_required(
            NODE_MODAL_FEM,
            policy.require_verified_modal_fem,
            self.expected_modal_fem_config.is_some(),
        );
        let include_modal = has_modal_node || has_modal_art || modal_required;

        let has_buckling_node = self.nodes.contains_key(NODE_BUCKLING_FEM);
        let has_buckling_art = self.artifacts.buckling_fem.is_some();
        let buckling_required = mp_node_required(
            NODE_BUCKLING_FEM,
            policy.require_verified_buckling_fem,
            self.expected_buckling_fem_config.is_some(),
        );
        let include_buckling = has_buckling_node || has_buckling_art || buckling_required;

        let has_ep_node = self.nodes.contains_key(NODE_ELASTOPLASTIC_FEM);
        let has_ep_art = self.artifacts.elastoplastic_fem.is_some();
        let ep_required = mp_node_required(
            NODE_ELASTOPLASTIC_FEM,
            policy.require_verified_elastoplastic_fem,
            self.expected_elastoplastic_fem_config.is_some(),
        );
        let include_ep = has_ep_node || has_ep_art || ep_required;

        let has_contact_node = self.nodes.contains_key(NODE_CONTACT_FEM);
        let has_contact_art =
            self.artifacts.contact_fem.is_some() || self.artifacts.nbody_contact_fem.is_some();
        let contact_required = mp_node_required(
            NODE_CONTACT_FEM,
            policy.require_verified_contact_fem,
            self.expected_contact_fem_config.is_some(),
        );
        let include_contact = has_contact_node || has_contact_art || contact_required;

        let has_nlgeom_node = self.nodes.contains_key(NODE_NLGEOM_FEM);
        let has_nlgeom_art = self.artifacts.nlgeom_fem.is_some();
        let nlgeom_required = mp_node_required(
            NODE_NLGEOM_FEM,
            policy.require_verified_nlgeom_fem,
            self.expected_nlgeom_fem_config.is_some(),
        );
        let include_nlgeom = has_nlgeom_node || has_nlgeom_art || nlgeom_required;

        let mut analysis_ids: Vec<&str> = vec![
            NODE_WALL_THICKNESS,
            NODE_BALANCING,
            NODE_ROTORDYNAMICS,
            NODE_CLAMPING,
            NODE_MONTE_CARLO,
        ];
        if include_fem {
            analysis_ids.push(NODE_STRUCTURAL_FEM);
        }
        if include_thermal {
            analysis_ids.push(NODE_THERMAL_FEM);
        }
        if include_tm {
            analysis_ids.push(NODE_THERMOMECHANICAL_FEM);
        }
        if include_modal {
            analysis_ids.push(NODE_MODAL_FEM);
        }
        if include_buckling {
            analysis_ids.push(NODE_BUCKLING_FEM);
        }
        if include_ep {
            analysis_ids.push(NODE_ELASTOPLASTIC_FEM);
        }
        if include_contact {
            analysis_ids.push(NODE_CONTACT_FEM);
        }
        if include_nlgeom {
            analysis_ids.push(NODE_NLGEOM_FEM);
        }
        let mut lowest_level = ValidationLevel::PhysicallyValidated;

        for aid in &analysis_ids {
            let Some(node) = self.nodes.get(*aid) else {
                lowest_level = ValidationLevel::AnalyticalEstimate;
                if *aid == NODE_STRUCTURAL_FEM {
                    violations.push(PolicyViolation {
                        node_id: NODE_STRUCTURAL_FEM.into(),
                        code: "FEM_EVIDENCE_MISSING".into(),
                        message_de: format!(
                            "Policy '{}' bzw. konfigurierter FEM-Lastfall verlangt einen modellgebundenen, integritaetsgeprueften 3D-FEM-Evidenzknoten ({NODE_STRUCTURAL_FEM}).",
                            policy.name
                        ),
                    });
                } else if matches!(
                    *aid,
                    NODE_THERMAL_FEM
                        | NODE_THERMOMECHANICAL_FEM
                        | NODE_MODAL_FEM
                        | NODE_BUCKLING_FEM
                        | NODE_ELASTOPLASTIC_FEM
                        | NODE_CONTACT_FEM
                        | NODE_NLGEOM_FEM
                ) {
                    violations.push(PolicyViolation {
                        node_id: (*aid).to_string(),
                        code: "MULTIPHYSICS_EVIDENCE_MISSING".into(),
                        message_de: format!(
                            "Policy '{}' bzw. konfigurierte MultiPhysics-Spezifikation verlangt einen modellgebundenen Schema-v3 Evidenzknoten ('{aid}').",
                            policy.name
                        ),
                    });
                } else {
                    violations.push(PolicyViolation {
                        node_id: (*aid).to_string(),
                        code: "MISSING_NODE".into(),
                        message_de: format!(
                            "Pflicht-Evidenzknoten '{aid}' fehlt im Nachweisgraph."
                        ),
                    });
                }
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
                    } else if let Some(reg) = lab_registry {
                        if cert.lab_signature_hmac_sha256.is_some()
                            || cert.lab_signature_key_id.is_some()
                        {
                            if let Err(err) = cert.verify_laboratory_signature(reg) {
                                violations.push(PolicyViolation {
                                    node_id: node.id.0.clone(),
                                    code: "CALIBRATION_LAB_SIGNATURE_INVALID".into(),
                                    message_de: format!(
                                        "Akkreditierte Labor-Signatur fuer Knoten '{}' ungueltig: {err}",
                                        node.id.0
                                    ),
                                });
                            }
                        }
                    }
                }
            }
            // Verify append-only hash-chain integrity of `physical_validation_history`, detect
            // BOTH conflicting PASS-after-FAIL AND edit+revert replays of a previously failed
            // revision, AND enforce calibration validity/expiry on active-revision history entries!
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
                if rec.passed_physical_test && rec.bound_input_hash == node.input_hash {
                    if let Some(ref cert) = rec.calibration {
                        if let Err(err) = cert.validate() {
                            if !violations.iter().any(|v| {
                                v.node_id == node.id.0
                                    && v.code == "CALIBRATION_CERTIFICATE_INVALID"
                            }) {
                                violations.push(PolicyViolation {
                                    node_id: node.id.0.clone(),
                                    code: "CALIBRATION_CERTIFICATE_INVALID".into(),
                                    message_de: format!(
                                        "Kalibrierzertifikat in Pruefhistorie '{}' fuer Knoten '{}' ungueltig/abgelaufen: {err}",
                                        rec.test_report_ref, node.id.0
                                    ),
                                });
                            }
                        } else if let Some(reg) = lab_registry {
                            if cert.lab_signature_hmac_sha256.is_some()
                                || cert.lab_signature_key_id.is_some()
                            {
                                if let Err(err) = cert.verify_laboratory_signature(reg) {
                                    if !violations.iter().any(|v| {
                                        v.node_id == node.id.0
                                            && v.code == "CALIBRATION_LAB_SIGNATURE_INVALID"
                                    }) {
                                        violations.push(PolicyViolation {
                                            node_id: node.id.0.clone(),
                                            code: "CALIBRATION_LAB_SIGNATURE_INVALID".into(),
                                            message_de: format!(
                                                "Akkreditierte Labor-Signatur in Pruefhistorie fuer Knoten '{}' ungueltig: {err}",
                                                node.id.0
                                            ),
                                        });
                                    }
                                }
                            }
                        }
                    }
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
            let requires_physical_cert = required_level == ValidationLevel::PhysicallyValidated
                || node.validation == ValidationLevel::PhysicallyValidated;
            if node.validation == ValidationLevel::PhysicallyValidated {
                let has_valid_phys = node.physical_validation.as_ref().is_some_and(|pv| {
                    pv.passed_physical_test && pv.bound_input_hash == node.input_hash
                });
                if !has_valid_phys {
                    violations.push(PolicyViolation {
                        node_id: node.id.0.clone(),
                        code: "PHYSICAL_VALIDATION_UNSUBSTANTIATED".into(),
                        message_de: format!(
                            "Knoten '{}' beansprucht ValidationLevel::PhysicallyValidated ohne gueltigen, revisionsgebundenen physischen Pruefbericht (Selbst-Promotion blockiert).",
                            node.id.0
                        ),
                    });
                }
            }
            if policy.require_calibrated_physical_certificates
                && requires_physical_cert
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
            if policy.require_lab_signed_certificates && requires_physical_cert {
                match (
                    node.physical_validation
                        .as_ref()
                        .and_then(|pv| pv.calibration.as_ref()),
                    lab_registry,
                ) {
                    (None, _) => {
                        violations.push(PolicyViolation {
                            node_id: node.id.0.clone(),
                            code: "CALIBRATION_LAB_SIGNATURE_MISSING".into(),
                            message_de: format!(
                                "Policy '{}' verlangt ein labor-signiertes Kalibrierzertifikat fuer Knoten '{}'.",
                                policy.name, node.id.0
                            ),
                        });
                    }
                    (Some(_), None) => {
                        violations.push(PolicyViolation {
                            node_id: node.id.0.clone(),
                            code: "CALIBRATION_LAB_REGISTRY_MISSING".into(),
                            message_de: format!(
                                "Policy '{}' verlangt Labor-Signaturpruefung fuer Knoten '{}', aber kein TrustedCalibrationLabRegistry wurde uebergeben.",
                                policy.name, node.id.0
                            ),
                        });
                    }
                    (Some(cert), Some(reg)) => {
                        if cert.lab_signature_hmac_sha256.is_none()
                            || cert.lab_signature_key_id.is_none()
                        {
                            violations.push(PolicyViolation {
                                node_id: node.id.0.clone(),
                                code: "CALIBRATION_LAB_SIGNATURE_MISSING".into(),
                                message_de: format!(
                                    "Kalibrierzertifikat '{}' fuer Knoten '{}' ist nur selbstdeklariert (keine akkreditierte Labor-Signatur vorhanden).",
                                    cert.calibration_certificate_id, node.id.0
                                ),
                            });
                        } else if let Err(err) = cert.verify_laboratory_signature(reg) {
                            if !violations.iter().any(|v| {
                                v.node_id == node.id.0
                                    && v.code == "CALIBRATION_LAB_SIGNATURE_INVALID"
                            }) {
                                violations.push(PolicyViolation {
                                    node_id: node.id.0.clone(),
                                    code: "CALIBRATION_LAB_SIGNATURE_INVALID".into(),
                                    message_de: format!(
                                        "Akkreditierte Labor-Signatur fuer Knoten '{}' ungueltig: {err}",
                                        node.id.0
                                    ),
                                });
                            }
                        }
                    }
                }
            }
        }

        // Defense-in-depth fail-closed audit on NODE_CLAMPING artifact:
        // Enforce deterministic simultaneous worst-case safety directly against the stored
        // `ClampingAnalysisReport` even if a caller manually crafts or tampers a clamping report
        // with `verdict = Pass` / `passed = true` while `!worst_case_passed` (or strips worst-case data)!
        match self.artifacts.clamping.as_ref() {
            None => {
                violations.push(PolicyViolation {
                    node_id: NODE_CLAMPING.into(),
                    code: "CLAMPING_WORST_CASE_UNVERIFIED".into(),
                    message_de: "ClampingAnalysisReport-Artefakt fehlt — deterministische simultane Worst-Case-Spannsicherheit ist nicht verifiziert (fail-closed).".into(),
                });
            }
            Some(clamp_art) => {
                let rep = &clamp_art.result;
                let wc_populated = !rep.worst_case_grip_corner.label.is_empty()
                    && !rep.worst_case_crush_corner.label.is_empty()
                    && rep.worst_case_grip_safety_factor.is_finite()
                    && rep.worst_case_crush_safety_factor.is_finite()
                    && rep.worst_case_min_radial_force_n.is_finite()
                    && rep.worst_case_required_radial_force_n.is_finite()
                    && rep.worst_case_static_radial_force_n.is_finite()
                    && rep.worst_case_grip_safety_factor >= 0.0
                    && rep.worst_case_crush_safety_factor >= 0.0
                    && rep.worst_case_min_radial_force_n >= 0.0
                    && rep.worst_case_static_radial_force_n >= 0.0;
                if !wc_populated {
                    violations.push(PolicyViolation {
                        node_id: NODE_CLAMPING.into(),
                        code: "CLAMPING_WORST_CASE_UNVERIFIED".into(),
                        message_de: "ClampingAnalysisReport enthaelt keine vollstaendigen, endlichen deterministischen Worst-Case-Eckfallgrenzen (fail-closed blockiert).".into(),
                    });
                } else {
                    let mfr_force_exceeded = self
                        .manufacturer_spec
                        .as_ref()
                        .and_then(|s| s.max_clamping_force_n)
                        .is_some_and(|fmax| rep.worst_case_static_radial_force_n > fmax.0 + 1e-6);
                    let metric_wc_failed = self
                        .nodes
                        .get(NODE_CLAMPING)
                        .and_then(|n| n.key_metrics.get("worst_case_passed"))
                        .is_some_and(|&v| v < 0.5);
                    let wc_failed = !rep.worst_case_passed
                        || !rep.worst_case_grip_passed
                        || !rep.worst_case_crush_passed
                        || !rep.worst_case_force_limit_passed
                        || rep.rss_pass_but_worst_case_fail
                        || rep.operating_envelope.manufacturer_limit_exceeded
                        || mfr_force_exceeded
                        || metric_wc_failed;
                    if wc_failed {
                        let tamper_note = if rep.verdict == ClampingVerdict::Pass || rep.passed {
                            " [WIDERSPRUCH: report.verdict=Pass trotz !worst_case_passed]"
                        } else {
                            ""
                        };
                        let rss_note = if rep.rss_pass_but_worst_case_fail {
                            " (statistisches GUM-RSS PASS ersetzt keinen deterministischen Worst-Case-Nachweis!)"
                        } else {
                            ""
                        };
                        violations.push(PolicyViolation {
                            node_id: NODE_CLAMPING.into(),
                            code: "CLAMPING_WORST_CASE_FAILED".into(),
                            message_de: format!(
                                "Deterministische simultane Worst-Case-Spannsicherheit nicht erfuellt{tamper_note}{rss_note}: S_grip_wc={:.2} (GUM-RSS {:.2}, passed={}), S_crush_wc={:.2} (passed={}), Kraftlimit_ok={}, F_r_wc_max={:.0} N.",
                                rep.worst_case_grip_safety_factor,
                                rep.gum_rss_grip_safety_factor,
                                rep.worst_case_grip_passed,
                                rep.worst_case_crush_safety_factor,
                                rep.worst_case_crush_passed,
                                rep.worst_case_force_limit_passed && !mfr_force_exceeded,
                                rep.worst_case_static_radial_force_n
                            ),
                        });
                    }
                }
            }
        }

        // Verify FEM artifact-specific Pillar 1a/1b cryptographic binding, Pillar 2 numerical/mesh
        // quality invariants, and release-grade VoxelHex8 fallback exclusion.
        // (General node policy rules—min_validation_level, uncertainty caps, lab signatures,
        // staleness, pass verdict, and physical_validation_history—are enforced uniformly above.)
        if fem_required && has_fem_node && !has_fem_art {
            violations.push(PolicyViolation {
                node_id: NODE_STRUCTURAL_FEM.into(),
                code: "FEM_EVIDENCE_MISSING".into(),
                message_de: format!(
                    "Policy '{}' bzw. konfigurierter FEM-Lastfall verlangt ein vollstaendiges FemResult-Artefakt fuer {NODE_STRUCTURAL_FEM}.",
                    policy.name
                ),
            });
        }
        if has_fem_node || has_fem_art {
            match self.artifacts.structural_fem.as_ref() {
                None => {
                    violations.push(PolicyViolation {
                        node_id: NODE_STRUCTURAL_FEM.into(),
                        code: "FEM_INTEGRITY_INVALID".into(),
                        message_de: "FEM-Evidenzknoten vorhanden, aber zugehoeriges FemResult-Artefakt fehlt.".into(),
                    });
                }
                Some(fem_art) => {
                    let integ = fem_art.result.verify_integrity_detailed();
                    match fem_art.result.integrity.as_ref() {
                        None => {
                            violations.push(PolicyViolation {
                                node_id: NODE_STRUCTURAL_FEM.into(),
                                code: "FEM_INTEGRITY_INVALID".into(),
                                message_de:
                                    "FemIntegrityCertificate fehlt im gespeicherten FEM-Artefakt."
                                        .into(),
                            });
                        }
                        Some(cert) => {
                            if cert.schema_version < crate::fem::FEM_INTEGRITY_SCHEMA_VERSION {
                                violations.push(PolicyViolation {
                                    node_id: NODE_STRUCTURAL_FEM.into(),
                                    code: "FEM_LEGACY_CERT_UNSUPPORTED".into(),
                                    message_de: format!(
                                        "Veraltetes FemIntegrityCertificate Schema v{} wird fail-closed abgelehnt (erforderlich >= v{}).",
                                        cert.schema_version,
                                        crate::fem::FEM_INTEGRITY_SCHEMA_VERSION
                                    ),
                                });
                            }
                            if !integ.valid {
                                violations.push(PolicyViolation {
                                    node_id: NODE_STRUCTURAL_FEM.into(),
                                    code: "FEM_INTEGRITY_INVALID".into(),
                                    message_de: format!(
                                        "Kryptografische FemIntegrityCertificate-Pruefung fehlgeschlagen: {}",
                                        integ.errors.join(" | ")
                                    ),
                                });
                            }
                            if self.fem_brep_solid_sha256.is_empty()
                                || self.fem_geometry_sha256.is_empty()
                                || self.fem_material_sha256.is_empty()
                                || self.fem_tnp_registry_sha256.is_empty()
                                || cert.model_revision_sha256.is_none()
                            {
                                violations.push(PolicyViolation {
                                    node_id: NODE_STRUCTURAL_FEM.into(),
                                    code: "FEM_MODEL_BINDING_MISSING".into(),
                                    message_de: "Unvollstaendige oder fehlende Pre-Solve-Modellbindung (Graph- oder Zertifikat-Bindungshash fehlt).".into(),
                                });
                            } else {
                                if cert.model_revision_sha256.as_deref()
                                    != Some(self.model_hash.as_str())
                                    || fem_art.model_hash != self.model_hash
                                    || self
                                        .nodes
                                        .get(NODE_STRUCTURAL_FEM)
                                        .is_some_and(|n| n.model_hash != self.model_hash)
                                {
                                    violations.push(PolicyViolation {
                                        node_id: NODE_STRUCTURAL_FEM.into(),
                                        code: "FEM_MODEL_BINDING_MISMATCH".into(),
                                        message_de: "FEM-Zertifikat gehoert zu einer anderen Dokument-/Modellrevision als der aktive Evidence Graph.".into(),
                                    });
                                }
                                if cert.brep_solid_sha256 != self.fem_brep_solid_sha256 {
                                    violations.push(PolicyViolation {
                                        node_id: NODE_STRUCTURAL_FEM.into(),
                                        code: "FEM_BREP_SOLID_BINDING_MISMATCH".into(),
                                        message_de: "FEM-B-Rep-Solid-Fingerprint stimmt nicht mit dem aktiven OCCT-Solid ueberein.".into(),
                                    });
                                }
                                if cert.input_geometry_sha256 != self.fem_geometry_sha256 {
                                    violations.push(PolicyViolation {
                                        node_id: NODE_STRUCTURAL_FEM.into(),
                                        code: "FEM_GEOMETRY_BINDING_MISMATCH".into(),
                                        message_de: "FEM-Geometrie-/Mesh-Fingerprint stimmt nicht mit der aktiven Modellgeometrie ueberein.".into(),
                                    });
                                }
                                if cert.material_sha256 != self.fem_material_sha256 {
                                    violations.push(PolicyViolation {
                                        node_id: NODE_STRUCTURAL_FEM.into(),
                                        code: "FEM_MATERIAL_BINDING_MISMATCH".into(),
                                        message_de: "FEM-Werkstoff-Fingerprint stimmt nicht mit dem aktiven PartDocument-Werkstoff ueberein.".into(),
                                    });
                                }
                                if cert.tnp_registry_sha256 != self.fem_tnp_registry_sha256 {
                                    violations.push(PolicyViolation {
                                        node_id: NODE_STRUCTURAL_FEM.into(),
                                        code: "FEM_TNP_BINDING_MISMATCH".into(),
                                        message_de: "FEM-TNP-Provenienz-Fingerprint stimmt nicht mit der aktiven Topologie-Registry ueberein.".into(),
                                    });
                                }
                            }
                            if self.expected_fem_bc_sha256.is_empty()
                                || self.expected_fem_config.is_none()
                            {
                                violations.push(PolicyViolation {
                                    node_id: NODE_STRUCTURAL_FEM.into(),
                                    code: "FEM_BC_BINDING_MISSING".into(),
                                    message_de: "Autoritativer erwarteter FEM-Lastfall (expected_fem_config / expected_fem_bc_sha256) fehlt im Evidence Graph — Freigabe fail-closed blockiert.".into(),
                                });
                            } else if cert.bc_provenance_sha256 != self.expected_fem_bc_sha256 {
                                violations.push(PolicyViolation {
                                    node_id: NODE_STRUCTURAL_FEM.into(),
                                    code: "FEM_BC_BINDING_MISMATCH".into(),
                                    message_de: "FEM-Lastfall/Randbedingungen (bc_provenance_sha256) stimmen nicht mit dem autoritativen erwarteten Lastfall des Evidence Graph ueberein.".into(),
                                });
                            }
                            if fem_art.result.status == crate::fem::FemStatus::Valid
                                && (cert.volume_mesh_sha256.is_none()
                                    || cert.discrete_bc_sha256.is_none())
                            {
                                violations.push(PolicyViolation {
                                    node_id: NODE_STRUCTURAL_FEM.into(),
                                    code: "FEM_VOLUME_BINDING_MISSING".into(),
                                    message_de: "Fehlende diskrete Volumennetz- oder DOF-/Last-Bindung (volume_mesh_sha256 / discrete_bc_sha256) im FEM-Zertifikat.".into(),
                                });
                            }
                            let is_release_grade_fem_policy = policy.forbid_voxel_fem_fallback
                                || policy.require_verified_fem
                                || policy.require_verified_thermal_fem
                                || policy.require_verified_thermomechanical_fem
                                || policy.require_verified_modal_fem
                                || policy.require_verified_buckling_fem
                                || policy.require_verified_elastoplastic_fem
                                || policy.require_verified_contact_fem
                                || policy.require_verified_nlgeom_fem
                                || policy.require_signed_certificate
                                || policy.require_calibrated_physical_certificates
                                || policy.require_lab_signed_certificates
                                || policy.min_validation_level
                                    >= ValidationLevel::IndependentlyBenchmarked;
                            if is_release_grade_fem_policy
                                && cert.provenance_trust
                                    != Some(
                                        hainbuch_kernel::MeshProvenanceTrust::AuthoritativeCoupled,
                                    )
                            {
                                violations.push(PolicyViolation {
                                    node_id: NODE_STRUCTURAL_FEM.into(),
                                    code: crate::fem::FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE.into(),
                                    message_de: format!(
                                        "B-Rep-zu-Mesh-Provenienz ({:?}) ist fuer freigaberelevante Policy '{}' nicht freigabefaehig — kryptografisch gekoppelte AuthoritativeCoupled-Tessellierung erforderlich.",
                                        cert.provenance_trust, policy.name
                                    ),
                                });
                            }
                        }
                    }
                    // Pillar 2: Separate internal numerical verification (6-DOF equilibrium, energy, mesh quality)
                    if fem_art.result.status == crate::fem::FemStatus::Valid {
                        let num = fem_art.result.verify_numerical_invariants();
                        if !num.valid {
                            violations.push(PolicyViolation {
                                node_id: NODE_STRUCTURAL_FEM.into(),
                                code: "FEM_NUMERICAL_VERIFICATION_FAILED".into(),
                                message_de: format!(
                                    "Interne numerische FEM-Verifikation (6-DOF-Gleichgewicht/Energie) fehlgeschlagen: {}",
                                    num.errors.join(" | ")
                                ),
                            });
                        }
                        let bad_quality = fem_art.result.num_elements == 0
                            || !fem_art.result.max_von_mises_mpa.is_finite()
                            || fem_art.result.max_von_mises_mpa < 0.0
                            || !fem_art.result.yield_strength_mpa.is_finite()
                            || fem_art.result.yield_strength_mpa <= 0.0
                            || fem_art.result.quality.as_ref().is_some_and(|q| {
                                q.inverted_elements > 0
                                    || !q.min_scaled_jacobian.is_finite()
                                    || q.min_scaled_jacobian < 0.0
                            });
                        if bad_quality {
                            violations.push(PolicyViolation {
                                node_id: NODE_STRUCTURAL_FEM.into(),
                                code: "FEM_MESH_QUALITY_FAILED".into(),
                                message_de: "FEM-Netzqualitaets- oder Feldpruefung fehlgeschlagen (invertierte Elemente, ungueltiger Jacobian oder nicht-endliche Spannung/Streckgrenze).".into(),
                            });
                        }
                        let mesher_fidelity =
                            compute::classify_fem_mesher(&fem_art.result.mesher_used);
                        let is_release_grade = policy.forbid_voxel_fem_fallback
                            || policy.min_validation_level
                                >= ValidationLevel::IndependentlyBenchmarked;
                        let fem_physically_validated = self
                            .nodes
                            .get(NODE_STRUCTURAL_FEM)
                            .is_some_and(|n| n.validation == ValidationLevel::PhysicallyValidated);
                        if is_release_grade
                            && mesher_fidelity.is_voxel_or_unverified_fallback()
                            && !fem_physically_validated
                        {
                            violations.push(PolicyViolation {
                                node_id: NODE_STRUCTURAL_FEM.into(),
                                code: "FEM_VOXEL_FALLBACK_DISALLOWED".into(),
                                message_de: format!(
                                    "Nicht-konformes Voxel-FEM-Ersatznetz ('{}') ist fuer freigaberelevante Policy '{}' ohne externe physische Validierung fail-closed gesperrt — konformes Tet10-Netz erforderlich.",
                                    fem_art.result.mesher_used, policy.name
                                ),
                            });
                        }
                        // Defense-in-depth C19B3 physical validity & release gate audit
                        let pv = &fem_art.result.physical_validity;
                        if compute::structural_fem_physical_validity_hard_failed(&fem_art.result) {
                            violations.push(PolicyViolation {
                                node_id: NODE_STRUCTURAL_FEM.into(),
                                code: "FEM_PHYSICAL_VALIDITY_FAILED".into(),
                                message_de: format!(
                                    "Physikalische FEM-Gueltigkeitspruefung fehlgeschlagen (verdict={:?}, overall={:?}, u_max/L_char={:.4} vs Limit {:.2}, yield_exceeded={}): {}",
                                    pv.verdict,
                                    fem_art.result.overall_verdict,
                                    pv.max_displacement_to_char_len_ratio,
                                    pv.small_deformation_ratio_limit,
                                    pv.yield_exceeded,
                                    pv.reasons.join(" | ")
                                ),
                            });
                        } else if compute::structural_fem_physical_validity_non_voxel_unverified(
                            &fem_art.result,
                        ) {
                            violations.push(PolicyViolation {
                                node_id: NODE_STRUCTURAL_FEM.into(),
                                code: "FEM_PHYSICAL_VALIDITY_NOT_VERIFIED".into(),
                                message_de: format!(
                                    "Physikalische FEM-Nutzbarkeit ist nicht verifiziert (verdict={:?}, overall={:?}): {}",
                                    pv.verdict,
                                    fem_art.result.overall_verdict,
                                    pv.reasons.join(" | ")
                                ),
                            });
                        } else {
                            let is_release_grade_physical = policy.forbid_voxel_fem_fallback
                                || policy.min_validation_level
                                    >= ValidationLevel::IndependentlyBenchmarked
                                || policy.require_signed_certificate
                                || policy
                                    .per_node_min_level
                                    .get(NODE_STRUCTURAL_FEM)
                                    .is_some_and(|&l| {
                                        l >= ValidationLevel::IndependentlyBenchmarked
                                    });
                            if is_release_grade_physical
                                && (pv.verdict
                                    != crate::fem::FemPhysicalValidityVerdict::ValidSmallStrainWithinYield
                                    || fem_art.result.overall_verdict
                                        != crate::verify::OverallEngineeringVerdict::Pass
                                    || !fem_art.result.safety_release_allowed)
                            {
                                violations.push(PolicyViolation {
                                    node_id: NODE_STRUCTURAL_FEM.into(),
                                    code: "FEM_PHYSICAL_VALIDITY_NOT_VERIFIED".into(),
                                    message_de: format!(
                                        "FEM-Ergebnis erfuellt freigaberelevante physikalische Gueltigkeit fuer Policy '{}' nicht (verdict={:?}, overall={:?}, safety_release_allowed={}).",
                                        policy.name,
                                        pv.verdict,
                                        fem_art.result.overall_verdict,
                                        fem_art.result.safety_release_allowed
                                    ),
                                });
                            }
                        }
                    }
                }
            }
        }

        // Explicitly reject ANY exploratory-only multi-physics solver present in the graph or artifact store!
        if self.nodes.contains_key(NODE_EXPLORATORY_MULTIPHYSICS_FEM)
            || self.artifacts.exploratory_multiphysics_fem.is_some()
        {
            violations.push(PolicyViolation {
                node_id: NODE_EXPLORATORY_MULTIPHYSICS_FEM.into(),
                code: crate::fem::MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE.into(),
                message_de: "Explorativer MultiPhysics-Solver ist nicht freigabefaehig und blockiert die Freigabe fail-closed.".into(),
            });
        }
        for (nid, node) in &self.nodes {
            let sname = node.solver.name.to_ascii_lowercase();
            let is_canonical_bound_node = matches!(
                nid.as_str(),
                NODE_ELASTOPLASTIC_FEM | NODE_CONTACT_FEM | NODE_NLGEOM_FEM
            );
            let is_exploratory_or_unbound = nid.starts_with("analysis.exploratory_")
                || sname.contains("exploratory")
                || (!is_canonical_bound_node
                    && (sname.contains("elastoplastic")
                        || sname.contains("nlgeom")
                        || sname.contains("multibody_contact")
                        || sname.contains("nbody_contact")));
            if nid != NODE_EXPLORATORY_MULTIPHYSICS_FEM && is_exploratory_or_unbound {
                violations.push(PolicyViolation {
                    node_id: nid.clone(),
                    code: crate::fem::MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE.into(),
                    message_de: format!(
                        "Knoten '{nid}' nutzt einen explorativen oder nicht modellgebundenen MultiPhysics-Solver ('{}').",
                        node.solver.name
                    ),
                });
            }
        }

        // Audit ALL 4 hardened multi-physics FEM nodes (Thermal, ThermoMechanical, Modal, Buckling)
        // with full Schema v3 Pillar 1a/1b cryptographic binding + Pillar 2 numerical invariants.
        #[allow(clippy::too_many_arguments)]
        fn audit_multiphysics_artifact(
            graph: &EngineeringEvidenceGraph,
            policy: &ValidationPolicy,
            node_id: &str,
            expected_kind: crate::fem::MultiPhysicsSolverKind,
            has_node: bool,
            has_art: bool,
            required: bool,
            art_model_hash: Option<&ContentHash>,
            cert_opt: Option<&crate::fem::MultiPhysicsIntegrityCertificate>,
            integ_opt: Option<crate::fem::MultiPhysicsIntegrityReport>,
            num_invariants_opt: Option<Result<(), Vec<String>>>,
            expected_cfg_present: bool,
            expected_cfg_sha: &str,
            mesher_for_voxel_check: Option<&str>,
            violations: &mut Vec<PolicyViolation>,
        ) {
            if required && has_node && !has_art {
                violations.push(PolicyViolation {
                    node_id: node_id.into(),
                    code: "MULTIPHYSICS_EVIDENCE_MISSING".into(),
                    message_de: format!(
                        "Policy '{}' bzw. konfigurierte MultiPhysics-Spezifikation verlangt ein vollstaendiges Artefakt fuer {node_id}.",
                        policy.name
                    ),
                });
            }
            if !(has_node || has_art) {
                return;
            }
            if !has_art {
                violations.push(PolicyViolation {
                    node_id: node_id.into(),
                    code: "MULTIPHYSICS_INTEGRITY_INVALID".into(),
                    message_de: format!(
                        "Evidenzknoten '{node_id}' vorhanden, aber zugehoeriges MultiPhysics-Artefakt fehlt."
                    ),
                });
                return;
            }
            match cert_opt {
                None => {
                    violations.push(PolicyViolation {
                        node_id: node_id.into(),
                        code: "MULTIPHYSICS_INTEGRITY_INVALID".into(),
                        message_de: format!(
                            "MultiPhysicsIntegrityCertificate fehlt im gespeicherten Artefakt '{node_id}'."
                        ),
                    });
                }
                Some(cert) => {
                    if cert.schema_version < crate::fem::MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION {
                        violations.push(PolicyViolation {
                            node_id: node_id.into(),
                            code: "MULTIPHYSICS_LEGACY_CERT_UNSUPPORTED".into(),
                            message_de: format!(
                                "Veraltetes MultiPhysicsIntegrityCertificate Schema v{} abgelehnt (erforderlich >= v{}).",
                                cert.schema_version,
                                crate::fem::MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION
                            ),
                        });
                    }
                    if !cert.release_binding_supported
                        || !cert.solver_kind.release_binding_supported()
                    {
                        violations.push(PolicyViolation {
                            node_id: node_id.into(),
                            code: crate::fem::MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE.into(),
                            message_de: format!(
                                "Solver {:?} im Artefakt '{node_id}' ist nicht freigabefaehig (ExploratoryNotReleaseBound).",
                                cert.solver_kind
                            ),
                        });
                    }
                    if cert.solver_kind != expected_kind {
                        violations.push(PolicyViolation {
                            node_id: node_id.into(),
                            code: "MULTIPHYSICS_SOLVER_KIND_MISMATCH".into(),
                            message_de: format!(
                                "Cross-Kind-Swap erkannt in '{node_id}': Zertifikat={:?}, erwartet={:?}.",
                                cert.solver_kind, expected_kind
                            ),
                        });
                    }
                    if cert.validation_level > ValidationLevel::NumericalSimulation {
                        violations.push(PolicyViolation {
                            node_id: node_id.into(),
                            code: "MULTIPHYSICS_VALIDATION_LEVEL_FORGED".into(),
                            message_de: format!(
                                "Unzulaessige Selbst-Promotion validation_level={:?} im MultiPhysics-Zertifikat '{node_id}'.",
                                cert.validation_level
                            ),
                        });
                    }
                    if let Some(ref integ) = integ_opt {
                        if !integ.valid {
                            violations.push(PolicyViolation {
                                node_id: node_id.into(),
                                code: "MULTIPHYSICS_INTEGRITY_INVALID".into(),
                                message_de: format!(
                                    "MultiPhysics-Zertifikats-/Payload-Pruefung fehlgeschlagen: {}",
                                    integ.errors.join(" | ")
                                ),
                            });
                        }
                    }
                    if graph.fem_brep_solid_sha256.is_empty()
                        || graph.fem_geometry_sha256.is_empty()
                        || graph.fem_material_sha256.is_empty()
                        || graph.fem_tnp_registry_sha256.is_empty()
                        || cert.model_hash.is_none()
                    {
                        violations.push(PolicyViolation {
                            node_id: node_id.into(),
                            code: "MULTIPHYSICS_MODEL_BINDING_MISSING".into(),
                            message_de: format!(
                                "Unvollstaendige oder fehlende Pre-Solve-Modellbindung fuer '{node_id}'."
                            ),
                        });
                    } else {
                        if cert.model_hash.as_deref() != Some(graph.model_hash.as_str())
                            || art_model_hash.is_some_and(|mh| mh != &graph.model_hash)
                            || graph
                                .nodes
                                .get(node_id)
                                .is_some_and(|n| n.model_hash != graph.model_hash)
                        {
                            violations.push(PolicyViolation {
                                node_id: node_id.into(),
                                code: "MULTIPHYSICS_MODEL_BINDING_MISMATCH".into(),
                                message_de: format!(
                                    "MultiPhysics-Zertifikat '{node_id}' gehoert zu einer anderen Dokument-/Modellrevision."
                                ),
                            });
                        }
                        if cert.brep_solid_sha256 != graph.fem_brep_solid_sha256 {
                            violations.push(PolicyViolation {
                                node_id: node_id.into(),
                                code: "MULTIPHYSICS_BREP_SOLID_BINDING_MISMATCH".into(),
                                message_de: format!(
                                    "B-Rep-Solid-Fingerprint in '{node_id}' stimmt nicht mit dem aktiven OCCT-Solid ueberein."
                                ),
                            });
                        }
                        if cert.geometry_mesh_sha256 != graph.fem_geometry_sha256 {
                            violations.push(PolicyViolation {
                                node_id: node_id.into(),
                                code: "MULTIPHYSICS_GEOMETRY_BINDING_MISMATCH".into(),
                                message_de: format!(
                                    "Geometrie-/Mesh-Fingerprint in '{node_id}' stimmt nicht mit der aktiven Modellgeometrie ueberein."
                                ),
                            });
                        }
                        if cert.material_fingerprint_sha256 != graph.fem_material_sha256 {
                            violations.push(PolicyViolation {
                                node_id: node_id.into(),
                                code: "MULTIPHYSICS_MATERIAL_BINDING_MISMATCH".into(),
                                message_de: format!(
                                    "Werkstoff-Fingerprint in '{node_id}' stimmt nicht mit PartDocument.material ueberein."
                                ),
                            });
                        }
                        if cert.tnp_registry_sha256 != graph.fem_tnp_registry_sha256 {
                            violations.push(PolicyViolation {
                                node_id: node_id.into(),
                                code: "MULTIPHYSICS_TNP_BINDING_MISMATCH".into(),
                                message_de: format!(
                                    "TNP-Registry-Fingerprint in '{node_id}' stimmt nicht mit dem aktiven Rebuild ueberein."
                                ),
                            });
                        }
                    }
                    if !expected_cfg_present || expected_cfg_sha.is_empty() {
                        violations.push(PolicyViolation {
                            node_id: node_id.into(),
                            code: "MULTIPHYSICS_CONFIG_BINDING_MISSING".into(),
                            message_de: format!(
                                "Autoritative erwartete MultiPhysics-Konfiguration fehlt fuer '{node_id}'."
                            ),
                        });
                    } else if cert.physics_config_sha256 != expected_cfg_sha {
                        violations.push(PolicyViolation {
                            node_id: node_id.into(),
                            code: "MULTIPHYSICS_CONFIG_BINDING_MISMATCH".into(),
                            message_de: format!(
                                "physics_config_sha256 in '{node_id}' stimmt nicht mit der autoritativen erwarteten Konfiguration ueberein."
                            ),
                        });
                    }
                    if cert.discrete_volume_mesh_sha256.is_none()
                        || cert.discrete_bc_sha256.is_none()
                    {
                        violations.push(PolicyViolation {
                            node_id: node_id.into(),
                            code: "MULTIPHYSICS_DISCRETE_BINDING_MISSING".into(),
                            message_de: format!(
                                "Diskrete Volumennetz- oder BC-Hashes fehlen im MultiPhysics-Zertifikat '{node_id}'."
                            ),
                        });
                    }
                    let is_release_grade_fem_policy = policy.forbid_voxel_fem_fallback
                        || policy.require_verified_fem
                        || policy.require_verified_thermal_fem
                        || policy.require_verified_thermomechanical_fem
                        || policy.require_verified_modal_fem
                        || policy.require_verified_buckling_fem
                        || policy.require_verified_elastoplastic_fem
                        || policy.require_verified_contact_fem
                        || policy.require_verified_nlgeom_fem
                        || policy.require_signed_certificate
                        || policy.require_calibrated_physical_certificates
                        || policy.require_lab_signed_certificates
                        || policy.min_validation_level >= ValidationLevel::IndependentlyBenchmarked;
                    if is_release_grade_fem_policy
                        && cert.provenance_trust
                            != Some(hainbuch_kernel::MeshProvenanceTrust::AuthoritativeCoupled)
                    {
                        violations.push(PolicyViolation {
                            node_id: node_id.into(),
                            code: crate::fem::FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE
                                .into(),
                            message_de: format!(
                                "B-Rep-zu-Mesh-Provenienz ({:?}) auf '{node_id}' ist fuer freigaberelevante Policy '{}' nicht freigabefaehig — kryptografisch gekoppelte AuthoritativeCoupled-Tessellierung erforderlich.",
                                cert.provenance_trust, policy.name
                            ),
                        });
                    }
                }
            }
            if let Some(Err(num_errs)) = num_invariants_opt {
                violations.push(PolicyViolation {
                    node_id: node_id.into(),
                    code: "MULTIPHYSICS_NUMERICAL_VERIFICATION_FAILED".into(),
                    message_de: format!(
                        "Interne numerische MultiPhysics-Verifikation (Pillar 2) fuer '{node_id}' fehlgeschlagen: {}",
                        num_errs.join(" | ")
                    ),
                });
            }
            if let Some(mesher_str) = mesher_for_voxel_check {
                let fidelity = compute::classify_fem_mesher(mesher_str);
                let is_release_grade = policy.forbid_voxel_fem_fallback
                    || policy.min_validation_level >= ValidationLevel::IndependentlyBenchmarked;
                let phys_ok = graph
                    .nodes
                    .get(node_id)
                    .is_some_and(|n| n.validation == ValidationLevel::PhysicallyValidated);
                if is_release_grade && fidelity.is_voxel_or_unverified_fallback() && !phys_ok {
                    violations.push(PolicyViolation {
                        node_id: node_id.into(),
                        code: "FEM_VOXEL_FALLBACK_DISALLOWED".into(),
                        message_de: format!(
                            "Nicht-konformes Voxel-Ersatznetz ('{mesher_str}') auf '{node_id}' ist fuer freigaberelevante Policy '{}' ohne externe physische Validierung gesperrt.",
                            policy.name
                        ),
                    });
                }
            }
        }

        audit_multiphysics_artifact(
            self,
            policy,
            NODE_THERMAL_FEM,
            crate::fem::MultiPhysicsSolverKind::Thermal,
            has_thermal_node,
            has_thermal_art,
            thermal_required,
            self.artifacts.thermal_fem.as_ref().map(|a| &a.model_hash),
            self.artifacts
                .thermal_fem
                .as_ref()
                .and_then(|a| a.result.integrity.as_ref()),
            self.artifacts
                .thermal_fem
                .as_ref()
                .map(|a| a.result.verify_integrity_detailed()),
            self.artifacts
                .thermal_fem
                .as_ref()
                .map(|a| a.result.verify_numerical_invariants()),
            self.expected_thermal_fem_config.is_some(),
            &self.expected_thermal_fem_config_sha256,
            None,
            &mut violations,
        );
        audit_multiphysics_artifact(
            self,
            policy,
            NODE_THERMOMECHANICAL_FEM,
            crate::fem::MultiPhysicsSolverKind::ThermoMechanical,
            has_tm_node,
            has_tm_art,
            tm_required,
            self.artifacts
                .thermomechanical_fem
                .as_ref()
                .map(|a| &a.model_hash),
            self.artifacts
                .thermomechanical_fem
                .as_ref()
                .and_then(|a| a.result.integrity.as_ref()),
            self.artifacts
                .thermomechanical_fem
                .as_ref()
                .map(|a| a.result.verify_integrity_detailed()),
            self.artifacts
                .thermomechanical_fem
                .as_ref()
                .map(|a| a.result.verify_numerical_invariants()),
            self.expected_thermomechanical_fem_config.is_some(),
            &self.expected_thermomechanical_fem_config_sha256,
            None,
            &mut violations,
        );
        audit_multiphysics_artifact(
            self,
            policy,
            NODE_MODAL_FEM,
            crate::fem::MultiPhysicsSolverKind::Modal,
            has_modal_node,
            has_modal_art,
            modal_required,
            self.artifacts.modal_fem.as_ref().map(|a| &a.model_hash),
            self.artifacts
                .modal_fem
                .as_ref()
                .and_then(|a| a.result.integrity.as_ref()),
            self.artifacts
                .modal_fem
                .as_ref()
                .map(|a| a.result.verify_integrity_detailed()),
            self.artifacts
                .modal_fem
                .as_ref()
                .map(|a| a.result.verify_numerical_invariants()),
            self.expected_modal_fem_config.is_some(),
            &self.expected_modal_fem_config_sha256,
            self.artifacts
                .modal_fem
                .as_ref()
                .map(|a| a.result.mesher_used.as_str()),
            &mut violations,
        );
        // Defense-in-depth C19B3 modal convergence & release-bindability gate on NODE_MODAL_FEM
        if let Some(ref modal_art) = self.artifacts.modal_fem {
            let m = &modal_art.result;
            let modal_fidelity = compute::classify_fem_mesher(&m.mesher_used);
            if !m.numerical_eigen_converged
                || m.overall_verdict == crate::verify::OverallEngineeringVerdict::Fail
            {
                violations.push(PolicyViolation {
                    node_id: NODE_MODAL_FEM.into(),
                    code: "MODAL_EIGEN_NOT_CONVERGED".into(),
                    message_de: format!(
                        "Modal-Eigenwertloesung nicht konvergiert oder FAIL (numerical_eigen_converged={}, overall_verdict={:?}).",
                        m.numerical_eigen_converged, m.overall_verdict
                    ),
                });
            } else if m.overall_verdict == crate::verify::OverallEngineeringVerdict::ReleaseBlocked
                || m.convergence.status == crate::fem::ModalConvergenceStatus::MultiMeshUnconverged
                || (m.convergence.status
                    == crate::fem::ModalConvergenceStatus::SingleMeshUnverified
                    && modal_fidelity.is_voxel_or_unverified_fallback())
            {
                violations.push(PolicyViolation {
                    node_id: NODE_MODAL_FEM.into(),
                    code: "MODAL_CONVERGENCE_UNVERIFIED".into(),
                    message_de: format!(
                        "Modal-Netzkonvergenz nicht bestanden (status={:?}, mesher='{}', release_bindable={}) — Freigabe fail-closed blockiert.",
                        m.convergence.status, m.mesher_used, m.release_bindable
                    ),
                });
            } else {
                let is_release_grade_modal = policy.forbid_voxel_fem_fallback
                    || policy.min_validation_level >= ValidationLevel::IndependentlyBenchmarked
                    || policy.require_signed_certificate
                    || policy
                        .per_node_min_level
                        .get(NODE_MODAL_FEM)
                        .is_some_and(|&l| l >= ValidationLevel::IndependentlyBenchmarked);
                if is_release_grade_modal
                    && (!m.release_bindable
                        || m.convergence.status
                            != crate::fem::ModalConvergenceStatus::MultiMeshConvergedWithModeTracking
                        || !m.convergence.converged
                        || m.overall_verdict != crate::verify::OverallEngineeringVerdict::Pass)
                {
                    violations.push(PolicyViolation {
                        node_id: NODE_MODAL_FEM.into(),
                        code: "MODAL_CONVERGENCE_UNVERIFIED".into(),
                        message_de: format!(
                            "Einzelnetz-/unverifizierte Modalanalyse (status={:?}, converged={}, release_bindable={}, overall={:?}) ist fuer freigaberelevante Policy '{}' fail-closed gesperrt — Multi-Mesh-Konvergenz mit MAC-Mode-Tracking erforderlich.",
                            m.convergence.status,
                            m.convergence.converged,
                            m.release_bindable,
                            m.overall_verdict,
                            policy.name
                        ),
                    });
                }
            }
        }
        audit_multiphysics_artifact(
            self,
            policy,
            NODE_BUCKLING_FEM,
            crate::fem::MultiPhysicsSolverKind::Buckling,
            has_buckling_node,
            has_buckling_art,
            buckling_required,
            self.artifacts.buckling_fem.as_ref().map(|a| &a.model_hash),
            self.artifacts
                .buckling_fem
                .as_ref()
                .and_then(|a| a.result.integrity.as_ref()),
            self.artifacts
                .buckling_fem
                .as_ref()
                .map(|a| a.result.verify_integrity_detailed()),
            self.artifacts
                .buckling_fem
                .as_ref()
                .map(|a| a.result.verify_numerical_invariants()),
            self.expected_buckling_fem_config.is_some(),
            &self.expected_buckling_fem_config_sha256,
            None,
            &mut violations,
        );
        audit_multiphysics_artifact(
            self,
            policy,
            NODE_ELASTOPLASTIC_FEM,
            crate::fem::MultiPhysicsSolverKind::Elastoplastic,
            has_ep_node,
            has_ep_art,
            ep_required,
            self.artifacts
                .elastoplastic_fem
                .as_ref()
                .map(|a| &a.model_hash),
            self.artifacts
                .elastoplastic_fem
                .as_ref()
                .and_then(|a| a.result.integrity.as_deref()),
            self.artifacts
                .elastoplastic_fem
                .as_ref()
                .map(|a| a.result.verify_integrity_detailed()),
            self.artifacts
                .elastoplastic_fem
                .as_ref()
                .map(|a| a.result.verify_numerical_invariants()),
            self.expected_elastoplastic_fem_config.is_some(),
            &self.expected_elastoplastic_fem_config_sha256,
            None,
            &mut violations,
        );
        if self.artifacts.contact_fem.is_some() && self.artifacts.nbody_contact_fem.is_some() {
            violations.push(PolicyViolation {
                node_id: NODE_CONTACT_FEM.into(),
                code: "MULTIPHYSICS_INTEGRITY_INVALID".into(),
                message_de: "Mehrdeutiger Contact-Artefaktzustand: contact_fem und nbody_contact_fem duerfen nicht gleichzeitig belegt sein.".into(),
            });
        }
        let (contact_art_mh, contact_cert, contact_integ, contact_num) =
            if let Some(ref a) = self.artifacts.contact_fem {
                (
                    Some(&a.model_hash),
                    a.result.integrity.as_deref(),
                    Some(a.result.verify_integrity_detailed()),
                    Some(a.result.verify_numerical_invariants()),
                )
            } else if let Some(ref a) = self.artifacts.nbody_contact_fem {
                (
                    Some(&a.model_hash),
                    a.result.integrity.as_deref(),
                    Some(a.result.verify_integrity_detailed()),
                    Some(a.result.verify_numerical_invariants()),
                )
            } else {
                (None, None, None, None)
            };
        audit_multiphysics_artifact(
            self,
            policy,
            NODE_CONTACT_FEM,
            crate::fem::MultiPhysicsSolverKind::MultibodyContact,
            has_contact_node,
            has_contact_art,
            contact_required,
            contact_art_mh,
            contact_cert,
            contact_integ,
            contact_num,
            self.expected_contact_fem_config.is_some(),
            &self.expected_contact_fem_config_sha256,
            None,
            &mut violations,
        );
        audit_multiphysics_artifact(
            self,
            policy,
            NODE_NLGEOM_FEM,
            crate::fem::MultiPhysicsSolverKind::Nlgeom,
            has_nlgeom_node,
            has_nlgeom_art,
            nlgeom_required,
            self.artifacts.nlgeom_fem.as_ref().map(|a| &a.model_hash),
            self.artifacts
                .nlgeom_fem
                .as_ref()
                .and_then(|a| a.result.integrity.as_deref()),
            self.artifacts
                .nlgeom_fem
                .as_ref()
                .map(|a| a.result.verify_integrity_detailed()),
            self.artifacts
                .nlgeom_fem
                .as_ref()
                .map(|a| a.result.verify_numerical_invariants()),
            self.expected_nlgeom_fem_config.is_some(),
            &self.expected_nlgeom_fem_config_sha256,
            None,
            &mut violations,
        );

        let compliant = violations.is_empty();
        let summary_de = if compliant {
            format!(
                "POLICY PASS '{}': Alle {} Evidenzknoten erfuellen Freigabestufe {:?}, Zertifikat integer.",
                policy.name,
                analysis_ids.len(),
                lowest_level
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

    fn build_test_sym_chuck_doc() -> (PartDocument, RebuildOutput) {
        let sym_params = crate::workholding::WorkholdingCandidateParams {
            candidate_id: "FEM-EVID-01".into(),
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
        let build = doc.rebuild(0.25);
        (doc, build)
    }

    #[test]
    fn repro_fem_stress_uncertainty_guard_band_and_voxel_release_gate() {
        let (doc, build) = build_test_sym_chuck_doc();
        let sc = EngineeringScenario::default();
        let ctx = crate::job::JobContext::new();

        let voxel_cfg = crate::fem::FemConfig {
            material: doc.material,
            mesher: crate::fem::FemMesherKind::VoxelHex8,
            grid_resolution: 6,
            fixed_side: crate::fem::BoundarySide::BottomY,
            load_side: crate::fem::BoundarySide::TopY,
            force_n: [0.0, 0.0, -25_000.0],
            ..Default::default()
        };
        let fem_res = crate::fem::run_fem_analysis_for_document(&doc, &build, &voxel_cfg, &ctx)
            .expect("document-bound VoxelHex8 solve");
        assert_eq!(fem_res.status, crate::fem::FemStatus::Valid);
        assert!(fem_res.max_von_mises_mpa > 0.0);
        assert!(fem_res.min_safety_factor > 1.5);

        // 1. Marginal safety factor (nominal SF is only 1% above min_required_sf):
        //    Honest VoxelHex8 discretization uncertainty MUST be >= 40% (not bogus 2%)
        //    and guard-banded SF MUST fail instead of silently passing!
        let marginal_min_sf = fem_res.min_safety_factor / 1.01;
        let mut g_marginal = EngineeringEvidenceGraph::build(&doc, &build, &sc);
        g_marginal
            .attach_fem_evidence(&doc, &build, &fem_res, &voxel_cfg, marginal_min_sf)
            .expect("attach marginal VoxelHex8 FEM");
        let fem_node = &g_marginal.nodes[NODE_STRUCTURAL_FEM];
        let u_mpa = fem_node
            .uncertainty
            .model_uncertainty
            .expect("FEM model stress uncertainty must be quantified");
        let rel_u = u_mpa / fem_res.max_von_mises_mpa;
        assert!(
            rel_u >= 0.40,
            "Unverified coarse VoxelHex8 stress uncertainty must be >= 40% (got {:.2}%)",
            rel_u * 100.0
        );
        assert_eq!(
            fem_node.verdict,
            VerificationVerdict::Fail,
            "Marginal nominal SF ({:.3} vs {:.3}) MUST fail once guard-banded by stress uncertainty (+/-{:.2} MPa)",
            fem_res.min_safety_factor,
            marginal_min_sf,
            u_mpa
        );
        assert!(
            !g_marginal.release_allowed,
            "Guard-banded FEM failure must block release_allowed"
        );

        // 2. Generous safety factor on unverified VoxelHex8 MUST still be rejected by release-grade
        //    policies (industrial_release), even when nominal & guard-banded SF >= 1.5!
        let mut g_voxel = EngineeringEvidenceGraph::build(&doc, &build, &sc);
        g_voxel
            .attach_fem_evidence(&doc, &build, &fem_res, &voxel_cfg, 1.5)
            .expect("attach VoxelHex8 FEM for concept screening");
        let concept_dec = g_voxel.evaluate_release(&ValidationPolicy::concept_design());
        assert!(
            concept_dec.release_allowed,
            "High-margin VoxelHex8 concept screening should still pass concept_design: {:?}",
            concept_dec.policy_report.violations
        );
        let ind_dec = g_voxel.evaluate_release(&ValidationPolicy::industrial_release());
        assert!(
            !ind_dec.release_allowed,
            "Unverified VoxelHex8 MUST NEVER pass release-grade industrial_release"
        );
        assert!(
            ind_dec
                .policy_report
                .violations
                .iter()
                .any(|v| v.node_id == NODE_STRUCTURAL_FEM
                    && v.code == "FEM_VOXEL_FALLBACK_DISALLOWED"),
            "Expected FEM_VOXEL_FALLBACK_DISALLOWED on industrial_release, got: {:?}",
            ind_dec.policy_report.violations
        );
    }

    #[test]
    fn repro_fem_node_policy_enforcement_level_uncertainty_lab_sig_and_history() {
        let (doc, build) = build_test_sym_chuck_doc();
        let sc = EngineeringScenario {
            manufacturer_spec: Some(
                ManufacturerSpecBinding::from_verified_source_bytes(
                    b"SYNTHETIC-TEST-FIXTURE: evidence-mod-repro-fem-policy",
                    "synthetic_fem_policy_fixture.txt",
                    crate::engineering::ManufacturerSpecDraft {
                        manufacturer: "HAINBUCH GmbH".into(),
                        product_family: "TOPlus".into(),
                        product_code: "TOPlus-mini-65".into(),
                        product_revision: "Rev.2026".into(),
                        datasheet_ref: "DS-TOPLUS-65-2026".into(),
                        source_media_type: "text/plain".into(),
                        source_units: "SI (mm, N, rpm)".into(),
                        verified_by: "synthetic-unit-test".into(),
                        verified_date_iso: "2026-12-28".into(),
                        max_rpm: Rpm(8_000.0),
                        max_axial_draw_force_n: crate::engineering::ForceN(55_000.0),
                        max_clamping_force_n: Some(crate::engineering::ForceN(180_000.0)),
                        min_workpiece_od_mm: Some(crate::engineering::LengthMm(4.0)),
                        max_workpiece_od_mm: Some(crate::engineering::LengthMm(65.0)),
                    },
                )
                .expect("synthetic verified fixture"),
            ),
            ..EngineeringScenario::default()
        };
        let ctx = crate::job::JobContext::new();
        let tet10_cfg = crate::fem::FemConfig {
            material: doc.material,
            mesher: crate::fem::FemMesherKind::ConformalTet10Gmsh,
            grid_resolution: 6,
            fixed_side: crate::fem::BoundarySide::BottomY,
            load_side: crate::fem::BoundarySide::TopY,
            force_n: [0.0, 0.0, -25_000.0],
            ..Default::default()
        };
        let fem_res = crate::fem::run_fem_analysis_for_document(&doc, &build, &tet10_cfg, &ctx)
            .expect("document-bound ConformalTet10 solve");
        assert_eq!(fem_res.status, crate::fem::FemStatus::Valid);

        let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &sc);
        graph
            .attach_fem_evidence(&doc, &build, &fem_res, &tet10_cfg, 1.5)
            .expect("attach ConformalTet10 FEM");

        // 1. industrial_release MUST enforce min_validation_level (IndependentlyBenchmarked) on NODE_STRUCTURAL_FEM
        //    and track lowest_validation_level <= NumericalSimulation!
        let mut ind_pol = ValidationPolicy::industrial_release();
        ind_pol.per_node_min_level.clear();
        let ind_rep = graph.evaluate_policy(&ind_pol);
        assert!(!ind_rep.compliant);
        assert!(
            ind_rep
                .violations
                .iter()
                .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "VALIDATION_LEVEL_TOO_LOW"),
            "industrial_release must enforce min_validation_level on NODE_STRUCTURAL_FEM: {:?}",
            ind_rep.violations
        );
        assert!(
            ind_rep.lowest_validation_level <= ValidationLevel::NumericalSimulation,
            "lowest_validation_level must track NODE_STRUCTURAL_FEM (got {:?})",
            ind_rep.lowest_validation_level
        );

        // 2. Uncertainty caps (max_node_uncertainty, max_model_uncertainty, max_measurement_uncertainty)
        //    MUST be enforced on NODE_STRUCTURAL_FEM!
        let mut pol_u = ValidationPolicy::concept_design();
        pol_u
            .max_node_uncertainty
            .insert(NODE_STRUCTURAL_FEM.into(), 1e-6);
        pol_u
            .max_model_uncertainty
            .insert(NODE_STRUCTURAL_FEM.into(), 1e-6);
        pol_u
            .max_measurement_uncertainty
            .insert(NODE_STRUCTURAL_FEM.into(), 5.0);
        let rep_u = graph.evaluate_policy(&pol_u);
        assert!(!rep_u.compliant);
        assert!(rep_u
            .violations
            .iter()
            .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "UNCERTAINTY_EXCEEDED"));
        assert!(rep_u
            .violations
            .iter()
            .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "MODEL_UNCERTAINTY_EXCEEDED"));
        assert!(rep_u.violations.iter().any(
            |v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "MEASUREMENT_UNCERTAINTY_MISSING"
        ));

        // 3. Physical FAIL on NODE_STRUCTURAL_FEM followed by PASS on same input_hash -> PHYSICAL_TEST_CONFLICT!
        let mut g_conflict = graph.clone();
        g_conflict
            .record_physical_validation(
                NODE_STRUCTURAL_FEM,
                "STRAIN-FAIL-01",
                Some(2.0),
                Some("MPa"),
                false,
            )
            .expect("record physical FAIL on FEM");
        assert!(
            !g_conflict.release_allowed,
            "Physical FAIL on NODE_STRUCTURAL_FEM must immediately block release_allowed"
        );
        g_conflict
            .record_physical_validation(
                NODE_STRUCTURAL_FEM,
                "STRAIN-PASS-02",
                Some(2.0),
                Some("MPa"),
                true,
            )
            .expect("record conflicting PASS on FEM");
        let rep_conflict = g_conflict.evaluate_policy(&ValidationPolicy::concept_design());
        assert!(!rep_conflict.compliant);
        assert!(
            rep_conflict
                .violations
                .iter()
                .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "PHYSICAL_TEST_CONFLICT"),
            "Expected PHYSICAL_TEST_CONFLICT on NODE_STRUCTURAL_FEM: {:?}",
            rep_conflict.violations
        );

        // 4. Tampered physical_validation_history hash chain on NODE_STRUCTURAL_FEM -> PHYSICAL_HISTORY_TAMPERED!
        let mut g_tamper_hist = g_conflict.clone();
        if let Some(fem_node) = g_tamper_hist.nodes.get_mut(NODE_STRUCTURAL_FEM) {
            if let Some(rec) = fem_node.physical_validation_history.get_mut(1) {
                rec.prev_record_sha256 = Some("0".repeat(64));
            }
        }
        g_tamper_hist.recompute_certificate();
        let rep_hist = g_tamper_hist.evaluate_policy(&ValidationPolicy::concept_design());
        assert!(
            rep_hist
                .violations
                .iter()
                .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "PHYSICAL_HISTORY_TAMPERED"),
            "Expected PHYSICAL_HISTORY_TAMPERED on NODE_STRUCTURAL_FEM: {:?}",
            rep_hist.violations
        );

        // 5. Accredited lab-signed certificate enforcement & expiry check on NODE_STRUCTURAL_FEM!
        let mut lab_reg = TrustedCalibrationLabRegistry::new();
        let dakks_lab = TrustedCalibrationLab {
            lab_key_id: "DAKKS-FEM-01".into(),
            lab_name: "MPA Stuttgart Test Lab".into(),
            accreditation_body: "DAkkS".into(),
            accreditation_number: "D-PL-11027-01-00".into(),
            valid_until_iso: "2028-12-31".into(),
            active: true,
            hmac_secret_key: b"mpa-stuttgart-dakks-secret-key-2026".to_vec(),
        };
        lab_reg
            .register_lab(dakks_lab.clone())
            .expect("register lab");
        let qa_key = b"hainbuch-fem-qa-release-signing-key-2026";

        let mk_cert = |inst: &str, std_ref: &str, v1: f64, v2: f64, u_k2: f64, unit: &str| {
            PhysicalCalibrationCertificate {
                instrument_id: inst.into(),
                calibration_certificate_id: format!("CERT-{inst}-2026"),
                calibration_valid_until_iso: "2027-12-31".into(),
                test_date_iso: "2026-12-20".into(),
                standard_ref: std_ref.into(),
                ambient_temp_c: Some(20.0),
                samples: vec![
                    PhysicalMeasuredSample {
                        label: "S1".into(),
                        measured_value: v1,
                        unit: unit.into(),
                        nominal_or_limit: None,
                    },
                    PhysicalMeasuredSample {
                        label: "S2".into(),
                        measured_value: v2,
                        unit: unit.into(),
                        nominal_or_limit: None,
                    },
                ],
                sample_mean: None,
                sample_std_dev: None,
                instrument_uncertainty_k2: u_k2,
                uncertainty_unit: unit.into(),
                accreditation_body: None,
                accreditation_number: None,
                raw_certificate_sha256: None,
                lab_signature_key_id: None,
                lab_signature_hmac_sha256: None,
            }
        };

        let mut c_clamp = mk_cert("TESTIT-PRO", "DIN 6386", 68_420.0, 68_480.0, 110.0, "N");
        let mut c_bal = mk_cert("SCHENCK-CAB", "ISO 21940-11", 0.41, 0.43, 0.04, "mm/s");
        let mut c_cmm = mk_cert("ZEISS-PRISMO", "ISO 10360-2", 2.1, 2.3, 0.6, "um");
        let mut c_fem = mk_cert("HBM-QUANTUMX", "VDI/VDE 2635", 18.2, 18.6, 1.2, "MPa");
        c_clamp
            .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:CLAMP"))
            .expect("sign clamp");
        c_bal
            .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:BAL"))
            .expect("sign bal");
        c_cmm
            .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:CMM"))
            .expect("sign cmm");

        // Self-declared (unsigned!) FEM cert MUST fail accredited_lab_signed_release()!
        let mut g_unsigned_fem = graph.clone();
        g_unsigned_fem
            .record_calibrated_physical_validation(
                NODE_CLAMPING,
                "LAB-CLAMP",
                c_clamp.clone(),
                true,
            )
            .expect("clamp");
        g_unsigned_fem
            .record_calibrated_physical_validation(NODE_BALANCING, "LAB-BAL", c_bal.clone(), true)
            .expect("bal");
        g_unsigned_fem
            .record_calibrated_physical_validation(NODE_MONTE_CARLO, "LAB-CMM", c_cmm.clone(), true)
            .expect("cmm");
        g_unsigned_fem
            .record_calibrated_physical_validation(
                NODE_STRUCTURAL_FEM,
                "SELF-FEM",
                c_fem.clone(),
                true,
            )
            .expect("self fem");
        g_unsigned_fem
            .sign_certificate_hmac("QA-01", qa_key)
            .expect("sign");
        let lab_pol = ValidationPolicy::accredited_lab_signed_release();
        let dec_unsigned =
            g_unsigned_fem.evaluate_release_with_registries(&lab_pol, Some(qa_key), Some(&lab_reg));
        assert!(
            !dec_unsigned.release_allowed,
            "Unsigned calibration certificate on NODE_STRUCTURAL_FEM MUST fail accredited_lab_signed_release"
        );
        assert!(
            dec_unsigned
                .policy_report
                .violations
                .iter()
                .any(|v| v.node_id == NODE_STRUCTURAL_FEM
                    && v.code == "CALIBRATION_LAB_SIGNATURE_MISSING"),
            "Expected CALIBRATION_LAB_SIGNATURE_MISSING on NODE_STRUCTURAL_FEM: {:?}",
            dec_unsigned.policy_report.violations
        );

        // Expired calibration certificate on NODE_STRUCTURAL_FEM -> CALIBRATION_CERTIFICATE_INVALID!
        let mut g_expired_fem = g_unsigned_fem.clone();
        if let Some(pv) = g_expired_fem
            .nodes
            .get_mut(NODE_STRUCTURAL_FEM)
            .and_then(|n| n.physical_validation.as_mut())
        {
            if let Some(ref mut cert) = pv.calibration {
                cert.calibration_valid_until_iso = "2025-01-01".into();
            }
        }
        g_expired_fem.recompute_certificate();
        let rep_expired = g_expired_fem.evaluate_policy(&ValidationPolicy::concept_design());
        assert!(
            rep_expired
                .violations
                .iter()
                .any(|v| v.node_id == NODE_STRUCTURAL_FEM
                    && v.code == "CALIBRATION_CERTIFICATE_INVALID"),
            "Expired calibration cert on NODE_STRUCTURAL_FEM must fail: {:?}",
            rep_expired.violations
        );

        // Properly DAkkS lab-signed conformal Tet10 FEM cert -> PASSES accredited_lab_signed_release()!
        c_fem
            .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:FEM"))
            .expect("sign fem");
        let mut g_signed = graph.clone();
        g_signed
            .record_calibrated_physical_validation(NODE_CLAMPING, "LAB-CLAMP", c_clamp, true)
            .expect("clamp");
        g_signed
            .record_calibrated_physical_validation(NODE_BALANCING, "LAB-BAL", c_bal, true)
            .expect("bal");
        g_signed
            .record_calibrated_physical_validation(NODE_MONTE_CARLO, "LAB-CMM", c_cmm, true)
            .expect("cmm");
        g_signed
            .record_calibrated_physical_validation(NODE_STRUCTURAL_FEM, "LAB-FEM", c_fem, true)
            .expect("lab fem");
        g_signed
            .sign_certificate_hmac("QA-01", qa_key)
            .expect("sign");
        let mut lab_pol_req = lab_pol;
        lab_pol_req.require_verified_fem = true;
        let dec_signed =
            g_signed.evaluate_release_with_registries(&lab_pol_req, Some(qa_key), Some(&lab_reg));
        assert!(
            dec_signed.release_allowed,
            "Conformal Tet10 FEM + DAkkS lab signature MUST pass accredited_lab_signed_release: {:?}",
            dec_signed.policy_report.violations
        );
    }

    #[test]
    fn repro_document_model_hash_fails_closed_without_silent_empty_fallback() {
        let (doc, mut build) = build_test_sym_chuck_doc();
        let sc = EngineeringScenario::default();

        // Valid build produces identical digest between try_* and compat wrapper
        let ok_try =
            try_compute_document_model_hash(&doc, &build).expect("valid build hash must succeed");
        let ok_compat = compute_document_model_hash(&doc, &build);
        assert_eq!(ok_try, ok_compat);

        // Corrupt mass_props with NaN so geometry fingerprinting fails
        build.mass_props.volume_mm3 = f64::NAN;
        assert!(
            try_compute_document_model_hash(&doc, &build).is_err(),
            "try_compute_document_model_hash MUST return Err on non-finite mass_props"
        );
        assert!(
            try_compute_document_model_hash_from_parts(
                &doc,
                build.geometry_stale,
                &build.blocked_feature_ids,
                build.solid.as_ref(),
                &build.mesh,
                &build.mass_props,
                &build.tnp_registry,
            )
            .is_err(),
            "try_compute_document_model_hash_from_parts MUST return Err without silent empty fallback"
        );

        // Compat wrapper must NOT collide a failing solid/geometry fingerprint with solid=None or another error
        let err_hash_with_solid = compute_document_model_hash_from_parts(
            &doc,
            build.geometry_stale,
            &build.blocked_feature_ids,
            build.solid.as_ref(),
            &build.mesh,
            &build.mass_props,
            &build.tnp_registry,
        );
        let err_hash_no_solid = compute_document_model_hash_from_parts(
            &doc,
            build.geometry_stale,
            &build.blocked_feature_ids,
            None,
            &build.mesh,
            &build.mass_props,
            &build.tnp_registry,
        );
        assert_ne!(err_hash_with_solid, ok_try);
        assert_ne!(err_hash_with_solid, err_hash_no_solid);

        let graph = EngineeringEvidenceGraph::build(&doc, &build, &sc);
        assert_eq!(
            graph.nodes[NODE_GEOMETRY].status,
            EvidenceStatus::SolverError,
            "Corrupt geometry fingerprint MUST mark NODE_GEOMETRY as SolverError instead of silent empty-hash fallback"
        );
        assert!(
            !graph.release_allowed,
            "Corrupt geometry fingerprint MUST block release_allowed"
        );
        let dec = graph.evaluate_release(&ValidationPolicy::concept_design());
        assert!(!dec.release_allowed);
        assert_eq!(dec.verdict, VerificationVerdict::SolverError);
        assert!(dec
            .policy_report
            .violations
            .iter()
            .any(|v| v.node_id == NODE_GEOMETRY && v.code == "SOLVER_ERROR_PRESERVED"));
    }

    #[test]
    fn fem_stress_uncertainty_scales_with_zz_fidelity_elements_jacobian_gci_and_rejects_inverted_or_bad_invariants(
    ) {
        let base_tet10 = crate::fem::FemResult {
            status: crate::fem::FemStatus::Valid,
            mesher_used: "Conformal Tet10 (Gmsh HXT order=2, clmax=4.0 mm)".into(),
            num_elements: 800,
            num_nodes: 1600,
            num_dofs: 4800,
            cg_iterations: 42,
            converged: true,
            numerical_solve_converged: true,
            youngs_modulus_mpa: 210_000.0,
            poissons_ratio: 0.3,
            yield_strength_mpa: 750.0,
            max_displacement_mm: 0.05,
            max_von_mises_mpa: 496.6887, // nominal SF = 750 / 496.6887 = 1.510
            min_safety_factor: 750.0 / 496.6887,
            strain_energy_mj: 12.5,
            reaction_force_n: [0.0, 0.0, 25_000.0],
            equilibrium_error_rel: 1e-12,
            reaction_moment_n_mm: [0.0, 0.0, 0.0],
            moment_equilibrium_error_rel: 1e-12,
            fallback_vertex_count: 0,
            vertex_von_mises_mpa: vec![496.6887_f32],
            vertex_displacements: vec![[0.0, 0.0, -0.05]],
            elapsed_ms: 50.0,
            meshing_ms: 20.0,
            solve_ms: 30.0,
            errors: Vec::new(),
            warnings: Vec::new(),
            quality: Some(crate::fem_direct::FemQualityReport {
                num_elements: 800,
                min_scaled_jacobian: 0.45,
                mean_scaled_jacobian: 0.78,
                max_aspect_ratio: 2.1,
                min_dihedral_deg: 35.0,
                inverted_elements: 0,
                degenerate_elements: 0,
                zz_stress_error_pct: 2.5,
                warnings: Vec::new(),
            }),
            integrity: None,
            physical_validity: crate::fem::FemPhysicalValidityAssessment {
                verdict: crate::fem::FemPhysicalValidityVerdict::ValidSmallStrainWithinYield,
                yield_exceeded: false,
                large_deformation_invalidates_linear_theory: false,
                mesh_quality_unverified: false,
                missing_or_invalid_assumptions: false,
                characteristic_length_mm: 100.0,
                min_bbox_span_mm: 50.0,
                max_displacement_to_char_len_ratio: 0.0005,
                max_displacement_to_min_span_ratio: 0.001,
                small_deformation_ratio_limit: crate::fem::LINEAR_SMALL_DEFORMATION_RATIO_LIMIT,
                reasons: Vec::new(),
            },
            overall_verdict: crate::verify::OverallEngineeringVerdict::Pass,
            safety_release_allowed: false,
        };

        // 1. Marginal SF=1.51 vs 1.50 on single-mesh Tet10 (unverified GCI):
        //    uncertainty >= 12% pushes sigma_upper >= 556 MPa -> SF_guard <= 1.35 < 1.50 -> Fail!
        let single_tet10 =
            compute::assess_fem_stress_uncertainty_and_verdict(&base_tet10, 1.50, None)
                .expect("valid single-mesh Tet10 assessment");
        assert!(
            single_tet10.total_stress_uncertainty_rel >= 0.12,
            "Unverified single-mesh Tet10 must carry >= 12% uncertainty (got {:.2}%)",
            single_tet10.total_stress_uncertainty_rel * 100.0
        );
        assert!(single_tet10.guard_banded_sf < 1.50);
        assert_eq!(single_tet10.verdict, VerificationVerdict::Fail);

        // 2. GCI-verified Tet10 carries lower uncertainty than unverified single-mesh Tet10
        let gci_tet10 =
            compute::assess_fem_stress_uncertainty_and_verdict(&base_tet10, 1.35, Some(true))
                .expect("valid GCI-verified Tet10 assessment");
        assert!(
            gci_tet10.total_stress_uncertainty_rel < single_tet10.total_stress_uncertainty_rel,
            "GCI-verified Tet10 ({:.2}%) should have strictly lower uncertainty than unverified ({:.2}%)",
            gci_tet10.total_stress_uncertainty_rel * 100.0,
            single_tet10.total_stress_uncertainty_rel * 100.0
        );
        assert_eq!(gci_tet10.verdict, VerificationVerdict::Pass);

        // 3. Failed GCI (Some(false)) blocks Pass (NotVerified) and adds conservative penalty
        let failed_gci =
            compute::assess_fem_stress_uncertainty_and_verdict(&base_tet10, 0.5, Some(false))
                .expect("failed GCI returns NotVerified");
        assert_eq!(failed_gci.verdict, VerificationVerdict::NotVerified);
        assert!(
            failed_gci.total_stress_uncertainty_rel > single_tet10.total_stress_uncertainty_rel
        );

        // 4. Coarse 20-element Tet4 with eq=1e-12 MUST carry substantial conservative uncertainty (> 50%)
        //    and push sigma_upper OVER yield (SF_guard < 1.0 -> Fail)!
        let mut coarse_tet4 = base_tet10.clone();
        coarse_tet4.mesher_used = "Conformal Tet4 (Gmsh HXT, clmax=18.0 mm)".into();
        coarse_tet4.num_elements = 20;
        if let Some(ref mut q) = coarse_tet4.quality {
            q.num_elements = 20;
            q.zz_stress_error_pct = 24.0;
        }
        let a_tet4 = compute::assess_fem_stress_uncertainty_and_verdict(&coarse_tet4, 1.50, None)
            .expect("coarse Tet4 assessment");
        assert!(
            a_tet4.total_stress_uncertainty_rel >= 0.50,
            "Coarse 20-elem Tet4 with 24% ZZ error must have >= 50% uncertainty (got {:.2}%)",
            a_tet4.total_stress_uncertainty_rel * 100.0
        );
        assert!(
            a_tet4.sigma_upper_mpa > coarse_tet4.yield_strength_mpa,
            "Uncertainty on marginal coarse Tet4 must push sigma_upper ({:.1}) over yield ({:.1})",
            a_tet4.sigma_upper_mpa,
            coarse_tet4.yield_strength_mpa
        );
        assert!(a_tet4.guard_banded_sf < 1.0);
        assert_eq!(a_tet4.verdict, VerificationVerdict::Fail);

        // 5. Higher ZZ error and degraded min_scaled_jacobian strictly increase stress uncertainty
        let mut high_zz = base_tet10.clone();
        if let Some(ref mut q) = high_zz.quality {
            q.zz_stress_error_pct = 28.0;
        }
        let a_high_zz = compute::assess_fem_stress_uncertainty_and_verdict(&high_zz, 1.50, None)
            .expect("high ZZ assessment");
        assert!(
            a_high_zz.total_stress_uncertainty_rel
                > single_tet10.total_stress_uncertainty_rel + 0.15
        );

        let mut poor_jac = base_tet10.clone();
        if let Some(ref mut q) = poor_jac.quality {
            q.min_scaled_jacobian = 0.02;
        }
        let a_poor_jac = compute::assess_fem_stress_uncertainty_and_verdict(&poor_jac, 1.50, None)
            .expect("poor Jacobian assessment");
        assert!(
            a_poor_jac.total_stress_uncertainty_rel
                > single_tet10.total_stress_uncertainty_rel + 0.15
        );

        // 6. Fail-closed: inverted_elements > 0 MUST be rejected!
        let mut inverted = base_tet10.clone();
        if let Some(ref mut q) = inverted.quality {
            q.inverted_elements = 2;
            q.min_scaled_jacobian = -0.15;
        }
        assert!(
            compute::assess_fem_stress_uncertainty_and_verdict(&inverted, 1.50, None).is_err(),
            "Inverted elements > 0 MUST be rejected fail-closed"
        );

        // 7. Fail-closed: negative strain energy or failed equilibrium invariants MUST be rejected!
        let mut neg_energy = base_tet10.clone();
        neg_energy.strain_energy_mj = -0.5;
        assert!(
            compute::assess_fem_stress_uncertainty_and_verdict(&neg_energy, 1.50, None).is_err(),
            "Negative strain_energy_mj MUST fail numerical invariants fail-closed"
        );
        let mut bad_eq = base_tet10.clone();
        bad_eq.equilibrium_error_rel = 0.12;
        assert!(
            compute::assess_fem_stress_uncertainty_and_verdict(&bad_eq, 1.50, None).is_err(),
            "Failed force equilibrium (> 5%) MUST fail closed"
        );
        let mut bad_mom = base_tet10;
        bad_mom.moment_equilibrium_error_rel = 0.09;
        assert!(
            compute::assess_fem_stress_uncertainty_and_verdict(&bad_mom, 1.50, None).is_err(),
            "Failed moment equilibrium (> 5%) MUST fail closed"
        );
    }

    #[test]
    fn fem_policy_rejects_injected_inverted_elements_and_all_release_presets_block_unverified_voxel(
    ) {
        let (doc, build) = build_test_sym_chuck_doc();
        let sc = EngineeringScenario::default();
        let ctx = crate::job::JobContext::new();
        let voxel_cfg = crate::fem::FemConfig {
            material: doc.material,
            mesher: crate::fem::FemMesherKind::VoxelHex8,
            grid_resolution: 6,
            fixed_side: crate::fem::BoundarySide::BottomY,
            load_side: crate::fem::BoundarySide::TopY,
            force_n: [0.0, 0.0, -500.0],
            ..Default::default()
        };
        let fem_res = crate::fem::run_fem_analysis_for_document(&doc, &build, &voxel_cfg, &ctx)
            .expect("voxel solve");
        let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &sc);
        graph
            .attach_fem_evidence(&doc, &build, &fem_res, &voxel_cfg, 1.5)
            .expect("attach voxel for concept screening");

        // All 5 release-grade presets MUST reject unverified VoxelHex8 with FEM_VOXEL_FALLBACK_DISALLOWED
        for preset in [
            ValidationPolicy::industrial_release(),
            ValidationPolicy::safety_critical_production(),
            ValidationPolicy::accredited_production_release(),
            ValidationPolicy::accredited_lab_signed_release(),
            ValidationPolicy::digital_twin_release(),
        ] {
            assert!(
                preset.forbid_voxel_fem_fallback,
                "Release preset '{}' must set forbid_voxel_fem_fallback = true",
                preset.name
            );
            let rep = graph.evaluate_policy(&preset);
            assert!(!rep.compliant);
            assert!(
                rep.violations
                    .iter()
                    .any(|v| v.node_id == NODE_STRUCTURAL_FEM
                        && v.code == "FEM_VOXEL_FALLBACK_DISALLOWED"),
                "Release preset '{}' must reject unverified VoxelHex8: {:?}",
                preset.name,
                rep.violations
            );
        }

        // Defense-in-depth: injecting inverted elements directly into stored artifact trips FEM_MESH_QUALITY_FAILED!
        let mut g_inv = graph.clone();
        if let Some(ref mut art) = g_inv.artifacts.structural_fem {
            art.result.quality = Some(crate::fem_direct::FemQualityReport {
                num_elements: art.result.num_elements,
                min_scaled_jacobian: -0.05,
                mean_scaled_jacobian: 0.5,
                max_aspect_ratio: 5.0,
                min_dihedral_deg: 5.0,
                inverted_elements: 3,
                degenerate_elements: 0,
                zz_stress_error_pct: 5.0,
                warnings: Vec::new(),
            });
        }
        g_inv.recompute_certificate();
        let dec_inv = g_inv.evaluate_release(&ValidationPolicy::concept_design());
        assert!(!dec_inv.release_allowed);
        assert!(
            dec_inv.policy_report.violations.iter().any(|v| {
                v.node_id == NODE_STRUCTURAL_FEM && v.code == "FEM_MESH_QUALITY_FAILED"
            }),
            "Injected inverted elements must emit FEM_MESH_QUALITY_FAILED: {:?}",
            dec_inv.policy_report.violations
        );
    }

    #[test]
    fn repro_baseline_evidence_rss_pass_worst_case_fail_blocks_release() {
        let (doc, build) = build_test_sym_chuck_doc();
        // 1. Grip-limited RSS-Pass / Simultaneous Worst-Case Fail scenario:
        let sc_grip = EngineeringScenario {
            operating_rpm: Rpm(6_000.0),
            manufacturer_max_rpm: Some(Rpm(8_000.0)),
            axial_draw_force: crate::engineering::ForceN(35_000.0),
            cone_half_angle_deg: 15.0,
            cutting_torque: crate::engineering::TorqueNm(112.0),
            axial_cutting_force: crate::engineering::ForceN(1_500.0),
            workpiece_od: crate::engineering::LengthMm(40.0),
            workpiece_id: crate::engineering::LengthMm(0.0),
            workpiece_material: MaterialKind::AlloySteel42CrMo4,
            workpiece_friction_mu: 0.20,
            friction_uncertainty_pct: 25.0,
            ..EngineeringScenario::default()
        };
        let graph_grip = EngineeringEvidenceGraph::build(&doc, &build, &sc_grip);
        let clamp_art = graph_grip
            .artifacts
            .clamping
            .as_ref()
            .expect("clamping artifact");
        let rep = &clamp_art.result;
        eprintln!(
            "[REPRO EVID GRIP] SF_nom={:.4} | SF_gum_rss={:.4} | SF_wc={:.4} | node_verdict={:?} | release_allowed={}",
            rep.operating_point.grip_safety_factor,
            rep.gum_rss_grip_safety_factor,
            rep.worst_case_grip_safety_factor,
            graph_grip.nodes[NODE_CLAMPING].verdict,
            graph_grip.release_allowed
        );
        assert!(rep.operating_point.grip_safety_factor >= 2.0);
        assert!(rep.gum_rss_grip_safety_factor >= 2.0);
        assert_eq!(rep.gum_rss_verdict, ClampingVerdict::Pass);
        assert!(rep.worst_case_grip_safety_factor < 2.0);
        assert!(!rep.worst_case_passed);
        assert!(rep.rss_pass_but_worst_case_fail);
        assert_eq!(
            graph_grip.nodes[NODE_CLAMPING].verdict,
            VerificationVerdict::Fail,
            "Evidence clamping node MUST fail when simultaneous worst-case grip fails despite GUM-RSS pass"
        );
        assert_eq!(
            graph_grip.nodes[NODE_CLAMPING].validation,
            ValidationLevel::IndependentlyBenchmarked,
            "Software clamping must never self-promote to PhysicallyValidated"
        );
        assert!(
            !graph_grip.release_allowed,
            "Evidence release_allowed MUST be false when deterministic simultaneous worst-case grip fails"
        );
        // Verify metrics surface BOTH statistical GUM-RSS and deterministic worst-case explicitly
        let m_grip = &graph_grip.nodes[NODE_CLAMPING].key_metrics;
        assert!(
            (m_grip["gum_rss_grip_safety_factor"] - rep.gum_rss_grip_safety_factor).abs() < 1e-12
        );
        assert!(
            (m_grip["worst_case_grip_safety_factor"] - rep.worst_case_grip_safety_factor).abs()
                < 1e-12
        );
        assert_eq!(m_grip["gum_rss_grip_passed"], 1.0);
        assert_eq!(m_grip["worst_case_grip_passed"], 0.0);
        assert_eq!(m_grip["worst_case_passed"], 0.0);
        assert_eq!(m_grip["rss_pass_but_worst_case_fail"], 1.0);
        let dec_grip = graph_grip.evaluate_release(&ValidationPolicy::concept_design());
        assert!(!dec_grip.release_allowed);
        assert_eq!(dec_grip.verdict, VerificationVerdict::Fail);
        assert!(
            dec_grip
                .policy_report
                .violations
                .iter()
                .any(|v| v.node_id == NODE_CLAMPING && v.code == "CLAMPING_WORST_CASE_FAILED"),
            "Expected CLAMPING_WORST_CASE_FAILED violation, got: {:?}",
            dec_grip.policy_report.violations
        );

        // 2. Manufacturer max_clamping_force_n breached by low-friction worst-case upper force
        //    while nominal static radial force stays below ceiling:
        let base_sc = EngineeringScenario::default();
        let base_graph = EngineeringEvidenceGraph::build(&doc, &build, &base_sc);
        let base_rep = &base_graph
            .artifacts
            .clamping
            .as_ref()
            .expect("base clamp")
            .result;
        let midpoint_fmax = 0.5
            * (base_rep.gum_rss_static_radial_force_upper_n
                + base_rep.worst_case_static_radial_force_n);
        let sc_force_limit = EngineeringScenario {
            manufacturer_spec: Some(
                ManufacturerSpecBinding {
                    manufacturer: "HAINBUCH GmbH".into(),
                    product_family: "TOPlus".into(),
                    product_code: "TOPlus-mini-65".into(),
                    product_revision: "Rev.2026".into(),
                    datasheet_ref: "DS-TOPLUS-65-2026".into(),
                    spec_sha256: String::new(),
                    max_rpm: Rpm(8_000.0),
                    max_axial_draw_force_n: crate::engineering::ForceN(55_000.0),
                    max_clamping_force_n: Some(crate::engineering::ForceN(midpoint_fmax)),
                    min_workpiece_od_mm: Some(crate::engineering::LengthMm(4.0)),
                    max_workpiece_od_mm: Some(crate::engineering::LengthMm(65.0)),
                    provenance:
                        crate::engineering::ManufacturerSpecProvenance::SyntheticTestFixture {
                            fixture_id: "evidence-mod-force-limit-repro".into(),
                        },
                }
                .with_computed_hash(),
            ),
            ..EngineeringScenario::default()
        };
        let graph_fl = EngineeringEvidenceGraph::build(&doc, &build, &sc_force_limit);
        let fl_rep = &graph_fl
            .artifacts
            .clamping
            .as_ref()
            .expect("fl clamp")
            .result;
        eprintln!(
            "[REPRO EVID FORCE-LIMIT] F_r0_nom={:.1} N | F_r0_rss={:.1} N | limit={:.1} N | F_r0_wc={:.1} N | node_verdict={:?} | release_allowed={}",
            fl_rep.static_radial_force_n,
            fl_rep.gum_rss_static_radial_force_upper_n,
            midpoint_fmax,
            fl_rep.worst_case_static_radial_force_n,
            graph_fl.nodes[NODE_CLAMPING].verdict,
            graph_fl.release_allowed
        );
        assert_eq!(fl_rep.gum_rss_verdict, ClampingVerdict::Pass);
        assert!(!fl_rep.worst_case_force_limit_passed);
        assert!(fl_rep.rss_pass_but_worst_case_fail);
        assert_eq!(
            graph_fl.nodes[NODE_CLAMPING].verdict,
            VerificationVerdict::Fail,
            "Evidence clamping node MUST fail when worst-case upper force exceeds ManufacturerSpecBinding.max_clamping_force_n"
        );
        assert!(!graph_fl.release_allowed);
        let dec_fl = graph_fl.evaluate_release(&ValidationPolicy::concept_design());
        assert!(!dec_fl.release_allowed);
        assert_eq!(dec_fl.verdict, VerificationVerdict::Fail);
        assert!(
            dec_fl
                .policy_report
                .violations
                .iter()
                .any(|v| v.node_id == NODE_CLAMPING && v.code == "CLAMPING_WORST_CASE_FAILED"),
            "Expected CLAMPING_WORST_CASE_FAILED on force-limit breach: {:?}",
            dec_fl.policy_report.violations
        );
    }

    #[test]
    fn evidence_release_gate_blocks_tampered_or_unverified_clamping_and_passes_positive_control() {
        let (doc, build) = build_test_sym_chuck_doc();
        let sc_ok = EngineeringScenario::default();
        let graph_ok = EngineeringEvidenceGraph::build(&doc, &build, &sc_ok);

        // 1. Positive control: properly sized Hainbuch chuck passes BOTH GUM-RSS & Deterministic Worst-Case
        assert_eq!(graph_ok.overall_verdict, VerificationVerdict::Pass);
        assert!(graph_ok.release_allowed);
        assert_eq!(
            graph_ok.nodes[NODE_CLAMPING].validation,
            ValidationLevel::IndependentlyBenchmarked
        );
        let m_ok = &graph_ok.nodes[NODE_CLAMPING].key_metrics;
        assert!(m_ok["worst_case_grip_safety_factor"] >= 2.0);
        assert!(m_ok["worst_case_grip_safety_factor"] < m_ok["gum_rss_grip_safety_factor"]);
        assert!(m_ok["gum_rss_grip_safety_factor"] < m_ok["grip_safety_factor"]);
        assert_eq!(m_ok["worst_case_passed"], 1.0);
        assert_eq!(m_ok["rss_pass_but_worst_case_fail"], 0.0);
        let dec_ok = graph_ok.evaluate_release(&ValidationPolicy::concept_design());
        assert!(
            dec_ok.release_allowed,
            "Positive control must pass concept_design: {:?}",
            dec_ok.policy_report.violations
        );

        // 2. Tamper defense: manually crafted/tampered ClampingAnalysisReport with verdict = Pass
        //    AND passed = true while worst_case_passed = false (even with re-sealed SHA-256!)
        //    MUST be caught fail-closed with CLAMPING_WORST_CASE_FAILED and verdict == Fail!
        let mut g_tamper = graph_ok.clone();
        if let Some(ref mut art) = g_tamper.artifacts.clamping {
            art.result.verdict = ClampingVerdict::Pass;
            art.result.passed = true;
            art.result.worst_case_passed = false;
            art.result.worst_case_grip_passed = false;
            art.result.rss_pass_but_worst_case_fail = true;
            art.result.worst_case_grip_safety_factor = 1.82;
        }
        g_tamper.recompute_certificate();
        assert!(g_tamper.verify_certificate_integrity());
        let dec_tamper = g_tamper.evaluate_release(&ValidationPolicy::concept_design());
        assert!(!dec_tamper.release_allowed);
        assert_eq!(
            dec_tamper.verdict,
            VerificationVerdict::Fail,
            "Tampered report with verdict=Pass while !worst_case_passed MUST return Fail!"
        );
        assert!(
            dec_tamper
                .policy_report
                .violations
                .iter()
                .any(|v| v.node_id == NODE_CLAMPING && v.code == "CLAMPING_WORST_CASE_FAILED"),
            "Expected CLAMPING_WORST_CASE_FAILED on tampered Pass report: {:?}",
            dec_tamper.policy_report.violations
        );

        // 3. Unverified / stripped worst-case clamping report (e.g. legacy deserialization or missing artifact)
        //    MUST fail closed with CLAMPING_WORST_CASE_UNVERIFIED!
        let mut g_unverified = graph_ok.clone();
        if let Some(ref mut art) = g_unverified.artifacts.clamping {
            art.result.worst_case_grip_corner.label.clear();
        }
        g_unverified.recompute_certificate();
        let dec_unv = g_unverified.evaluate_release(&ValidationPolicy::concept_design());
        assert!(!dec_unv.release_allowed);
        assert!(
            dec_unv
                .policy_report
                .violations
                .iter()
                .any(|v| v.node_id == NODE_CLAMPING && v.code == "CLAMPING_WORST_CASE_UNVERIFIED"),
            "Expected CLAMPING_WORST_CASE_UNVERIFIED when worst-case corners are missing: {:?}",
            dec_unv.policy_report.violations
        );

        let mut g_missing = graph_ok;
        g_missing.artifacts.clamping = None;
        g_missing.recompute_certificate();
        let dec_missing = g_missing.evaluate_release(&ValidationPolicy::concept_design());
        assert!(!dec_missing.release_allowed);
        assert!(
            dec_missing
                .policy_report
                .violations
                .iter()
                .any(|v| v.node_id == NODE_CLAMPING && v.code == "CLAMPING_WORST_CASE_UNVERIFIED"),
            "Expected CLAMPING_WORST_CASE_UNVERIFIED when clamping artifact is missing: {:?}",
            dec_missing.policy_report.violations
        );
    }
}
