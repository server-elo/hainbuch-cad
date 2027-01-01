//! Separated Engineering Studio Lab: Closed-Loop Bauteil-Optimierer (`CenterMode::Optimize`).
//!
//! Enables engineers to directly modify and improve the active 3D parametric CAD part with
//! full Undo safety and quantified Before / After scorecards:
//! 1. Auto-Auswuchten (ISO 1940-1 closed-loop balance hole)
//! 2. Angst-Toleranzen uebernehmen (PMI GD&T optimization from 360-deg Tolerance Scan)
//! 3. Symmetrische KSS-Spuelkanaele ins 3D-Modell bohren
//! 4. Werkstoff & Globale Parameter direkt tunen
//!
//! Plus Cycle 15 Evidence Graph & Multi-Fidelity Precision Workholding Studio:
//! - Explicit OEM provenance modes (`None`, `ManualAssumption`, `VerifiedSourceDocument`) with
//!   zero fabricated datasheet defaults,
//! - Full manual scenario/requirement editing with Frame-0 staleness detection across model,
//!   B-Rep, FEM certificate, scenario, OEM provenance, and validation policy,
//! - Honest 4-state policy-bound release badges and strictly separated workholding candidate
//!   screening & concept-draft adoption.

use crate::document::DocumentController;
use crate::ui::dialogs::ALL_ISO1940_GRADES;
use crate::ui::theme::{active_theme_tokens, ThemeMode, CAD_GREEN, CAD_MUTED, CAD_NAVY};
use crate::ui::CenterMode;
use crate::workspaces::calculix_lab::{
    tolerance_provenance_badge, tolerance_target_validation_badge,
};
use crate::workspaces::{draw_studio_header, sanitize_ui_text, studio_card, StudioNavAction};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::engineering::{
    EngineeringScenario, ForceN, LengthMm, ManufacturerSpecBinding, ManufacturerSpecDraft,
    ManufacturerSpecProvenance, Rpm,
};
use hainbuch_core::evidence::{
    compute_evidence_scenario_identity, ContentHash, EngineeringEvidenceGraph, EvidenceStatus,
    PolicyViolation, ReleaseDecision, ValidationPolicy, NODE_RELEASE_GATE, NODE_STRUCTURAL_FEM,
};
use hainbuch_core::fem::compute_brep_solid_fingerprint_v3;
use hainbuch_core::metrology::BalancingAxis;
use hainbuch_core::optimizer::{
    AutoBalanceConfig, OptimizationActionResult, PartEngineeringSnapshot,
    ToleranceChangeTargetKind, ToleranceOptimizationPlan, TOLERANCE_OPT_DISCLAIMER_DE,
};
use hainbuch_core::tolerance_scan::{ToleranceScanIdentity, ToleranceScanReport, TrafficLight};
use hainbuch_core::workholding::{WorkholdingOptimizationReport, WorkholdingRequirements};
use hainbuch_core::MaterialKind;
use serde::Serialize;
use std::cell::RefCell;
use std::collections::BTreeSet;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize)]
pub enum EvidencePolicyChoice {
    #[default]
    ConceptDesign,
    IndustrialRelease,
    SafetyCriticalProduction,
    AccreditedProductionRelease,
    AccreditedLabSignedRelease,
    DigitalTwinRelease,
}

impl EvidencePolicyChoice {
    pub const ALL: [EvidencePolicyChoice; 6] = [
        Self::ConceptDesign,
        Self::IndustrialRelease,
        Self::SafetyCriticalProduction,
        Self::AccreditedProductionRelease,
        Self::AccreditedLabSignedRelease,
        Self::DigitalTwinRelease,
    ];

    pub fn label_de(self) -> &'static str {
        match self {
            Self::ConceptDesign => "Konzept (concept_design)",
            Self::IndustrialRelease => "Industrie-Freigabe (industrial_release)",
            Self::SafetyCriticalProduction => "Sicherheitskritisch (safety_critical)",
            Self::AccreditedProductionRelease => {
                "Akkreditiert + Kalibriert (accredited_production)"
            }
            Self::AccreditedLabSignedRelease => "DAkkS Labor-Signiert (accredited_lab_signed)",
            Self::DigitalTwinRelease => "Digital Twin (digital_twin_release)",
        }
    }

    pub fn to_policy(self) -> ValidationPolicy {
        match self {
            Self::ConceptDesign => ValidationPolicy::concept_design(),
            Self::IndustrialRelease => ValidationPolicy::industrial_release(),
            Self::SafetyCriticalProduction => ValidationPolicy::safety_critical_production(),
            Self::AccreditedProductionRelease => ValidationPolicy::accredited_production_release(),
            Self::AccreditedLabSignedRelease => ValidationPolicy::accredited_lab_signed_release(),
            Self::DigitalTwinRelease => ValidationPolicy::digital_twin_release(),
        }
    }
}

/// Explicit OEM specification provenance selection — strictly separating unverified manual
/// engineering assumptions from byte-hashed local manufacturer source documents.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize)]
pub enum OemSpecMode {
    #[default]
    None,
    ManualAssumption,
    VerifiedSourceDocument,
}

impl OemSpecMode {
    pub const ALL: [OemSpecMode; 3] = [
        Self::None,
        Self::ManualAssumption,
        Self::VerifiedSourceDocument,
    ];

    pub fn label_de(self) -> &'static str {
        match self {
            Self::None => "Keine OEM-Grenzen (nur Konzept-/Analytik-Screening)",
            Self::ManualAssumption => "Manuelle Hersteller-Annahme (NICHT verifiziert)",
            Self::VerifiedSourceDocument => "Verifiziertes Hersteller-Datenblatt (Datei-SHA-256)",
        }
    }
}

/// Honest 4-state visual classification for the active document's Engineering Evidence Graph.
/// NEVER derived from raw `eg.release_allowed` alone — always combines live identity freshness,
/// cryptographic certificate integrity, stale-node status, and selected `ValidationPolicy`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EvidenceBannerStatus {
    CurrentPolicySatisfied,
    ConceptDraftNotReleased,
    BlockedPolicyNotSatisfied,
    StaleNotReleasable,
}

impl EvidenceBannerStatus {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::CurrentPolicySatisfied => "AKTUELL / POLICY ERFUELLT",
            Self::ConceptDraftNotReleased => "KONZEPT / ENTWURF (NICHT FREIGEGEBEN)",
            Self::BlockedPolicyNotSatisfied => "BLOCKIERT (POLICY NICHT ERFUELLT)",
            Self::StaleNotReleasable => "STALE / VERALTET — NICHT FREIGABEFAEHIG",
        }
    }
}

/// Immutable composite freshness identity binding the active document's Evidence Graph to:
/// active document name, canonical document revision SHA-256, OCCT B-Rep solid v3 SHA-256,
/// optional active structural FEM certificate SHA-256, canonical scenario/OEM digest, and
/// selected validation policy.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OptimizeEvidenceIdentity {
    pub doc_name: String,
    pub model_revision_sha256: String,
    pub brep_solid_sha256: String,
    pub fem_cert_sha256: Option<String>,
    pub scenario_sha256: String,
    pub policy_choice: EvidencePolicyChoice,
    pub combined_sha256: String,
}

impl OptimizeEvidenceIdentity {
    pub fn compute(
        doc_name: impl Into<String>,
        model_revision_sha256: impl Into<String>,
        brep_solid_sha256: impl Into<String>,
        fem_cert_sha256: Option<String>,
        scenario_sha256: impl Into<String>,
        policy_choice: EvidencePolicyChoice,
    ) -> Self {
        let doc_name = doc_name.into();
        let model_revision_sha256 = model_revision_sha256.into();
        let brep_solid_sha256 = brep_solid_sha256.into();
        let scenario_sha256 = scenario_sha256.into();
        let policy = policy_choice.to_policy();
        let policy_digest = policy.policy_digest_sha256();
        let combined_sha256 = compute_evidence_scenario_identity(
            &doc_name,
            &model_revision_sha256,
            &brep_solid_sha256,
            fem_cert_sha256.as_deref(),
            &scenario_sha256,
            &policy.name,
            &policy_digest,
        );
        Self {
            doc_name,
            model_revision_sha256,
            brep_solid_sha256,
            fem_cert_sha256,
            scenario_sha256,
            policy_choice,
            combined_sha256,
        }
    }

    /// Returns exact German drift reasons comparing this captured identity against `live`.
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
            reasons.push("3D-Modell, Parameter, Werkstoff oder B-Rep-Geometrie geaendert".into());
        }
        if self.fem_cert_sha256 != live.fem_cert_sha256 {
            reasons.push("3D-FEM-Ergebniszertifikat geaendert oder abgeloest".into());
        }
        if self.scenario_sha256 != live.scenario_sha256 {
            reasons.push("Betriebsszenario, Anforderungen oder OEM-Spezifikation geaendert".into());
        }
        if self.policy_choice != live.policy_choice {
            reasons.push(format!(
                "Freigabe-Policy geaendert ('{}' -> '{}')",
                self.policy_choice.label_de(),
                live.policy_choice.label_de()
            ));
        }
        if reasons.is_empty() && self.combined_sha256 != live.combined_sha256 {
            reasons.push("Gesamt-Identitaets-Hash abgewichen".into());
        }
        reasons
    }

    /// Returns `true` when ONLY the scenario/OEM digest drifted while document name, model
    /// revision, B-Rep solid, and active FEM certificate all stayed identical — enabling
    /// selective scenario invalidation that preserves `NODE_STRUCTURAL_FEM` `Valid`.
    pub fn scenario_only_changed(&self, live: &Self) -> bool {
        self.doc_name == live.doc_name
            && self.model_revision_sha256 == live.model_revision_sha256
            && self.brep_solid_sha256 == live.brep_solid_sha256
            && self.fem_cert_sha256 == live.fem_cert_sha256
            && self.scenario_sha256 != live.scenario_sha256
    }
}

/// Immutable composite freshness identity binding a multi-fidelity Workholding Optimization
/// report strictly to its exact requirements/OEM digest and validation policy.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WorkholdingRunIdentity {
    pub requirements_sha256: String,
    pub policy_choice: EvidencePolicyChoice,
    pub combined_sha256: String,
}

impl WorkholdingRunIdentity {
    pub fn compute(
        requirements_sha256: impl Into<String>,
        policy_choice: EvidencePolicyChoice,
    ) -> Self {
        let requirements_sha256 = requirements_sha256.into();
        let policy = policy_choice.to_policy();
        let policy_digest = policy.policy_digest_sha256();
        #[derive(Serialize)]
        struct WorkholdingIdPayload<'a> {
            domain: &'static str,
            requirements_sha256: &'a str,
            policy_name: &'a str,
            policy_digest_sha256: &'a str,
        }
        let combined_sha256 = ContentHash::from_json(&WorkholdingIdPayload {
            domain: "hainbuch-workholding-run-identity-v1",
            requirements_sha256: &requirements_sha256,
            policy_name: &policy.name,
            policy_digest_sha256: &policy_digest,
        })
        .0;
        Self {
            requirements_sha256,
            policy_choice,
            combined_sha256,
        }
    }

    /// Returns exact German drift reasons comparing this captured run identity against `live`.
    pub fn diff_reasons_de(&self, live: &Self) -> Vec<String> {
        let mut reasons = Vec::new();
        if self.requirements_sha256 != live.requirements_sha256 {
            reasons.push("Spannmittel-Anforderungen oder OEM-Spezifikation geaendert".into());
        }
        if self.policy_choice != live.policy_choice {
            reasons.push(format!(
                "Freigabe-Policy geaendert ('{}' -> '{}')",
                self.policy_choice.label_de(),
                live.policy_choice.label_de()
            ));
        }
        if reasons.is_empty() && self.combined_sha256 != live.combined_sha256 {
            reasons.push("Spannmittel-Identitaets-Hash abgewichen".into());
        }
        reasons
    }
}

/// Live freshness evaluation outcome returned by [`OptimizeLabState::evaluate_live_freshness`]
/// for both `ui_optimize_lab` (Frame-0 badge/button gating) and `app.rs` (selective invalidation
/// & async job identity stamping).
#[derive(Debug, Clone)]
pub struct OptimizeFreshnessSummary {
    pub live_evidence_identity: OptimizeEvidenceIdentity,
    pub live_workholding_identity: WorkholdingRunIdentity,
    pub evidence_is_fresh: bool,
    pub evidence_scenario_only_drifted: bool,
    pub workholding_is_fresh: bool,
    pub evidence_banner_status: Option<EvidenceBannerStatus>,
}

#[derive(Debug, Clone)]
struct BrepFingerprintCacheEntry {
    canonical_solid_sha: String,
    brep_v3_sha: String,
}

#[derive(Debug, Clone)]
pub struct OptimizeLabState {
    pub balance_cfg: AutoBalanceConfig,
    // KSS symmetric flush channel inputs
    pub kss_count: u32,
    pub kss_dia_mm: f64,
    pub kss_bcd_mm: f64,
    pub kss_depth_mm: f64,
    pub kss_drill_from_top: bool,
    // Material & global parameters staging
    pub selected_material: MaterialKind,
    pub param_drafts: Vec<(String, f64, String)>,
    pub synced_mesh_rev: u64,
    pub synced_doc_name: String,
    // Cached engineering snapshot & latest Before/After delta result
    pub current_snapshot: Option<PartEngineeringSnapshot>,
    pub snapshot_mesh_rev: u64,
    pub last_result: Option<OptimizationActionResult>,
    pub last_error: Option<String>,
    // Cycle 15 Multi-Fidelity Precision Workholding & Engineering Evidence Graph state
    pub workholding_req: WorkholdingRequirements,
    pub workholding_report: Option<WorkholdingOptimizationReport>,
    pub evidence_graph: Option<EngineeringEvidenceGraph>,
    pub policy_choice: EvidencePolicyChoice,
    pub release_decision: Option<ReleaseDecision>,
    pub last_refresh_summary: Option<String>,
    // Explicit OEM provenance mode & user-editable inputs (ZERO fabricated datasheet defaults!)
    pub oem_spec_mode: OemSpecMode,
    pub oem_vendor: String,
    pub oem_product_family: String,
    pub oem_product_code: String,
    pub oem_product_revision: String,
    pub oem_datasheet_ref: String,
    pub oem_max_rpm: f64,
    pub oem_max_axial_draw_force_kn: f64,
    pub oem_max_clamping_force_kn: f64,
    pub oem_min_workpiece_od_mm: f64,
    pub oem_max_workpiece_od_mm: f64,
    pub oem_assumption_note: String,
    // Verified local OEM source document metadata & binding
    pub oem_source_file_path: String,
    pub oem_source_media_type: String,
    pub oem_source_units: String,
    pub oem_verified_by: String,
    pub oem_verified_date_iso: String,
    pub oem_verified_binding: Option<ManufacturerSpecBinding>,
    pub oem_verification_error: Option<String>,
    // Immutable freshness tracking & background job visibility
    pub evidence_captured_identity: Option<OptimizeEvidenceIdentity>,
    pub evidence_stale_reasons: Vec<String>,
    pub evidence_job_running: bool,
    pub workholding_captured_identity: Option<WorkholdingRunIdentity>,
    pub workholding_stale_reasons: Vec<String>,
    pub workholding_job_running: bool,
    pub selected_candidate_id: Option<String>,
    pub last_discarded_stale_notice: Option<String>,
    // Cycle 19B Finding 2: Strict 2-step dry-run tolerance plan vs explicit confirmation
    pub tolerance_plan: Option<ToleranceOptimizationPlan>,
    pub tolerance_plan_scan_identity: Option<ToleranceScanIdentity>,
    pub tolerance_plan_confirmed_ids: BTreeSet<String>,
    pub tolerance_plan_stale_reason: Option<String>,
    brep_v3_cache: RefCell<Option<BrepFingerprintCacheEntry>>,
}

impl Default for OptimizeLabState {
    fn default() -> Self {
        Self {
            balance_cfg: AutoBalanceConfig::default(),
            kss_count: 6,
            kss_dia_mm: 5.0,
            kss_bcd_mm: 100.0,
            kss_depth_mm: 45.0,
            kss_drill_from_top: true,
            selected_material: MaterialKind::AlloySteel42CrMo4,
            param_drafts: Vec::new(),
            synced_mesh_rev: u64::MAX,
            synced_doc_name: String::new(),
            current_snapshot: None,
            snapshot_mesh_rev: u64::MAX,
            last_result: None,
            last_error: None,
            workholding_req: WorkholdingRequirements::default(),
            workholding_report: None,
            evidence_graph: None,
            policy_choice: EvidencePolicyChoice::IndustrialRelease,
            release_decision: None,
            last_refresh_summary: None,
            oem_spec_mode: OemSpecMode::None,
            oem_vendor: String::new(),
            oem_product_family: String::new(),
            oem_product_code: String::new(),
            oem_product_revision: String::new(),
            oem_datasheet_ref: String::new(),
            oem_max_rpm: 0.0,
            oem_max_axial_draw_force_kn: 0.0,
            oem_max_clamping_force_kn: 0.0,
            oem_min_workpiece_od_mm: 0.0,
            oem_max_workpiece_od_mm: 0.0,
            oem_assumption_note: String::new(),
            oem_source_file_path: String::new(),
            oem_source_media_type: "application/pdf".into(),
            oem_source_units: "SI (mm, N, rpm)".into(),
            oem_verified_by: String::new(),
            oem_verified_date_iso: String::new(),
            oem_verified_binding: None,
            oem_verification_error: None,
            evidence_captured_identity: None,
            evidence_stale_reasons: Vec::new(),
            evidence_job_running: false,
            workholding_captured_identity: None,
            workholding_stale_reasons: Vec::new(),
            workholding_job_running: false,
            selected_candidate_id: None,
            last_discarded_stale_notice: None,
            tolerance_plan: None,
            tolerance_plan_scan_identity: None,
            tolerance_plan_confirmed_ids: BTreeSet::new(),
            tolerance_plan_stale_reason: None,
            brep_v3_cache: RefCell::new(None),
        }
    }
}

fn short_hash(s: &str, max_len: usize) -> &str {
    s.get(..max_len).unwrap_or(s)
}

fn push_unique(target: &mut Vec<String>, msg: impl Into<String>) {
    let s = msg.into();
    if !target.iter().any(|existing| existing == &s) {
        target.push(s);
    }
}

fn opt_positive_kn_to_force_n(val_kn: f64, label: &str) -> Result<Option<ForceN>, String> {
    if !val_kn.is_finite() || val_kn < 0.0 {
        return Err(format!("{label} muss endlich und >= 0 sein."));
    }
    if val_kn == 0.0 {
        Ok(None)
    } else {
        Ok(Some(ForceN(val_kn * 1_000.0)))
    }
}

fn opt_positive_mm(val_mm: f64, label: &str) -> Result<Option<LengthMm>, String> {
    if !val_mm.is_finite() || val_mm < 0.0 {
        return Err(format!("{label} muss endlich und >= 0 sein."));
    }
    if val_mm == 0.0 {
        Ok(None)
    } else {
        Ok(Some(LengthMm(val_mm)))
    }
}

fn opt_f64_approx_eq(a: Option<f64>, b: Option<f64>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => (x - y).abs() <= 1e-6,
        _ => false,
    }
}

/// Classifies the 4-state visual banner status of an active document's Evidence Graph strictly
/// from live staleness, cryptographic certificate integrity, stale-node status, and the
/// selected policy's [`ReleaseDecision`] (NEVER raw `eg.release_allowed`).
pub fn classify_evidence_banner_status(
    eg: &EngineeringEvidenceGraph,
    policy_choice: EvidencePolicyChoice,
    release_decision: Option<&ReleaseDecision>,
    stale_reasons: &[String],
) -> EvidenceBannerStatus {
    let cert_ok = eg.verify_certificate_integrity();
    let any_stale_node = eg.nodes.values().any(|n| n.status == EvidenceStatus::Stale);
    if !cert_ok || any_stale_node || !stale_reasons.is_empty() {
        return EvidenceBannerStatus::StaleNotReleasable;
    }
    let live_policy = policy_choice.to_policy();
    let policy_allowed = match release_decision {
        Some(rd) if rd.policy_report.policy_name == live_policy.name => rd.release_allowed,
        _ => eg.evaluate_release(&live_policy).release_allowed,
    };
    if !policy_allowed {
        EvidenceBannerStatus::BlockedPolicyNotSatisfied
    } else if policy_choice == EvidencePolicyChoice::ConceptDesign {
        EvidenceBannerStatus::ConceptDraftNotReleased
    } else {
        EvidenceBannerStatus::CurrentPolicySatisfied
    }
}

impl OptimizeLabState {
    pub fn selected_validation_policy(&self) -> ValidationPolicy {
        self.policy_choice.to_policy()
    }

    /// Syncs material and editable numeric parameter drafts whenever the active document or mesh changes.
    pub fn sync_from_controller(&mut self, ctrl: &DocumentController) {
        if self.synced_mesh_rev == ctrl.mesh_revision && self.synced_doc_name == ctrl.doc.name {
            return;
        }
        let doc_changed = self.synced_doc_name != ctrl.doc.name;
        self.selected_material = ctrl.doc.material;
        self.param_drafts = ctrl
            .doc
            .parameters
            .iter()
            .map(|p| {
                let val = ctrl
                    .resolved_parameters
                    .get(&p.name)
                    .copied()
                    .or_else(|| p.expr.trim().parse::<f64>().ok())
                    .unwrap_or(0.0);
                (p.name.clone(), val, p.unit.clone())
            })
            .collect();
        // Auto-suggest KSS bolt-circle diameter & depth only when switching documents (never clobber
        // user-edited values or OpenFOAM -> Optimize handoff parameters on post-mutation resyncs).
        if doc_changed {
            let dx = (ctrl.mass_props.bbox_max[0] - ctrl.mass_props.bbox_min[0]).abs();
            let dz = (ctrl.mass_props.bbox_max[2] - ctrl.mass_props.bbox_min[2]).abs();
            let outer_d = dx.max(dz);
            if outer_d.is_finite() && outer_d > 20.0 {
                let max_bcd = (outer_d - 12.0).max(12.0);
                self.kss_bcd_mm = (outer_d * 0.68).clamp(12.0, max_bcd).round();
            }
            let dy = (ctrl.mass_props.bbox_max[1] - ctrl.mass_props.bbox_min[1]).abs();
            if dy.is_finite() && dy > 10.0 {
                self.kss_depth_mm = (dy * 0.65).clamp(5.0, dy).round();
            }
        }
        self.synced_mesh_rev = ctrl.mesh_revision;
        self.synced_doc_name = ctrl.doc.name.clone();
    }

    pub fn force_resync(&mut self) {
        self.synced_mesh_rev = u64::MAX;
    }

    pub fn clear_results(&mut self) {
        self.current_snapshot = None;
        self.snapshot_mesh_rev = u64::MAX;
        self.last_result = None;
        self.last_error = None;
        self.workholding_report = None;
        self.evidence_graph = None;
        self.release_decision = None;
        self.last_refresh_summary = None;
        self.evidence_captured_identity = None;
        self.evidence_stale_reasons.clear();
        self.evidence_job_running = false;
        self.workholding_captured_identity = None;
        self.workholding_stale_reasons.clear();
        self.workholding_job_running = false;
        self.selected_candidate_id = None;
        self.last_discarded_stale_notice = None;
        self.clear_tolerance_plan();
        if let Ok(mut cache) = self.brep_v3_cache.try_borrow_mut() {
            *cache = None;
        }
        self.synced_mesh_rev = u64::MAX;
        self.synced_doc_name.clear();
    }

    /// Installs a freshly computed read-only [`ToleranceOptimizationPlan`] with ALL confirmation
    /// checkboxes unchecked by default so no CAD mutation ever happens without explicit selection.
    pub fn install_tolerance_plan(
        &mut self,
        plan: ToleranceOptimizationPlan,
        scan_identity: Option<ToleranceScanIdentity>,
    ) {
        self.tolerance_plan = Some(plan);
        self.tolerance_plan_scan_identity = scan_identity;
        self.tolerance_plan_confirmed_ids.clear();
        self.tolerance_plan_stale_reason = None;
        self.last_error = None;
    }

    /// Discards any staged dry-run tolerance optimization plan (`0` CAD mutation, `0` Undo).
    pub fn clear_tolerance_plan(&mut self) {
        self.tolerance_plan = None;
        self.tolerance_plan_scan_identity = None;
        self.tolerance_plan_confirmed_ids.clear();
        self.tolerance_plan_stale_reason = None;
    }

    /// Builds a [`ManufacturerSpecDraft`] strictly from explicit user-editable fields.
    /// Fails closed whenever any required field is missing or non-positive/inconsistent —
    /// NEVER silently fabricates product family, revision, axial draw ratio, or OD bounds.
    pub fn build_oem_draft(&self) -> Result<ManufacturerSpecDraft, String> {
        let mut errs = Vec::new();
        if self.oem_vendor.trim().is_empty() {
            errs.push("Hersteller (oem_vendor) fehlt.".to_string());
        }
        if self.oem_product_family.trim().is_empty() {
            errs.push("Produktfamilie (oem_product_family) fehlt.".to_string());
        }
        if self.oem_product_code.trim().is_empty() {
            errs.push("Produktkennung (oem_product_code) fehlt.".to_string());
        }
        if self.oem_product_revision.trim().is_empty() {
            errs.push("Produktrevision (oem_product_revision) fehlt.".to_string());
        }
        if self.oem_datasheet_ref.trim().is_empty() {
            errs.push("Datenblatt-Referenz (oem_datasheet_ref) fehlt.".to_string());
        }
        if !self.oem_max_rpm.is_finite() || self.oem_max_rpm <= 0.0 {
            errs.push("OEM max_rpm muss endlich und > 0 rpm sein.".to_string());
        }
        if !self.oem_max_axial_draw_force_kn.is_finite() || self.oem_max_axial_draw_force_kn <= 0.0
        {
            errs.push("OEM max. Axial-Zugkraft muss endlich und > 0 kN sein.".to_string());
        }
        let max_clamping_force_n =
            match opt_positive_kn_to_force_n(self.oem_max_clamping_force_kn, "OEM max. Spannkraft")
            {
                Ok(v) => v,
                Err(e) => {
                    errs.push(e);
                    None
                }
            };
        let min_workpiece_od_mm =
            match opt_positive_mm(self.oem_min_workpiece_od_mm, "OEM Min. Werkstueck-AD") {
                Ok(v) => v,
                Err(e) => {
                    errs.push(e);
                    None
                }
            };
        let max_workpiece_od_mm =
            match opt_positive_mm(self.oem_max_workpiece_od_mm, "OEM Max. Werkstueck-AD") {
                Ok(v) => v,
                Err(e) => {
                    errs.push(e);
                    None
                }
            };
        if let (Some(dmin), Some(dmax)) = (min_workpiece_od_mm, max_workpiece_od_mm) {
            if dmin.0 > dmax.0 {
                errs.push("OEM Min. Werkstueck-AD > OEM Max. Werkstueck-AD.".to_string());
            }
        }
        if !errs.is_empty() {
            return Err(errs.join(" "));
        }
        Ok(ManufacturerSpecDraft {
            manufacturer: self.oem_vendor.trim().to_string(),
            product_family: self.oem_product_family.trim().to_string(),
            product_code: self.oem_product_code.trim().to_string(),
            product_revision: self.oem_product_revision.trim().to_string(),
            datasheet_ref: self.oem_datasheet_ref.trim().to_string(),
            source_media_type: self.oem_source_media_type.trim().to_string(),
            source_units: self.oem_source_units.trim().to_string(),
            verified_by: self.oem_verified_by.trim().to_string(),
            verified_date_iso: self.oem_verified_date_iso.trim().to_string(),
            max_rpm: Rpm(self.oem_max_rpm),
            max_axial_draw_force_n: ForceN(self.oem_max_axial_draw_force_kn * 1_000.0),
            max_clamping_force_n,
            min_workpiece_od_mm,
            max_workpiece_od_mm,
        })
    }

    /// Reads and hashes a real local manufacturer datasheet file via
    /// [`ManufacturerSpecBinding::from_verified_source_file`] (Cycle 13 bounded regular-file I/O)
    /// and binds it to the explicit form inputs. Fails closed on missing/unreadable file or
    /// metadata error without mutating any CAD document or Undo stack.
    pub fn bind_verified_oem_datasheet_file(
        &mut self,
        path: &Path,
    ) -> Result<ManufacturerSpecBinding, String> {
        self.oem_spec_mode = OemSpecMode::VerifiedSourceDocument;
        self.oem_source_file_path = path.display().to_string();
        let draft = match self.build_oem_draft() {
            Ok(d) => d,
            Err(e) => {
                self.oem_verified_binding = None;
                self.oem_verification_error = Some(e.clone());
                return Err(e);
            }
        };
        match ManufacturerSpecBinding::from_verified_source_file(path, draft) {
            Ok(binding) => {
                self.oem_verified_binding = Some(binding.clone());
                self.oem_verification_error = None;
                Ok(binding)
            }
            Err(err) => {
                self.oem_verified_binding = None;
                self.oem_verification_error = Some(err.clone());
                Err(err)
            }
        }
    }

    /// Re-verifies the bound local manufacturer datasheet file on disk against its stored
    /// 64-hex `source_document_sha256` and live form inputs.
    pub fn reverify_bound_oem_datasheet_file(&mut self) -> Result<(), String> {
        let path_str = self.oem_source_file_path.trim().to_string();
        if path_str.is_empty() {
            let err =
                "Kein lokaler Dateipfad fuer das Hersteller-Datenblatt angegeben.".to_string();
            self.oem_verification_error = Some(err.clone());
            return Err(err);
        }
        let Some(ref binding) = self.oem_verified_binding else {
            let err = "Noch kein verifiziertes Hersteller-Datenblatt gebunden.".to_string();
            self.oem_verification_error = Some(err.clone());
            return Err(err);
        };
        let mismatches = self.verified_binding_matches_form(binding);
        if !mismatches.is_empty() {
            let err = format!(
                "Eingabefelder weichen von gebundener Datei ab: {} — bitte neu binden.",
                mismatches.join("; ")
            );
            self.oem_verification_error = Some(err.clone());
            return Err(err);
        }
        match binding.verify_source_document_file(Path::new(&path_str)) {
            Ok(()) => {
                self.oem_verification_error = None;
                Ok(())
            }
            Err(errs) => {
                let err = errs.join("; ");
                self.oem_verification_error = Some(err.clone());
                Err(err)
            }
        }
    }

    /// Checks whether every live editable OEM form field matches `binding` verbatim.
    /// Returns a list of exact German mismatch descriptions (empty means 100% match).
    pub fn verified_binding_matches_form(&self, binding: &ManufacturerSpecBinding) -> Vec<String> {
        let mut diffs = Vec::new();
        if binding.manufacturer.trim() != self.oem_vendor.trim() {
            diffs.push("Hersteller geaendert".into());
        }
        if binding.product_family.trim() != self.oem_product_family.trim() {
            diffs.push("Produktfamilie geaendert".into());
        }
        if binding.product_code.trim() != self.oem_product_code.trim() {
            diffs.push("Produktkennung geaendert".into());
        }
        if binding.product_revision.trim() != self.oem_product_revision.trim() {
            diffs.push("Produktrevision geaendert".into());
        }
        if binding.datasheet_ref.trim() != self.oem_datasheet_ref.trim() {
            diffs.push("Datenblatt-Referenz geaendert".into());
        }
        if (binding.max_rpm.0 - self.oem_max_rpm).abs() > 1e-6 {
            diffs.push("OEM max_rpm geaendert".into());
        }
        if (binding.max_axial_draw_force_n.0 - self.oem_max_axial_draw_force_kn * 1_000.0).abs()
            > 1e-3
        {
            diffs.push("OEM max. Axial-Zugkraft geaendert".into());
        }
        let form_clamp_n = (self.oem_max_clamping_force_kn > 0.0)
            .then_some(self.oem_max_clamping_force_kn * 1_000.0);
        if !opt_f64_approx_eq(binding.max_clamping_force_n.map(|f| f.0), form_clamp_n) {
            diffs.push("OEM max. Spannkraft geaendert".into());
        }
        let form_dmin =
            (self.oem_min_workpiece_od_mm > 0.0).then_some(self.oem_min_workpiece_od_mm);
        if !opt_f64_approx_eq(binding.min_workpiece_od_mm.map(|l| l.0), form_dmin) {
            diffs.push("OEM Min. Werkstueck-AD geaendert".into());
        }
        let form_dmax =
            (self.oem_max_workpiece_od_mm > 0.0).then_some(self.oem_max_workpiece_od_mm);
        if !opt_f64_approx_eq(binding.max_workpiece_od_mm.map(|l| l.0), form_dmax) {
            diffs.push("OEM Max. Werkstueck-AD geaendert".into());
        }
        match &binding.provenance {
            ManufacturerSpecProvenance::VerifiedSourceDocument(doc) => {
                if doc.source_media_type.trim() != self.oem_source_media_type.trim() {
                    diffs.push("Dateityp geaendert".into());
                }
                if doc.source_units.trim() != self.oem_source_units.trim() {
                    diffs.push("Einheitensystem geaendert".into());
                }
                if doc.verified_by.trim() != self.oem_verified_by.trim() {
                    diffs.push("Pruefer geaendert".into());
                }
                if doc.verified_date_iso.trim() != self.oem_verified_date_iso.trim() {
                    diffs.push("Pruefdatum geaendert".into());
                }
                let live_file_name = Path::new(self.oem_source_file_path.trim())
                    .file_name()
                    .and_then(|n| n.to_str())
                    .unwrap_or(self.oem_source_file_path.trim());
                if !live_file_name.is_empty() && doc.source_uri_or_filename.trim() != live_file_name
                {
                    diffs.push("Quelldateipfad geaendert".into());
                }
            }
            _ => diffs.push("Bindung ist kein verifiziertes Quelldokument".into()),
        }
        diffs
    }

    /// Builds the active optional [`ManufacturerSpecBinding`] strictly from explicit user inputs
    /// and provenance — NEVER silently fabricating defaults (`TOPlus`, `Rev. 2026`, `0.4x`,
    /// `4..120 mm`, or self-hashed datasheet claims).
    pub fn build_manufacturer_spec(&self) -> Result<Option<ManufacturerSpecBinding>, String> {
        match self.oem_spec_mode {
            OemSpecMode::None => Ok(None),
            OemSpecMode::ManualAssumption => {
                let mut errs = Vec::new();
                if self.oem_vendor.trim().is_empty() {
                    errs.push("Hersteller fehlt.".to_string());
                }
                if self.oem_product_family.trim().is_empty() {
                    errs.push("Produktfamilie fehlt.".to_string());
                }
                if self.oem_product_code.trim().is_empty() {
                    errs.push("Produktkennung fehlt.".to_string());
                }
                if self.oem_product_revision.trim().is_empty() {
                    errs.push("Produktrevision fehlt.".to_string());
                }
                if self.oem_assumption_note.trim().is_empty() {
                    errs.push("Annahme-Notiz (oem_assumption_note) fehlt.".to_string());
                }
                if !self.oem_max_rpm.is_finite() || self.oem_max_rpm <= 0.0 {
                    errs.push("OEM max_rpm muss endlich und > 0 rpm sein.".to_string());
                }
                if !self.oem_max_axial_draw_force_kn.is_finite()
                    || self.oem_max_axial_draw_force_kn <= 0.0
                {
                    errs.push("OEM max. Axial-Zugkraft muss endlich und > 0 kN sein.".to_string());
                }
                let max_clamping_force_n = match opt_positive_kn_to_force_n(
                    self.oem_max_clamping_force_kn,
                    "OEM max. Spannkraft",
                ) {
                    Ok(v) => v,
                    Err(e) => {
                        errs.push(e);
                        None
                    }
                };
                let min_workpiece_od_mm =
                    match opt_positive_mm(self.oem_min_workpiece_od_mm, "OEM Min. Werkstueck-AD") {
                        Ok(v) => v,
                        Err(e) => {
                            errs.push(e);
                            None
                        }
                    };
                let max_workpiece_od_mm =
                    match opt_positive_mm(self.oem_max_workpiece_od_mm, "OEM Max. Werkstueck-AD") {
                        Ok(v) => v,
                        Err(e) => {
                            errs.push(e);
                            None
                        }
                    };
                if let (Some(dmin), Some(dmax)) = (min_workpiece_od_mm, max_workpiece_od_mm) {
                    if dmin.0 > dmax.0 {
                        errs.push("OEM Min. Werkstueck-AD > OEM Max. Werkstueck-AD.".to_string());
                    }
                }
                if !errs.is_empty() {
                    return Err(format!(
                        "Manuelle Hersteller-Annahme unvollstaendig: {}",
                        errs.join(" ")
                    ));
                }
                let ref_label = if self.oem_datasheet_ref.trim().is_empty() {
                    "KEIN-DATENBLATT (Manuelle Annahme)".to_string()
                } else {
                    self.oem_datasheet_ref.trim().to_string()
                };
                let binding = ManufacturerSpecBinding {
                    manufacturer: self.oem_vendor.trim().to_string(),
                    product_family: self.oem_product_family.trim().to_string(),
                    product_code: self.oem_product_code.trim().to_string(),
                    product_revision: self.oem_product_revision.trim().to_string(),
                    datasheet_ref: ref_label,
                    spec_sha256: String::new(),
                    max_rpm: Rpm(self.oem_max_rpm),
                    max_axial_draw_force_n: ForceN(self.oem_max_axial_draw_force_kn * 1_000.0),
                    max_clamping_force_n,
                    min_workpiece_od_mm,
                    max_workpiece_od_mm,
                    provenance: ManufacturerSpecProvenance::ManualAssumption {
                        note: self.oem_assumption_note.trim().to_string(),
                    },
                }
                .with_computed_hash();
                let integ_errs = binding.validate_integrity();
                if !integ_errs.is_empty() {
                    return Err(integ_errs.join("; "));
                }
                Ok(Some(binding))
            }
            OemSpecMode::VerifiedSourceDocument => {
                if let Some(ref err) = self.oem_verification_error {
                    return Err(format!("Datenblatt-Verifizierung fehlgeschlagen: {err}"));
                }
                let Some(ref binding) = self.oem_verified_binding else {
                    return Err(
                        "Modus 'Verifiziertes Hersteller-Datenblatt' aktiv, aber noch keine lokale Quelldatei verifiziert gebunden."
                            .into(),
                    );
                };
                if !binding.is_verified_source_document() {
                    let mut errs = binding.validate_integrity();
                    errs.extend(binding.validate_provenance_for_release());
                    return Err(format!(
                        "Gebundenes Hersteller-Datenblatt ungueltig: {}",
                        errs.join("; ")
                    ));
                }
                let mismatches = self.verified_binding_matches_form(binding);
                if !mismatches.is_empty() {
                    return Err(format!(
                        "Eingabefelder weichen von verifizierter Quelldatei ab ({}) — bitte erneut pruefen & binden.",
                        mismatches.join(", ")
                    ));
                }
                Ok(Some(binding.clone()))
            }
        }
    }

    fn assemble_effective_workholding_req(&self) -> Result<WorkholdingRequirements, String> {
        let spec = self.build_manufacturer_spec()?;
        let mut req = self.workholding_req.clone();
        req.manufacturer_spec = spec;
        Ok(req)
    }

    /// Single source of truth for validated [`WorkholdingRequirements`] (including any active
    /// OEM specification binding). Fails closed on invalid or contradictory requirements.
    pub fn effective_workholding_requirements(&self) -> Result<WorkholdingRequirements, String> {
        let req = self.assemble_effective_workholding_req()?;
        req.validate()?;
        Ok(req)
    }

    /// Single source of truth for [`EngineeringScenario`] built from the exact same live
    /// requirement and OEM inputs as [`Self::effective_workholding_requirements`].
    pub fn build_engineering_scenario(&self) -> Result<EngineeringScenario, String> {
        let req = self.assemble_effective_workholding_req()?;
        Ok(EngineeringScenario {
            operating_rpm: req.operating_rpm,
            manufacturer_max_rpm: Some(req.manufacturer_max_rpm),
            manufacturer_spec: req.manufacturer_spec,
            delta_temp_k: req.delta_temp_k,
            cutting_torque: req.cutting_torque,
            workpiece_od: req.workpiece_od,
            workpiece_id: req.workpiece_id,
            workpiece_material: req.workpiece_material,
            workpiece_friction_mu: req.workpiece_friction_mu,
            friction_uncertainty_pct: req.friction_uncertainty_pct,
            min_wall: req.min_wall_thickness_mm,
            target_max_tir_um: req.max_runout_um,
            bearing_stiffness_n_mm: req.bearing_stiffness_n_mm,
            ..EngineeringScenario::default()
        })
    }

    fn raw_form_oem_digest(&self) -> String {
        #[derive(Serialize)]
        struct RawOemPayload<'a> {
            mode: OemSpecMode,
            vendor: &'a str,
            family: &'a str,
            code: &'a str,
            rev: &'a str,
            datasheet_ref: &'a str,
            max_rpm: f64,
            max_axial_kn: f64,
            max_clamp_kn: f64,
            min_od: f64,
            max_od: f64,
            note: &'a str,
            file_path: &'a str,
            media_type: &'a str,
            units: &'a str,
            verified_by: &'a str,
            verified_date: &'a str,
            bound_sha: Option<&'a str>,
            err: Option<&'a str>,
        }
        ContentHash::from_json(&RawOemPayload {
            mode: self.oem_spec_mode,
            vendor: self.oem_vendor.trim(),
            family: self.oem_product_family.trim(),
            code: self.oem_product_code.trim(),
            rev: self.oem_product_revision.trim(),
            datasheet_ref: self.oem_datasheet_ref.trim(),
            max_rpm: self.oem_max_rpm,
            max_axial_kn: self.oem_max_axial_draw_force_kn,
            max_clamp_kn: self.oem_max_clamping_force_kn,
            min_od: self.oem_min_workpiece_od_mm,
            max_od: self.oem_max_workpiece_od_mm,
            note: self.oem_assumption_note.trim(),
            file_path: self.oem_source_file_path.trim(),
            media_type: self.oem_source_media_type.trim(),
            units: self.oem_source_units.trim(),
            verified_by: self.oem_verified_by.trim(),
            verified_date: self.oem_verified_date_iso.trim(),
            bound_sha: self
                .oem_verified_binding
                .as_ref()
                .map(|b| b.field_integrity_sha256()),
            err: self.oem_verification_error.as_deref(),
        })
        .0
    }

    fn live_brep_v3_sha(&self, ctrl: &DocumentController) -> String {
        if ctrl.geometry_stale {
            return "STALE_GEOMETRY".to_string();
        }
        let Some(ref solid) = ctrl.solid else {
            return "NO_SOLID".to_string();
        };
        let canonical = match solid.canonical_brep_sha256() {
            Ok(h) => h,
            Err(_) => return "INVALID_SOLID".to_string(),
        };
        if let Ok(cache) = self.brep_v3_cache.try_borrow() {
            if let Some(ref entry) = *cache {
                if entry.canonical_solid_sha == canonical {
                    return entry.brep_v3_sha.clone();
                }
            }
        }
        let v3 = match compute_brep_solid_fingerprint_v3(solid) {
            Ok(h) => h,
            Err(_) => return "INVALID_BREP_FINGERPRINT".to_string(),
        };
        if let Ok(mut cache) = self.brep_v3_cache.try_borrow_mut() {
            *cache = Some(BrepFingerprintCacheEntry {
                canonical_solid_sha: canonical,
                brep_v3_sha: v3.clone(),
            });
        }
        v3
    }

    /// Computes the live immutable [`OptimizeEvidenceIdentity`] for the active document, B-Rep,
    /// optional active FEM certificate, live scenario/OEM inputs, and selected validation policy.
    pub fn compute_live_evidence_identity(
        &self,
        ctrl: &DocumentController,
        active_fem_cert_sha256: Option<&str>,
    ) -> OptimizeEvidenceIdentity {
        let model_revision_sha256 = ContentHash::from_json(&ctrl.doc).0;
        let brep_solid_sha256 = self.live_brep_v3_sha(ctrl);
        let scenario_sha256 = match self.build_engineering_scenario() {
            Ok(scenario) => scenario.scenario_digest_sha256(),
            Err(_) => {
                #[derive(Serialize)]
                struct InvalidScenarioDigest<'a> {
                    req: &'a WorkholdingRequirements,
                    oem_raw: String,
                }
                let raw = ContentHash::from_json(&InvalidScenarioDigest {
                    req: &self.workholding_req,
                    oem_raw: self.raw_form_oem_digest(),
                })
                .0;
                format!("INVALID:{raw}")
            }
        };
        OptimizeEvidenceIdentity::compute(
            ctrl.doc.name.clone(),
            model_revision_sha256,
            brep_solid_sha256,
            active_fem_cert_sha256.map(str::to_string),
            scenario_sha256,
            self.policy_choice,
        )
    }

    /// Computes the live immutable [`WorkholdingRunIdentity`] for the current workholding
    /// requirements, OEM binding, and selected validation policy.
    pub fn compute_live_workholding_identity(&self) -> WorkholdingRunIdentity {
        let requirements_sha256 = match self.assemble_effective_workholding_req() {
            Ok(req) => req.compute_digest_sha256(),
            Err(_) => {
                #[derive(Serialize)]
                struct InvalidReqDigest<'a> {
                    req: &'a WorkholdingRequirements,
                    oem_raw: String,
                }
                let raw = ContentHash::from_json(&InvalidReqDigest {
                    req: &self.workholding_req,
                    oem_raw: self.raw_form_oem_digest(),
                })
                .0;
                format!("INVALID:{raw}")
            }
        };
        WorkholdingRunIdentity::compute(requirements_sha256, self.policy_choice)
    }

    /// Evaluates live Frame-0 freshness for BOTH the active document's Evidence Graph and the
    /// separate Workholding Optimization report against live model/B-Rep/FEM/scenario/OEM/policy
    /// state. Called before rendering badges/buttons in `ui_optimize_lab` and callable directly
    /// from `app.rs` on every input, OEM, policy, model, FEM, Undo/Redo, or document switch event.
    pub fn evaluate_live_freshness(
        &mut self,
        ctrl: &DocumentController,
        active_fem_cert_sha256: Option<&str>,
    ) -> OptimizeFreshnessSummary {
        let live_evidence_identity =
            self.compute_live_evidence_identity(ctrl, active_fem_cert_sha256);
        let live_workholding_identity = self.compute_live_workholding_identity();
        let scenario_validation_err = self.build_engineering_scenario().err();
        let workholding_validation_err = self.effective_workholding_requirements().err();
        let live_policy = self.selected_validation_policy();
        let live_policy_digest = live_policy.policy_digest_sha256();

        // 1. Evaluate active document Evidence Graph freshness
        let mut ev_reasons = Vec::new();
        let mut evidence_scenario_only_drifted = false;
        if let Some(ref eg) = self.evidence_graph {
            if let Some(ref captured) = self.evidence_captured_identity {
                for r in captured.diff_reasons_de(&live_evidence_identity) {
                    push_unique(&mut ev_reasons, r);
                }
                evidence_scenario_only_drifted =
                    captured.scenario_only_changed(&live_evidence_identity);
            }
            if !eg.verify_certificate_integrity() {
                push_unique(
                    &mut ev_reasons,
                    "Graph-Zertifikat beschaedigt oder manipuliert",
                );
            }
            if ctrl.solid.is_none() || ctrl.geometry_stale {
                push_unique(
                    &mut ev_reasons,
                    "Kein gueltiger aktueller 3D-B-Rep-Koerper vorhanden",
                );
            }
            if eg.part_name != ctrl.doc.name {
                push_unique(
                    &mut ev_reasons,
                    format!(
                        "Evidence Graph gehoert zu anderem Dokument ('{}' != '{}')",
                        eg.part_name, ctrl.doc.name
                    ),
                );
            }
            if !eg.fem_brep_solid_sha256.is_empty()
                && eg.fem_brep_solid_sha256 != live_evidence_identity.brep_solid_sha256
            {
                push_unique(
                    &mut ev_reasons,
                    "3D-B-Rep-Solid-Hash weicht vom Evidence Graph ab",
                );
            }
            if !eg.scenario_sha256.is_empty()
                && eg.scenario_sha256 != live_evidence_identity.scenario_sha256
            {
                push_unique(
                    &mut ev_reasons,
                    "Betriebsszenario, Anforderungen oder OEM-Spezifikation geaendert",
                );
                if self.evidence_captured_identity.is_none()
                    && eg.part_name == ctrl.doc.name
                    && !eg.fem_brep_solid_sha256.is_empty()
                    && eg.fem_brep_solid_sha256 == live_evidence_identity.brep_solid_sha256
                {
                    evidence_scenario_only_drifted = true;
                }
            }
            if let Some(ref err) = scenario_validation_err {
                push_unique(&mut ev_reasons, format!("Ungueltige Eingaben/OEM: {err}"));
            }
            let fem_stale = eg
                .nodes
                .get(NODE_STRUCTURAL_FEM)
                .is_some_and(|n| n.status == EvidenceStatus::Stale);
            if fem_stale {
                push_unique(
                    &mut ev_reasons,
                    "NODE_STRUCTURAL_FEM ist veraltet (Modell, Werkstoff, Lastfall oder Netzkonfiguration geaendert)",
                );
            }
            let stale_other: Vec<String> = eg
                .nodes
                .values()
                .filter(|n| n.status == EvidenceStatus::Stale && n.id.0 != NODE_STRUCTURAL_FEM)
                .map(|n| n.id.0.clone())
                .collect();
            if !stale_other.is_empty() {
                push_unique(
                    &mut ev_reasons,
                    format!("Veraltete Evidenzknoten: {}", stale_other.join(", ")),
                );
            }
            // Keep release_decision synchronized with live policy & NEVER leave release_allowed=true when stale!
            let mut live_decision = eg.evaluate_release(&live_policy);
            if !ev_reasons.is_empty() {
                live_decision.release_allowed = false;
                live_decision.policy_report.compliant = false;
                if !live_decision
                    .policy_report
                    .violations
                    .iter()
                    .any(|v| v.code == "EVIDENCE_STALE")
                {
                    live_decision.policy_report.violations.insert(
                        0,
                        PolicyViolation {
                            node_id: NODE_RELEASE_GATE.to_string(),
                            code: "EVIDENCE_STALE".to_string(),
                            message_de: ev_reasons.join(" | "),
                        },
                    );
                }
            }
            self.release_decision = Some(live_decision);
        }
        self.evidence_stale_reasons = ev_reasons;

        // 2. Evaluate separate Workholding Optimization report freshness
        let mut wh_reasons = Vec::new();
        if let Some(ref wr) = self.workholding_report {
            if let Some(ref captured) = self.workholding_captured_identity {
                for r in captured.diff_reasons_de(&live_workholding_identity) {
                    push_unique(&mut wh_reasons, r);
                }
            }
            if !wr.requirements_sha256.is_empty()
                && wr.requirements_sha256 != live_workholding_identity.requirements_sha256
            {
                push_unique(
                    &mut wh_reasons,
                    "Spannmittel-Anforderungen oder OEM-Spezifikation geaendert",
                );
            }
            if !wr.policy_digest_sha256.is_empty() && wr.policy_digest_sha256 != live_policy_digest
            {
                push_unique(
                    &mut wh_reasons,
                    format!(
                        "Freigabe-Policy des Berichts ('{}') weicht von gewaehlter Policy ('{}') ab",
                        wr.policy_name, live_policy.name
                    ),
                );
            }
            if let Some(ref err) = workholding_validation_err {
                push_unique(
                    &mut wh_reasons,
                    format!("Ungueltige Spannmittel-Anforderungen/OEM: {err}"),
                );
            }
        }
        self.workholding_stale_reasons = wh_reasons;

        let evidence_banner_status = self.evidence_graph.as_ref().map(|eg| {
            classify_evidence_banner_status(
                eg,
                self.policy_choice,
                self.release_decision.as_ref(),
                &self.evidence_stale_reasons,
            )
        });
        let evidence_is_fresh = self.evidence_graph.is_some()
            && self.evidence_stale_reasons.is_empty()
            && evidence_banner_status != Some(EvidenceBannerStatus::StaleNotReleasable);
        let workholding_is_fresh =
            self.workholding_report.is_some() && self.workholding_stale_reasons.is_empty();

        OptimizeFreshnessSummary {
            live_evidence_identity,
            live_workholding_identity,
            evidence_is_fresh,
            evidence_scenario_only_drifted,
            workholding_is_fresh,
            evidence_banner_status,
        }
    }

    /// Returns `Ok(candidate_id)` ONLY when the Workholding Optimization report is present,
    /// fresh, not currently computing, requirements/OEM are valid, AND the selected candidate ID
    /// exists in the current report and passed Stage-3 geometry/screening checks.
    pub fn can_load_selected_workholding_candidate(&self) -> Result<&str, String> {
        if self.workholding_job_running {
            return Err("Spannmittel-Optimierung laeuft noch im Hintergrund.".into());
        }
        let Some(ref wr) = self.workholding_report else {
            return Err("Noch kein Spannmittel-Bericht berechnet.".into());
        };
        if !self.workholding_stale_reasons.is_empty() {
            return Err(format!(
                "Spannmittel-Bericht ist veraltet: {}",
                self.workholding_stale_reasons.join(" | ")
            ));
        }
        if let Err(err) = self.effective_workholding_requirements() {
            return Err(format!("Ungueltige Anforderungen/OEM: {err}"));
        }
        let Some(cid) = self
            .selected_candidate_id
            .as_deref()
            .or(wr.best_candidate_id.as_deref())
        else {
            return Err("Kein gueltiger Spannmittel-Kandidat ausgewaehlt.".into());
        };
        let Some(fin) = wr.find_finalist(cid) else {
            return Err(format!(
                "Ausgewaehlter Kandidat '{cid}' existiert nicht im aktuellen Bericht."
            ));
        };
        if !fin.screening_passed {
            return Err(format!(
                "Kandidat '{cid}' hat das Geometrie-/Analytik-Screening nicht bestanden."
            ));
        }
        if !fin.exact_mass_kg.is_finite() || fin.exact_mass_kg <= 0.0 {
            return Err(format!(
                "Kandidat '{cid}' besitzt keine gueltige B-Rep-Masse."
            ));
        }
        Ok(cid)
    }

    /// Installs a freshly computed active-document Evidence Graph together with its immutable
    /// captured identity and policy-evaluated release decision.
    pub fn install_evidence_graph(
        &mut self,
        graph: EngineeringEvidenceGraph,
        decision: ReleaseDecision,
        identity: OptimizeEvidenceIdentity,
        summary_note: impl Into<String>,
    ) {
        self.evidence_graph = Some(graph);
        self.release_decision = Some(decision);
        self.evidence_captured_identity = Some(identity);
        self.evidence_stale_reasons.clear();
        self.evidence_job_running = false;
        self.last_refresh_summary = Some(summary_note.into());
        self.last_discarded_stale_notice = None;
        self.last_error = None;
    }

    /// Installs a freshly computed Workholding Optimization report strictly inside
    /// `self.workholding_report` — NEVER overwriting the active document's `self.evidence_graph`.
    pub fn install_workholding_report(
        &mut self,
        report: WorkholdingOptimizationReport,
        identity: WorkholdingRunIdentity,
    ) {
        self.selected_candidate_id = report.best_candidate_id.clone().or_else(|| {
            report
                .finalists
                .iter()
                .find(|f| f.screening_passed)
                .map(|f| f.params.candidate_id.clone())
        });
        self.workholding_report = Some(report);
        self.workholding_captured_identity = Some(identity);
        self.workholding_stale_reasons.clear();
        self.workholding_job_running = false;
        self.last_discarded_stale_notice = None;
        self.last_error = None;
    }

    /// Fail-closed handler when a workholding run errors: clears any stale prior report & winner
    /// so an outdated report can NEVER be adopted as current.
    pub fn clear_workholding_report_on_error(&mut self, error: impl Into<String>) {
        self.workholding_report = None;
        self.workholding_captured_identity = None;
        self.workholding_stale_reasons.clear();
        self.selected_candidate_id = None;
        self.workholding_job_running = false;
        self.last_error = Some(error.into());
    }

    /// Records explicit cancellation of an in-flight Evidence Graph background refresh.
    pub fn mark_evidence_job_cancelled(&mut self, notice: impl Into<String>) {
        self.evidence_job_running = false;
        self.last_discarded_stale_notice = Some(notice.into());
    }

    /// Records explicit cancellation of an in-flight Workholding Optimization background run.
    pub fn mark_workholding_job_cancelled(&mut self, notice: impl Into<String>) {
        self.workholding_job_running = false;
        self.last_discarded_stale_notice = Some(notice.into());
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OptimizeAction {
    None,
    BackTo3D,
    SwitchMode(CenterMode),
    RefreshSnapshot,
    UndoLast,
    RunAutoBalance,
    /// Step 1 (Dry-Run, 0 mutation, 0 Undo): builds a read-only `ToleranceOptimizationPlan` from
    /// the current fresh 360-deg scan (or computes a fresh bound scan if none exists yet).
    PreviewTolerancePlan,
    /// Explicitly recomputes a fresh bound 360-deg scan and then creates a read-only Dry-Run plan.
    RunFreshScanAndPreviewTolerancePlan,
    /// Step 2 (Explicit confirmation): applies ONLY the checked `spec_id` entries via
    /// `apply_tolerance_optimizations_confirmed` (empty / blocked / unbound / stale -> 0 mutation).
    ConfirmApplyTolerances(Vec<String>),
    /// Explicitly discards the staged dry-run tolerance plan (`0` mutation, `0` Undo).
    CancelTolerancePlan,
    /// Legacy one-shot entrypoint (strictly guarded against stale scans!).
    #[cfg(test)]
    RunApplyTolerances,
    RunAddKssChannels,
    RunMaterialAndParams,
    /// Binds a local manufacturer datasheet file via SHA-256 verification.
    /// `None` requests a native file picker; `Some(path)` verifies the explicit path directly.
    BindOemDatasheetFile(Option<String>),
    /// Re-verifies the already bound local OEM datasheet file bytes on disk.
    ReverifyOemDatasheetFile,
    RefreshEvidenceGraph,
    CancelBackgroundEvidence,
    RunWorkholdingMultiFidelity,
    CancelBackgroundWorkholding,
    /// Adopts a specific validated concept/draft candidate ID from the current fresh report.
    LoadWorkholdingCandidate(String),
    /// Explicitly confirms/refreshes drifted linked external CAD source(s).
    ConfirmLinkedSourceRefresh,
}

pub fn ui_optimize_lab(
    state: &mut OptimizeLabState,
    ui: &mut egui::Ui,
    ctrl: &DocumentController,
    latest_scan: Option<&ToleranceScanReport>,
    latest_scan_stale_reasons: &[String],
    active_fem_cert_sha256: Option<&str>,
) -> OptimizeAction {
    state.sync_from_controller(ctrl);
    let mut action = OptimizeAction::None;
    let has_solid = ctrl.solid.is_some();
    let can_undo = ctrl.undo.can_undo() || ctrl.has_modified_transaction();

    let nav = draw_studio_header(
        ui,
        "Bauteil-Optimierer (Closed-Loop Aendern & Verbessern)",
        "Direkte parametrische 3D-Bauteil-Verbesserung mit automatischem Undo-Snapshot, OCCT-Rebuild & Vorher/Nachher-Nachweis",
        Some(("Messlabor & Wuchten ->", CenterMode::Metrology)),
    );
    match nav {
        StudioNavAction::None => {}
        StudioNavAction::BackTo3D => return OptimizeAction::BackTo3D,
        StudioNavAction::SwitchMode(m) => return OptimizeAction::SwitchMode(m),
    }

    ui.add_space(8.0);

    // Top Live Status Bar: Current PartEngineeringSnapshot + Refresh + Undo
    let tk = active_theme_tokens();
    Frame::NONE
        .fill(tk.surface_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(12, 8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal_wrapped(|ui| {
                ui.strong(RichText::new("Aktueller Bauteil-Status:").color(tk.text_primary));
                if let Some(ref snap) = state.current_snapshot {
                    if state.snapshot_mesh_rev != ctrl.mesh_revision {
                        ui.colored_label(tk.accent_warning, RichText::new("(veraltet)").small());
                    }
                    ui.label(format!("Masse: {:.3} kg", snap.mass_kg));
                    ui.separator();
                    ui.label(format!("e: {:.1} um", snap.eccentricity_um));
                    ui.separator();
                    let eff_g = snap.balancing_g_mm_s.max(snap.dynamic_g_mm_s);
                    let g_col = if eff_g <= state.balance_cfg.target_grade.max_mm_s() {
                        tk.accent_success
                    } else {
                        tk.accent_primary
                    };
                    ui.colored_label(
                        g_col,
                        RichText::new(format!(
                            "G_stat: {:.2} / G_dyn: {:.2} mm/s ({})",
                            snap.balancing_g_mm_s, snap.dynamic_g_mm_s, snap.balancing_grade
                        ))
                        .strong(),
                    );
                    ui.separator();
                    ui.label(format!("TIR: {:.1} um", snap.max_radial_runout_um));
                    ui.separator();
                    ui.label(format!("KSS: {:.1} l/min", snap.kss_flow_l_min));
                    ui.separator();
                    ui.label(format!("PMI: {}", snap.pmi_gdt_count));
                } else {
                    ui.label(
                        RichText::new(
                            "Noch kein Snapshot erfasst - klicke 'Zustand aktualisieren'",
                        )
                        .small()
                        .color(tk.text_muted),
                    );
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let undo_btn = egui::Button::new(
                        RichText::new("Letzte Optimierung rueckgaengig (Undo)")
                            .strong()
                            .color(if can_undo {
                                tk.accent_primary
                            } else {
                                tk.disabled_text
                            }),
                    )
                    .stroke(Stroke::new(
                        1.0_f32,
                        if can_undo {
                            tk.accent_primary
                        } else {
                            tk.border
                        },
                    ))
                    .corner_radius(CornerRadius::same(4));
                    if ui.add_enabled(can_undo, undo_btn).clicked() {
                        action = OptimizeAction::UndoLast;
                    }
                    if ui
                        .add_enabled(
                            has_solid,
                            egui::Button::new(
                                RichText::new("Zustand aktualisieren")
                                    .strong()
                                    .color(tk.accent_info),
                            ),
                        )
                        .clicked()
                    {
                        action = OptimizeAction::RefreshSnapshot;
                    }
                });
            });
        });

    ui.add_space(10.0);

    ui.columns(2, |cols| {
        // Left Column: 4 Clean Parametric Optimization Action Cards
        // Card 1: Auto-Auswuchten (ISO 1940-1)
        studio_card(&mut cols[0], "1. Auto-Auswuchten (ISO 1940-1)", |ui| {
            egui::Grid::new("opt_bal_grid")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Drehzahl / Achse:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.balance_cfg.rpm)
                                .speed(100.0)
                                .range(100.0..=30_000.0)
                                .suffix(" 1/min"),
                        );
                        for ax in [BalancingAxis::X, BalancingAxis::Y, BalancingAxis::Z] {
                            ui.selectable_value(&mut state.balance_cfg.axis, ax, ax.label());
                        }
                    });
                    ui.end_row();

                    ui.label("Ziel-Wuchtguete:");
                    egui::ComboBox::from_id_salt("opt_bal_grade_cb")
                        .selected_text(state.balance_cfg.target_grade.label())
                        .width(110.0)
                        .show_ui(ui, |ui| {
                            for g in ALL_ISO1940_GRADES {
                                ui.selectable_value(
                                    &mut state.balance_cfg.target_grade,
                                    g,
                                    format!("{} (<= {:.1} mm/s)", g.label(), g.max_mm_s()),
                                );
                            }
                        });
                    ui.end_row();

                    ui.label("Max. Bohrung / Tiefe:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.balance_cfg.max_hole_dia_mm)
                                .prefix("D ")
                                .speed(0.5)
                                .range(4.0..=30.0)
                                .suffix(" mm"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut state.balance_cfg.max_hole_depth_mm)
                                .prefix("T ")
                                .speed(0.5)
                                .range(3.0..=100.0)
                                .suffix(" mm"),
                        );
                    });
                    ui.end_row();
                });

            ui.checkbox(
                &mut state.balance_cfg.drill_from_top,
                "Von Stirnseite oben bohren (statt Spindelseite unten)",
            );
            ui.add_space(4.0);
            let btn = egui::Button::new(
                RichText::new("Wuchtbohrung automatisch einbauen")
                    .strong()
                    .color(Color32::WHITE),
            )
            .fill(tk.selection_fill)
            .corner_radius(CornerRadius::same(4));
            if ui.add_enabled(has_solid, btn).clicked() {
                action = OptimizeAction::RunAutoBalance;
            }
        });

        cols[0].add_space(8.0);

        // Card 2: Angst-Toleranzen pruefen (Dry-Run) & explizit bestaetigt uebernehmen
        studio_card(
            &mut cols[0],
            "2. Angst-Toleranzen pruefen & bestaetigt uebernehmen (PMI)",
            |ui| {
                let scan_is_stale = latest_scan.is_some() && !latest_scan_stale_reasons.is_empty();
                if scan_is_stale {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(
                                    "VERALTET / STALE - 360-Grad Scan ist veraltet und wird NICHT wiederverwendet!",
                                )
                                .small()
                                .strong(),
                            );
                            for r in latest_scan_stale_reasons {
                                ui.label(
                                    RichText::new(format!("- {}", sanitize_ui_text(r)))
                                        .small()
                                        .color(tk.text_primary),
                                );
                            }
                        });
                } else if let Some(rep) = latest_scan {
                    let actionable = rep
                        .items
                        .iter()
                        .filter(|it| {
                            matches!(
                                it.traffic_light,
                                TrafficLight::GreenLoosen | TrafficLight::RedOverconstrained
                            )
                        })
                        .count();
                    let failed_bindings: Vec<_> = rep
                        .target_binding_reports
                        .iter()
                        .filter(|r| !r.is_bound_verified())
                        .collect();
                    let all_live_bound = rep.all_tolerances_bound && failed_bindings.is_empty();
                    let bound_note = if all_live_bound {
                        "CAD-gebunden (BoundVerified)"
                    } else if !failed_bindings.is_empty() {
                        "BINDUNGSFEHLER / UNGUELTIGES ZIEL"
                    } else {
                        "Vorlage/Override/Ungebunden"
                    };
                    ui.label(
                        RichText::new(format!(
                            "Aktueller 360-Grad Scan ('{}', {}, Seed {}): {} GRUEN/Doppelpassungs-Empfehlungen (~{:.0}% geschaetzte Ersparnis, unverbindlich).",
                            sanitize_ui_text(&rep.assembly_name),
                            bound_note,
                            rep.halton_seed,
                            actionable,
                            rep.total_safe_cost_saving_pct
                        ))
                        .small()
                        .color(if all_live_bound {
                            tk.accent_success
                        } else if !failed_bindings.is_empty() {
                            tk.accent_primary
                        } else {
                            tk.accent_warning
                        }),
                    );
                    if !failed_bindings.is_empty() {
                        Frame::NONE
                            .fill(tk.error_bg)
                            .stroke(Stroke::new(1.1_f32, tk.accent_primary))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(8, 4))
                            .show(ui, |ui| {
                                for tbr in failed_bindings.iter().take(4) {
                                    let (st_lbl, st_col) =
                                        tolerance_target_validation_badge(tbr.status);
                                    let name = if !tbr.spec_name.is_empty() {
                                        tbr.spec_name.as_str()
                                    } else {
                                        tbr.spec_id.as_deref().unwrap_or("-")
                                    };
                                    ui.colored_label(
                                        st_col,
                                        RichText::new(format!(
                                            "[{st_lbl}] {}: {}",
                                            sanitize_ui_text(name),
                                            sanitize_ui_text(&tbr.detail)
                                        ))
                                        .small(),
                                    );
                                }
                            });
                    }
                } else {
                    ui.label(
                        RichText::new(
                            "Kein aktiver Scan-Bericht vorhanden - 'Vorschlag pruefen (Dry-Run)' fuehrt zunaechst einen schreibgeschuetzten Scan aus (0 Mutation, 0 Undo).",
                        )
                        .small()
                        .color(tk.text_muted),
                    );
                }

                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    if scan_is_stale {
                        let rescan_btn = egui::Button::new(
                            RichText::new("Frischen Scan & Vorschlag pruefen (Dry-Run)")
                                .strong()
                                .color(Color32::WHITE),
                        )
                        .fill(tk.info_button_fill)
                        .corner_radius(CornerRadius::same(4));
                        if ui.add_enabled(has_solid, rescan_btn).clicked() {
                            action = OptimizeAction::RunFreshScanAndPreviewTolerancePlan;
                        }
                    } else {
                        let preview_btn = egui::Button::new(
                            RichText::new("Vorschlag pruefen (Dry-Run)")
                                .strong()
                                .color(Color32::WHITE),
                        )
                        .fill(tk.info_button_fill)
                        .corner_radius(CornerRadius::same(4));
                        if ui.add_enabled(has_solid, preview_btn).clicked() {
                            action = OptimizeAction::PreviewTolerancePlan;
                        }
                    }
                });

                ui.add_space(6.0);
                Frame::NONE
                    .fill(tk.warning_bg)
                    .stroke(Stroke::new(1.0_f32, tk.accent_warning))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(Margin::symmetric(8, 5))
                    .show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(sanitize_ui_text(TOLERANCE_OPT_DISCLAIMER_DE))
                                .small()
                                .strong(),
                        );
                    });

                if let Some(plan) = state.tolerance_plan.clone() {
                    ui.add_space(6.0);
                    let plan_is_stale = state.tolerance_plan_stale_reason.is_some()
                        || scan_is_stale
                        || plan.part_name != ctrl.doc.name;
                    if plan_is_stale {
                        let reason_txt = state
                            .tolerance_plan_stale_reason
                            .as_deref()
                            .unwrap_or("Dokument oder Scan geaendert");
                        Frame::NONE
                            .fill(tk.error_bg)
                            .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!(
                                        "PLAN VERALTET / STALE - Uebernahme gesperrt ({})",
                                        sanitize_ui_text(reason_txt)
                                    ))
                                    .small()
                                    .strong(),
                                );
                            });
                        ui.add_space(4.0);
                    }

                    ui.strong(
                        RichText::new(format!(
                            "Schritt 1 — Dry-Run Vorschlag ({} anwendbar | {} ungebunden | {} blockiert):",
                            plan.proposed_changes.len(),
                            plan.recommendations_without_target.len(),
                            plan.blocked_ambiguous_items.len()
                        ))
                        .small()
                        .color(tk.text_primary),
                    );
                    let short_fp = if plan.plan_fingerprint_sha256.len() >= 16 {
                        &plan.plan_fingerprint_sha256[..16]
                    } else if plan.plan_fingerprint_sha256.is_empty() {
                        "-"
                    } else {
                        plan.plan_fingerprint_sha256.as_str()
                    };
                    let plan_id_disp = if plan.plan_id.is_empty() {
                        "-"
                    } else {
                        plan.plan_id.as_str()
                    };
                    let policy_disp = if plan.policy_name.is_empty() {
                        "-"
                    } else {
                        plan.policy_name.as_str()
                    };
                    let unit_disp = if plan.unit_system.is_empty() {
                        "mm"
                    } else {
                        plan.unit_system.as_str()
                    };
                    Frame::NONE
                        .fill(tk.faint_bg)
                        .stroke(Stroke::new(1.0_f32, tk.border))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 4))
                        .show(ui, |ui| {
                            ui.horizontal_wrapped(|ui| {
                                if plan.read_only_preview {
                                    ui.colored_label(
                                        tk.accent_info,
                                        RichText::new("[READ-ONLY VORSCHAU | 0 Mutation]")
                                            .small()
                                            .strong(),
                                    );
                                }
                                ui.label(
                                    RichText::new(format!(
                                        "Plan-ID: {} | Plan-SHA256: {} | Policy: {} | Einheit: {}",
                                        sanitize_ui_text(plan_id_disp),
                                        sanitize_ui_text(short_fp),
                                        sanitize_ui_text(policy_disp),
                                        sanitize_ui_text(unit_disp),
                                    ))
                                    .small()
                                    .monospace()
                                    .color(tk.text_primary),
                                )
                                .on_hover_text(format!(
                                    "plan_fingerprint_sha256: {}",
                                    sanitize_ui_text(&plan.plan_fingerprint_sha256)
                                ));
                            });
                        });

                    if !plan.proposed_changes.is_empty() {
                        ui.horizontal_wrapped(|ui| {
                            if ui.small_button("Alle auswaehlen").clicked() {
                                for c in &plan.proposed_changes {
                                    state.tolerance_plan_confirmed_ids.insert(c.spec_id.clone());
                                }
                            }
                            if ui.small_button("Auswahl leeren").clicked() {
                                state.tolerance_plan_confirmed_ids.clear();
                            }
                        });
                        for change in &plan.proposed_changes {
                            let mut checked =
                                state.tolerance_plan_confirmed_ids.contains(&change.spec_id);
                            let target_label = match change.target_kind {
                                ToleranceChangeTargetKind::PmiDimension { step_entity_id } => {
                                    format!("PMI-Dim #{step_entity_id}")
                                }
                                ToleranceChangeTargetKind::PmiGdtExisting { gdt_index } => {
                                    format!("PMI-GD&T [{gdt_index}]")
                                }
                                ToleranceChangeTargetKind::PmiGdtNewBound => {
                                    "PMI-GD&T (neu)".to_string()
                                }
                            };
                            let target_detail = change
                                .binding_target
                                .as_ref()
                                .map(|t| t.canonical_summary())
                                .unwrap_or_else(|| "kein CAD-Ziel".into());
                            let (prov_lbl, prov_col) =
                                tolerance_provenance_badge(change.provenance);
                            let cb_label = format!(
                                "{} | {} ({}) | {:.4} -> {:.4} {}",
                                sanitize_ui_text(&change.spec_id),
                                target_label,
                                sanitize_ui_text(&target_detail),
                                change.current_tol,
                                change.proposed_tol,
                                sanitize_ui_text(&change.unit)
                            );
                            ui.horizontal_wrapped(|ui| {
                                if ui.checkbox(&mut checked, cb_label).changed() {
                                    if checked {
                                        state
                                            .tolerance_plan_confirmed_ids
                                            .insert(change.spec_id.clone());
                                    } else {
                                        state.tolerance_plan_confirmed_ids.remove(&change.spec_id);
                                    }
                                }
                                ui.colored_label(
                                    prov_col,
                                    RichText::new(format!("[{prov_lbl}]")).small().strong(),
                                );
                            });
                        }
                    } else {
                        ui.label(
                            RichText::new(
                                "Keine direkt anwendbaren gebundenen Aenderungen im Plan (0 Mutation).",
                            )
                            .small()
                            .color(tk.text_muted),
                        );
                    }

                    if !plan.recommendations_without_target.is_empty() {
                        ui.add_space(4.0);
                        Frame::NONE
                            .fill(tk.warning_bg)
                            .stroke(Stroke::new(1.0_f32, tk.accent_warning))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(format!(
                                        "Ungebundene Empfehlungen ohne Ziel ({} - nur Hinweis, 0 Mutation):",
                                        plan.recommendations_without_target.len()
                                    ))
                                    .small()
                                    .strong(),
                                );
                                for rec in &plan.recommendations_without_target {
                                    ui.label(
                                        RichText::new(format!(
                                            "- {} ({}): {:.4} -> {:.4} {} | {}",
                                            sanitize_ui_text(&rec.spec_id),
                                            sanitize_ui_text(&rec.name),
                                            rec.current_tol,
                                            rec.proposed_tol,
                                            sanitize_ui_text(&rec.unit),
                                            sanitize_ui_text(&rec.reason_de)
                                        ))
                                        .small()
                                        .color(tk.text_primary),
                                    );
                                }
                            });
                    }

                    if !plan.blocked_ambiguous_items.is_empty() {
                        ui.add_space(4.0);
                        Frame::NONE
                            .fill(tk.error_bg)
                            .stroke(Stroke::new(1.0_f32, tk.accent_primary))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!(
                                        "Blockierte / Mehrdeutige Posten ({} - gesperrt, 0 Mutation):",
                                        plan.blocked_ambiguous_items.len()
                                    ))
                                    .small()
                                    .strong(),
                                );
                                for blk in &plan.blocked_ambiguous_items {
                                    ui.label(
                                        RichText::new(format!(
                                            "- [{}] {} ({}): {}",
                                            sanitize_ui_text(&blk.code),
                                            sanitize_ui_text(&blk.spec_id),
                                            sanitize_ui_text(&blk.name),
                                            sanitize_ui_text(&blk.reason_de)
                                        ))
                                        .small()
                                        .color(tk.text_primary),
                                    );
                                }
                            });
                    }

                    ui.add_space(6.0);
                    let selected_ids: Vec<String> = plan
                        .proposed_changes
                        .iter()
                        .filter(|c| state.tolerance_plan_confirmed_ids.contains(&c.spec_id))
                        .map(|c| c.spec_id.clone())
                        .collect();
                    let can_confirm =
                        has_solid && !plan_is_stale && !plan.proposed_changes.is_empty();
                    let confirm_ready = can_confirm && !selected_ids.is_empty();
                    ui.horizontal_wrapped(|ui| {
                        let confirm_btn = egui::Button::new(
                            RichText::new(format!(
                                "Bestaetigte Aenderungen uebernehmen ({})",
                                selected_ids.len()
                            ))
                            .strong()
                            .color(if confirm_ready || tk.mode == ThemeMode::Light {
                                Color32::WHITE
                            } else {
                                tk.disabled_text
                            }),
                        )
                        .fill(if confirm_ready {
                            CAD_GREEN
                        } else if tk.mode == ThemeMode::Light {
                            CAD_MUTED
                        } else {
                            tk.faint_bg
                        })
                        .corner_radius(CornerRadius::same(4));
                        if ui.add_enabled(can_confirm, confirm_btn).clicked() {
                            action = OptimizeAction::ConfirmApplyTolerances(selected_ids);
                        }
                        if ui.button("Toleranz-Vorschlag abbrechen").clicked() {
                            action = OptimizeAction::CancelTolerancePlan;
                        }
                    });
                }
            },
        );

        cols[0].add_space(8.0);

        // Card 3: Symmetrische KSS-Spuelkanaele bohren
        studio_card(
            &mut cols[0],
            "3. Symmetrische KSS-Spuelkanaele bohren",
            |ui| {
                egui::Grid::new("opt_kss_grid")
                    .num_columns(2)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Kanal-Anzahl:");
                        ui.horizontal(|ui| {
                            for cnt in [3u32, 4, 6, 8] {
                                ui.selectable_value(&mut state.kss_count, cnt, format!("{cnt}x"));
                            }
                        });
                        ui.end_row();

                        ui.label("Durchm. / Lochkreis:");
                        ui.horizontal(|ui| {
                            ui.add(
                                egui::DragValue::new(&mut state.kss_dia_mm)
                                    .prefix("D ")
                                    .speed(0.2)
                                    .range(1.5..=20.0)
                                    .fixed_decimals(1)
                                    .suffix(" mm"),
                            );
                            ui.add(
                                egui::DragValue::new(&mut state.kss_bcd_mm)
                                    .prefix("LK ")
                                    .speed(1.0)
                                    .range(10.0..=400.0)
                                    .fixed_decimals(1)
                                    .suffix(" mm"),
                            );
                        });
                        ui.end_row();

                        ui.label("Bohrtiefe:");
                        ui.add(
                            egui::DragValue::new(&mut state.kss_depth_mm)
                                .speed(1.0)
                                .range(5.0..=250.0)
                                .fixed_decimals(1)
                                .suffix(" mm"),
                        );
                        ui.end_row();
                    });
                ui.checkbox(
                    &mut state.kss_drill_from_top,
                    "Von Stirnseite oben bohren (-Y)",
                );
                ui.add_space(4.0);
                let btn = egui::Button::new(
                    RichText::new("KSS-Spuelkanaele ins 3D-Modell bohren")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(CAD_GREEN)
                .corner_radius(CornerRadius::same(4));
                if ui.add_enabled(has_solid, btn).clicked() {
                    action = OptimizeAction::RunAddKssChannels;
                }
            },
        );

        cols[0].add_space(8.0);

        // Card 4: Werkstoff & Globale Parameter direkt tunen
        studio_card(
            &mut cols[0],
            "4. Werkstoff & Globale Parameter direkt tunen",
            |ui| {
                if !ctrl.doc.has_verified_material() {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(
                            "Material: UNBEKANNT / nicht zugeordnet — Auswahl unten weist Werkstoff explizit zu.",
                        )
                        .small()
                        .strong(),
                    );
                    ui.add_space(4.0);
                }
                ui.horizontal_wrapped(|ui| {
                    ui.strong("Werkstoff:");
                    egui::ComboBox::from_id_salt("opt_material_cb")
                        .selected_text(state.selected_material.name())
                        .width(210.0)
                        .show_ui(ui, |ui| {
                            for mat in MaterialKind::ALL {
                                ui.selectable_value(&mut state.selected_material, mat, mat.name());
                            }
                        });
                });

                ui.add_space(6.0);
                if state.param_drafts.is_empty() {
                    ui.label(
                        RichText::new(
                            "Keine globalen Parameter im Dokument definiert (Werkstoffwechsel ist direkt anwendbar).",
                        )
                        .small()
                        .color(tk.text_muted),
                    );
                } else {
                    egui::Grid::new("opt_params_grid")
                        .striped(true)
                        .spacing([10.0, 4.0])
                        .show(ui, |ui| {
                            ui.strong("Parameter");
                            ui.strong("Neuer Wert");
                            ui.end_row();
                            for (name, val, unit) in &mut state.param_drafts {
                                ui.label(name.as_str());
                                let mut dv = egui::DragValue::new(val).speed(0.5);
                                if !unit.is_empty() {
                                    dv = dv.suffix(format!(" {unit}"));
                                }
                                ui.add(dv);
                                ui.end_row();
                            }
                        });
                }

                ui.add_space(6.0);
                let btn = egui::Button::new(
                    RichText::new("Aenderungen anwenden & neu bewerten")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(if tk.mode == ThemeMode::Light {
                    CAD_NAVY
                } else {
                    tk.info_button_fill
                })
                .corner_radius(CornerRadius::same(4));
                if ui.add_enabled(has_solid, btn).clicked() {
                    action = OptimizeAction::RunMaterialAndParams;
                }
            },
        );

        // Right Column: Vorher / Nachher Scorecard + Evidence Graph & Workholding Studio
        studio_card(
            &mut cols[1],
            "Vorher / Nachher Vergleichs-Tabelle (Closed-Loop Nachweis)",
            |ui| {
                if let Some(ref err) = state.last_error {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.2_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 6))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(sanitize_ui_text(err)).strong().small(),
                            );
                        });
                    ui.add_space(6.0);
                }

                if let Some(ref res) = state.last_result {
                    let (badge_txt, badge_bg, badge_col) = if res.applied {
                        ("ANGEWENDET (OK)", tk.success_bg, tk.accent_success)
                    } else {
                        ("UNVERAENDERT", tk.warning_bg, tk.accent_warning)
                    };

                    Frame::NONE
                        .fill(badge_bg)
                        .stroke(Stroke::new(1.2_f32, badge_col))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.horizontal_wrapped(|ui| {
                                ui.colored_label(
                                    badge_col,
                                    RichText::new(format!("[{badge_txt}] {}", res.action_name))
                                        .strong()
                                        .size(13.5),
                                );
                                if let Some(fid) = res.feature_id_added {
                                    ui.label(
                                        RichText::new(format!("(Feature #{fid})"))
                                            .small()
                                            .color(tk.text_primary),
                                    );
                                }
                            });
                            ui.label(
                                RichText::new(sanitize_ui_text(&res.summary_de))
                                    .small()
                                    .color(tk.text_primary),
                            );
                        });

                    ui.add_space(10.0);

                    let b = &res.before;
                    let a = &res.after;

                    egui::Grid::new("opt_before_after_grid")
                        .striped(true)
                        .spacing([14.0, 6.0])
                        .show(ui, |ui| {
                            ui.strong("Kennwert");
                            ui.strong("Vorher");
                            ui.strong("Nachher");
                            ui.strong("Delta");
                            ui.end_row();

                            delta_row_f64(
                                ui,
                                "Masse [kg]",
                                b.mass_kg,
                                a.mass_kg,
                                3,
                                DeltaGoal::Neutral,
                            );
                            delta_row_f64(
                                ui,
                                "Exzentrizitaet [um]",
                                b.eccentricity_um,
                                a.eccentricity_um,
                                2,
                                DeltaGoal::LowerIsBetter,
                            );

                            ui.strong("Wuchtguete G_stat [mm/s]");
                            ui.label(format!("{:.3} ({})", b.balancing_g_mm_s, b.balancing_grade));
                            ui.label(
                                RichText::new(format!(
                                    "{:.3} ({})",
                                    a.balancing_g_mm_s, a.balancing_grade
                                ))
                                .strong(),
                            );
                            let dg = a.balancing_g_mm_s - b.balancing_g_mm_s;
                            let dg_col = delta_color(dg, DeltaGoal::LowerIsBetter);
                            ui.colored_label(dg_col, RichText::new(format!("{dg:+.3}")).strong());
                            ui.end_row();

                            delta_row_f64(
                                ui,
                                "2-Ebenen G_dyn [mm/s]",
                                b.dynamic_g_mm_s,
                                a.dynamic_g_mm_s,
                                3,
                                DeltaGoal::LowerIsBetter,
                            );
                            delta_row_f64(
                                ui,
                                "Fliehkraft-Unwucht [N]",
                                b.centrifugal_unbalance_force_n,
                                a.centrifugal_unbalance_force_n,
                                2,
                                DeltaGoal::LowerIsBetter,
                            );
                            delta_row_f64(
                                ui,
                                "3D-Rundlauf TIR [um]",
                                b.max_radial_runout_um,
                                a.max_radial_runout_um,
                                2,
                                DeltaGoal::LowerIsBetter,
                            );
                            delta_row_f64(
                                ui,
                                "KSS-Durchfluss [l/min]",
                                b.kss_flow_l_min,
                                a.kss_flow_l_min,
                                2,
                                DeltaGoal::HigherIsBetter,
                            );
                            delta_row_f64(
                                ui,
                                "Windage [W]",
                                b.windage_loss_w,
                                a.windage_loss_w,
                                1,
                                DeltaGoal::LowerIsBetter,
                            );

                            ui.strong("PMI-Eintraege");
                            ui.label(format!("{}", b.pmi_gdt_count));
                            ui.label(RichText::new(format!("{}", a.pmi_gdt_count)).strong());
                            let d_pmi = a.pmi_gdt_count as isize - b.pmi_gdt_count as isize;
                            ui.colored_label(
                                if d_pmi > 0 {
                                    tk.accent_success
                                } else {
                                    tk.text_muted
                                },
                                RichText::new(format!("{d_pmi:+}")).strong(),
                            );
                            ui.end_row();

                            ui.strong("Mesh Watertight");
                            ui.label(if b.mesh_watertight { "OK" } else { "FAIL" });
                            ui.colored_label(
                                if a.mesh_watertight {
                                    tk.accent_success
                                } else {
                                    tk.accent_primary
                                },
                                RichText::new(if a.mesh_watertight { "OK" } else { "FAIL" })
                                    .strong(),
                            );
                            ui.label(format!("{} -> {} Fl.", b.face_count, a.face_count));
                            ui.end_row();
                        });

                    if !res.details_de.is_empty() {
                        ui.add_space(10.0);
                        ui.separator();
                        ui.add_space(4.0);
                        ui.strong(RichText::new("Details:").color(tk.text_primary));
                        for line in &res.details_de {
                            ui.label(
                                RichText::new(format!("- {}", sanitize_ui_text(line))).small(),
                            );
                        }
                    }

                    ui.add_space(10.0);
                    if ui
                        .button(
                            RichText::new("Ergebnis im 3D-Modell ansehen ->")
                                .strong()
                                .color(tk.accent_info),
                        )
                        .clicked()
                    {
                        action = OptimizeAction::BackTo3D;
                    }
                } else {
                    ui.label(
                        RichText::new(
                            "Waehle links eine der 4 Optimierungs-Aktionen. Jede Aenderung wird zuerst auf einem Klon mit 0 Rebuild-Fehlern verifiziert, mit Undo-Punkt ins 3D-Modell uebernommen und hier im Vorher/Nachher-Vergleich dokumentiert.",
                        )
                        .color(tk.text_muted),
                    );
                }

                ui.add_space(12.0);
                ui.separator();
                ui.add_space(6.0);
                ui.strong(
                    RichText::new(
                        "Engineering Evidence Graph & Multi-Fidelity Spannmittel-Optimierung",
                    )
                    .color(tk.text_primary),
                );
                ui.add_space(4.0);

                // ------------------------------------------------------------------
                // 1. Policy Selection & Honest OEM Provenance Controls
                // ------------------------------------------------------------------
                ui.horizontal_wrapped(|ui| {
                    ui.label("Freigabe-Policy:");
                    egui::ComboBox::from_id_salt("opt_evidence_policy_cb")
                        .selected_text(state.policy_choice.label_de())
                        .show_ui(ui, |ui| {
                            for p in EvidencePolicyChoice::ALL {
                                ui.selectable_value(&mut state.policy_choice, p, p.label_de());
                            }
                        });
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label("OEM-Bindung:");
                    egui::ComboBox::from_id_salt("opt_oem_spec_mode_cb")
                        .selected_text(state.oem_spec_mode.label_de())
                        .width(340.0)
                        .show_ui(ui, |ui| {
                            for mode in OemSpecMode::ALL {
                                ui.selectable_value(&mut state.oem_spec_mode, mode, mode.label_de());
                            }
                        });
                });

                render_oem_provenance_controls(state, ui, &mut action);

                ui.add_space(6.0);

                // ------------------------------------------------------------------
                // 2. Full Manual Scenario & Workholding Requirements Inputs
                //    (rendered ABOVE freshness evaluation so edits take effect on FRAME 0!)
                // ------------------------------------------------------------------
                render_scenario_and_requirements_grid(state, ui);

                // ------------------------------------------------------------------
                // 3. Authoritative FRAME-0 Freshness Check BEFORE rendering badges/buttons!
                // ------------------------------------------------------------------
                let freshness = state.evaluate_live_freshness(ctrl, active_fem_cert_sha256);
                let scenario_err = state.build_engineering_scenario().err();
                let req_err = state.effective_workholding_requirements().err();

                if let Some(err) = req_err.as_ref().or(scenario_err.as_ref()) {
                    ui.add_space(4.0);
                    Frame::NONE
                        .fill(tk.warning_bg)
                        .stroke(Stroke::new(1.0_f32, tk.accent_warning))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new(format!(
                                    "Eingabe-/OEM-Pruefung: {}",
                                    sanitize_ui_text(err)
                                ))
                                .small()
                                .strong(),
                            );
                        });
                }

                if let Some(ref notice) = state.last_discarded_stale_notice {
                    ui.add_space(4.0);
                    Frame::NONE
                        .fill(tk.warning_bg)
                        .stroke(Stroke::new(1.0_f32, tk.accent_warning))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new(format!(
                                    "Hintergrund-Hinweis: {}",
                                    sanitize_ui_text(notice)
                                ))
                                .small(),
                            );
                        });
                }

                ui.add_space(8.0);
                ui.separator();
                ui.add_space(4.0);

                // ------------------------------------------------------------------
                // 4. Active 3D Document: Evidence Graph & Policy-Bound 4-State Banner
                // ------------------------------------------------------------------
                ui.strong(
                    RichText::new("Aktives 3D-Modell: Engineering Evidence Graph")
                        .color(tk.text_primary),
                );
                if let Some(drift) = ctrl.linked_source_drift_info() {
                    let old_sha = drift
                        .recorded_source_sha256
                        .as_deref()
                        .map(|s| &s[..s.len().min(12)])
                        .unwrap_or("ungebunden");
                    let live_sha = drift
                        .live_source_sha256
                        .as_deref()
                        .map(|s| &s[..s.len().min(12)])
                        .unwrap_or("nicht lesbar");
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.4_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 6))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(
                                    "DRIFT: Verknuepfte CAD-Quelle geaendert — MATERIAL_UNASSIGNED_UNKNOWN (NOT_VERIFIED)",
                                )
                                .small()
                                .strong(),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Ursache: {} | SHA-256: alt {old_sha} -> live {live_sha}",
                                    sanitize_ui_text(&drift.reason)
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                            if ui
                                .add(
                                    egui::Button::new(
                                        RichText::new("Verknüpfte Quelle bestätigen / aktualisieren")
                                            .small()
                                            .strong()
                                            .color(Color32::WHITE),
                                    )
                                    .fill(tk.selection_fill),
                                )
                                .clicked()
                            {
                                action = OptimizeAction::ConfirmLinkedSourceRefresh;
                            }
                        });
                    ui.add_space(4.0);
                } else if !ctrl.doc.has_verified_material() {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(
                                    "[MATERIAL_UNASSIGNED_UNKNOWN] Material unbekannt — NODE_MATERIAL=NotVerified, Freigabe blockiert",
                                )
                                .small()
                                .strong(),
                            );
                        });
                    ui.add_space(4.0);
                }
                ui.horizontal_wrapped(|ui| {
                    let can_refresh = has_solid && !state.evidence_job_running && scenario_err.is_none();
                    let refresh_resp = ui.add_enabled(
                        can_refresh,
                        egui::Button::new("Evidence Graph pruefen (Inkrementell + SHA-256)"),
                    );
                    if refresh_resp.clicked() {
                        action = OptimizeAction::RefreshEvidenceGraph;
                    }
                    if state.evidence_job_running {
                        ui.colored_label(
                            tk.accent_info,
                            RichText::new("Pruefung laeuft im Hintergrund...").small().strong(),
                        );
                        if ui
                            .add(
                                egui::Button::new(
                                    RichText::new("Abbrechen").small().color(tk.accent_primary),
                                )
                                .stroke(Stroke::new(1.0_f32, tk.accent_primary)),
                            )
                            .clicked()
                        {
                            action = OptimizeAction::CancelBackgroundEvidence;
                        }
                    }
                });

                render_active_evidence_graph_section(state, ui, ctrl, &freshness);

                ui.add_space(10.0);
                ui.separator();
                ui.add_space(4.0);

                // ------------------------------------------------------------------
                // 5. Separate Multi-Fidelity Workholding Screening & Concept Adoption
                // ------------------------------------------------------------------
                render_workholding_screening_section(
                    state,
                    ui,
                    req_err.is_none(),
                    &mut action,
                );
            },
        );
    });

    action
}

fn render_oem_provenance_controls(
    state: &mut OptimizeLabState,
    ui: &mut egui::Ui,
    action: &mut OptimizeAction,
) {
    let tk = active_theme_tokens();
    match state.oem_spec_mode {
        OemSpecMode::None => {
            ui.label(
                RichText::new(
                    "Keine OEM-Datenblattgrenzen aktiv - nur Konzept-/Analytik-Screening (OEM-gebundene Freigabepolicies bleiben blockiert).",
                )
                .small()
                .color(tk.text_muted),
            );
        }
        OemSpecMode::ManualAssumption => {
            ui.add_space(3.0);
            Frame::NONE
                .fill(tk.warning_bg)
                .stroke(Stroke::new(1.2_f32, tk.accent_warning))
                .corner_radius(CornerRadius::same(4))
                .inner_margin(Margin::symmetric(8, 5))
                .show(ui, |ui| {
                    ui.colored_label(
                        tk.accent_warning,
                        RichText::new(
                            "HINWEIS: Manuelle Hersteller-Annahme (NICHT verifiziert) - erfuellt NIEMALS OEM-gebundene Freigabepolicies (AccreditedProduction / DigitalTwin).",
                        )
                        .small()
                        .strong(),
                    );
                });
            ui.add_space(3.0);
            render_oem_common_fields_grid(state, ui, true);
        }
        OemSpecMode::VerifiedSourceDocument => {
            ui.add_space(3.0);
            render_oem_common_fields_grid(state, ui, false);
            ui.add_space(3.0);
            egui::Grid::new("opt_oem_verified_meta_grid")
                .num_columns(4)
                .spacing([8.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Dateityp:");
                    ui.add(
                        egui::TextEdit::singleline(&mut state.oem_source_media_type)
                            .desired_width(120.0),
                    );
                    ui.label("Einheiten:");
                    ui.add(
                        egui::TextEdit::singleline(&mut state.oem_source_units)
                            .desired_width(120.0),
                    );
                    ui.end_row();

                    ui.label("Geprueft von:");
                    ui.add(
                        egui::TextEdit::singleline(&mut state.oem_verified_by)
                            .desired_width(120.0)
                            .hint_text("Name / QA-Rolle"),
                    );
                    ui.label("Pruefdatum:");
                    ui.add(
                        egui::TextEdit::singleline(&mut state.oem_verified_date_iso)
                            .desired_width(120.0)
                            .hint_text("YYYY-MM-DD"),
                    );
                    ui.end_row();
                });

            ui.horizontal_wrapped(|ui| {
                ui.label("Quelldatei:");
                ui.add(
                    egui::TextEdit::singleline(&mut state.oem_source_file_path)
                        .desired_width(220.0)
                        .hint_text("/pfad/zum/hersteller-datenblatt.pdf"),
                );
                if ui.button("Datei waehlen & binden...").clicked() {
                    *action = OptimizeAction::BindOemDatasheetFile(None);
                }
                let has_path = !state.oem_source_file_path.trim().is_empty();
                if ui
                    .add_enabled(has_path, egui::Button::new("Pfad pruefen & binden"))
                    .clicked()
                {
                    *action = OptimizeAction::BindOemDatasheetFile(Some(
                        state.oem_source_file_path.trim().to_string(),
                    ));
                }
                if state.oem_verified_binding.is_some()
                    && ui
                        .add_enabled(has_path, egui::Button::new("Quelldatei erneut pruefen"))
                        .clicked()
                {
                    *action = OptimizeAction::ReverifyOemDatasheetFile;
                }
            });

            if let Some(ref err) = state.oem_verification_error {
                Frame::NONE
                    .fill(tk.error_bg)
                    .stroke(Stroke::new(1.2_f32, tk.accent_primary))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(Margin::symmetric(8, 5))
                    .show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(format!(
                                "FEHLER OEM-Quelldokument: {}",
                                sanitize_ui_text(err)
                            ))
                            .small()
                            .strong(),
                        );
                    });
            } else if let Some(ref binding) = state.oem_verified_binding {
                let mismatches = state.verified_binding_matches_form(binding);
                if mismatches.is_empty() && binding.is_verified_source_document() {
                    if let ManufacturerSpecProvenance::VerifiedSourceDocument(ref doc) =
                        binding.provenance
                    {
                        let sha_prefix = short_hash(&doc.source_document_sha256, 16);
                        Frame::NONE
                            .fill(tk.success_bg)
                            .stroke(Stroke::new(1.2_f32, tk.accent_success))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    tk.accent_success,
                                    RichText::new(format!(
                                        "Verifiziertes Quelldokument: '{}' | Datei-SHA-256: {}... (64-Hex)",
                                        sanitize_ui_text(&doc.source_uri_or_filename),
                                        sha_prefix
                                    ))
                                    .small()
                                    .strong(),
                                );
                                ui.label(
                                    RichText::new(format!(
                                        "Produkt/Revision/Einheiten: MATCH ({} / {} / {} | {})",
                                        sanitize_ui_text(&doc.product_family),
                                        sanitize_ui_text(&doc.product_code),
                                        sanitize_ui_text(&doc.product_revision),
                                        sanitize_ui_text(&doc.source_units),
                                    ))
                                    .small()
                                    .color(tk.text_primary),
                                );
                            });
                    }
                } else {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.2_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(format!(
                                    "ABWEICHUNG: Eingabefelder stimmen nicht mit verifizierter Datei ueberein ({}) - bitte neu pruefen & binden!",
                                    sanitize_ui_text(&mismatches.join(", "))
                                ))
                                .small()
                                .strong(),
                            );
                        });
                }
            } else {
                ui.colored_label(
                    tk.accent_warning,
                    RichText::new(
                        "Noch kein lokales Hersteller-Datenblatt gebunden (Nicht verifiziert).",
                    )
                    .small(),
                );
            }
        }
    }
}

fn render_oem_common_fields_grid(
    state: &mut OptimizeLabState,
    ui: &mut egui::Ui,
    is_manual_mode: bool,
) {
    egui::Grid::new("opt_oem_fields_grid")
        .num_columns(4)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label("Hersteller:");
            ui.add(
                egui::TextEdit::singleline(&mut state.oem_vendor)
                    .desired_width(120.0)
                    .hint_text("Pflichtfeld"),
            );
            ui.label("Produktfamilie:");
            ui.add(
                egui::TextEdit::singleline(&mut state.oem_product_family)
                    .desired_width(120.0)
                    .hint_text("Pflichtfeld"),
            );
            ui.end_row();

            ui.label("Produktkennung:");
            ui.add(
                egui::TextEdit::singleline(&mut state.oem_product_code)
                    .desired_width(120.0)
                    .hint_text("Pflichtfeld"),
            );
            ui.label("Revision:");
            ui.add(
                egui::TextEdit::singleline(&mut state.oem_product_revision)
                    .desired_width(120.0)
                    .hint_text("Pflichtfeld"),
            );
            ui.end_row();

            ui.label("OEM Max. Drehzahl:");
            ui.add(
                egui::DragValue::new(&mut state.oem_max_rpm)
                    .range(0.0..=50_000.0)
                    .speed(100.0)
                    .suffix(" rpm"),
            );
            ui.label("OEM Max. Zugkraft:");
            ui.add(
                egui::DragValue::new(&mut state.oem_max_axial_draw_force_kn)
                    .range(0.0..=500.0)
                    .speed(1.0)
                    .suffix(" kN"),
            );
            ui.end_row();

            ui.label("OEM Max. Spannkraft:");
            ui.add(
                egui::DragValue::new(&mut state.oem_max_clamping_force_kn)
                    .range(0.0..=1_000.0)
                    .speed(5.0)
                    .suffix(" kN"),
            );
            ui.label("Werkstueck-AD Min/Max:");
            ui.horizontal(|ui| {
                ui.add(
                    egui::DragValue::new(&mut state.oem_min_workpiece_od_mm)
                        .range(0.0..=500.0)
                        .speed(1.0)
                        .suffix(" mm"),
                );
                ui.label("-");
                ui.add(
                    egui::DragValue::new(&mut state.oem_max_workpiece_od_mm)
                        .range(0.0..=500.0)
                        .speed(1.0)
                        .suffix(" mm"),
                );
            });
            ui.end_row();

            if is_manual_mode {
                ui.label("Referenz (optional):");
                ui.add(
                    egui::TextEdit::singleline(&mut state.oem_datasheet_ref)
                        .desired_width(120.0)
                        .hint_text("kein Datenblatt"),
                );
                ui.label("Annahme-Notiz:");
                ui.add(
                    egui::TextEdit::singleline(&mut state.oem_assumption_note)
                        .desired_width(160.0)
                        .hint_text("Begruendung (Pflicht)"),
                );
            } else {
                ui.label("Datenblatt-Ref:");
                ui.add(
                    egui::TextEdit::singleline(&mut state.oem_datasheet_ref)
                        .desired_width(120.0)
                        .hint_text("Pflichtfeld"),
                );
                ui.label("Hinweis:");
                ui.label(
                    RichText::new("0 kN / 0 mm = unbegrenzt")
                        .small()
                        .color(active_theme_tokens().text_muted),
                );
            }
            ui.end_row();
        });
}

fn render_scenario_and_requirements_grid(state: &mut OptimizeLabState, ui: &mut egui::Ui) {
    egui::Grid::new("opt_workholding_req_grid")
        .num_columns(4)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label("Drehzahl:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.operating_rpm.0)
                    .range(0.0..=30_000.0)
                    .speed(100.0)
                    .suffix(" rpm"),
            );
            ui.label("Hersteller-Max:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.manufacturer_max_rpm.0)
                    .range(500.0..=40_000.0)
                    .speed(100.0)
                    .suffix(" rpm"),
            );
            ui.end_row();

            ui.label("Schnittdrehmoment:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.cutting_torque.0)
                    .range(0.0..=2_000.0)
                    .speed(5.0)
                    .suffix(" Nm"),
            );
            ui.label("Temperaturdelta:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.delta_temp_k.0)
                    .range(-80.0..=150.0)
                    .speed(1.0)
                    .suffix(" K"),
            );
            ui.end_row();

            ui.label("Reibwert mu:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.workpiece_friction_mu)
                    .range(0.05..=0.80)
                    .speed(0.01)
                    .fixed_decimals(2),
            );
            ui.label("Reibungsunsich.:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.friction_uncertainty_pct)
                    .range(0.0..=50.0)
                    .speed(1.0)
                    .suffix(" %"),
            );
            ui.end_row();

            ui.label("Werkstueck AD:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.workpiece_od.0)
                    .range(5.0..=300.0)
                    .speed(1.0)
                    .suffix(" mm"),
            );
            ui.label("Werkstueck ID:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.workpiece_id.0)
                    .range(0.0..=295.0)
                    .speed(1.0)
                    .suffix(" mm"),
            );
            ui.end_row();

            ui.label("Werkstueck-Werkstoff:");
            egui::ComboBox::from_id_salt("opt_wp_material_cb")
                .selected_text(state.workholding_req.workpiece_material.name())
                .width(135.0)
                .show_ui(ui, |ui| {
                    for mat in MaterialKind::ALL {
                        ui.selectable_value(
                            &mut state.workholding_req.workpiece_material,
                            mat,
                            mat.name(),
                        );
                    }
                });
            ui.label("Futter-Werkstoff:");
            egui::ComboBox::from_id_salt("opt_chuck_material_cb")
                .selected_text(state.workholding_req.chuck_material.name())
                .width(135.0)
                .show_ui(ui, |ui| {
                    for mat in MaterialKind::ALL {
                        ui.selectable_value(
                            &mut state.workholding_req.chuck_material,
                            mat,
                            mat.name(),
                        );
                    }
                });
            ui.end_row();

            ui.label("Mindestwandstaerke:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.min_wall_thickness_mm.0)
                    .range(0.5..=40.0)
                    .speed(0.2)
                    .fixed_decimals(1)
                    .suffix(" mm"),
            );
            ui.label("Max. Rundlauf:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.max_runout_um)
                    .range(1.0..=100.0)
                    .speed(0.5)
                    .fixed_decimals(1)
                    .suffix(" um"),
            );
            ui.end_row();

            ui.label("Min. Spannkraft:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.min_clamping_force_kn)
                    .range(2.0..=200.0)
                    .speed(1.0)
                    .suffix(" kN"),
            );
            ui.label("Max. Masse:");
            ui.add(
                egui::DragValue::new(&mut state.workholding_req.max_mass_kg)
                    .range(0.5..=40.0)
                    .speed(0.1)
                    .fixed_decimals(2)
                    .suffix(" kg"),
            );
            ui.end_row();
        });
}

fn render_active_evidence_graph_section(
    state: &OptimizeLabState,
    ui: &mut egui::Ui,
    ctrl: &DocumentController,
    freshness: &OptimizeFreshnessSummary,
) {
    let tk = active_theme_tokens();
    let Some(ref eg) = state.evidence_graph else {
        ui.add_space(4.0);
        ui.label(
            RichText::new(
                "Noch kein Evidence Graph fuer das aktive 3D-Modell berechnet. Klicke 'Evidence Graph pruefen'.",
            )
            .small()
            .color(tk.text_muted),
        );
        return;
    };

    ui.add_space(4.0);
    let cert_ok = eg.verify_certificate_integrity();
    let fem_stale = eg
        .nodes
        .get(NODE_STRUCTURAL_FEM)
        .is_some_and(|n| n.status == EvidenceStatus::Stale);
    let banner_status = freshness
        .evidence_banner_status
        .unwrap_or(EvidenceBannerStatus::StaleNotReleasable);

    // 4-State Policy-Bound Banner (NEVER computed from raw `eg.release_allowed`!)
    let (bg, border, text_col, subtitle_de) = match banner_status {
        EvidenceBannerStatus::CurrentPolicySatisfied => (
            tk.success_bg,
            tk.accent_success,
            tk.accent_success,
            format!(
                "Aktuell, Zertifikat intakt & Policy '{}' erfuellt.",
                state.policy_choice.label_de()
            ),
        ),
        EvidenceBannerStatus::ConceptDraftNotReleased => (
            tk.warning_bg,
            tk.accent_warning,
            tk.accent_warning,
            "Konzept-/Analytik-Pruefung unter concept_design aktuell - KEINE Industrie- oder Fertigungsfreigabe."
                .into(),
        ),
        EvidenceBannerStatus::BlockedPolicyNotSatisfied => (
            tk.error_bg,
            tk.accent_primary,
            tk.accent_primary,
            format!(
                "Aktuell berechnet, aber gewaehlte Policy '{}' ist NICHT erfuellt.",
                state.policy_choice.label_de()
            ),
        ),
        EvidenceBannerStatus::StaleNotReleasable => (
            tk.error_bg,
            tk.accent_primary,
            tk.accent_primary,
            "Nachweis stimmt nicht mit aktuellem Modell, Szenario, OEM-Bindung oder Policy ueberein - bitte neu pruefen."
                .into(),
        ),
    };

    Frame::NONE
        .fill(bg)
        .stroke(Stroke::new(1.5_f32, border))
        .corner_radius(CornerRadius::same(5))
        .inner_margin(Margin::symmetric(10, 6))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.colored_label(
                text_col,
                RichText::new(banner_status.label_de()).strong().size(13.0),
            );
            ui.label(
                RichText::new(sanitize_ui_text(&subtitle_de))
                    .small()
                    .color(tk.text_primary),
            );
            if banner_status == EvidenceBannerStatus::StaleNotReleasable {
                for reason in &state.evidence_stale_reasons {
                    ui.label(
                        RichText::new(format!("- {}", sanitize_ui_text(reason)))
                            .small()
                            .color(tk.accent_primary),
                    );
                }
            }
        });

    ui.add_space(4.0);
    let short_cert = short_hash(&eg.graph_certificate_sha256, 16);
    let short_model = short_hash(&eg.model_hash.0, 12);
    let short_brep = short_hash(&eg.fem_brep_solid_sha256, 12);
    ui.label(
        RichText::new(format!(
            "Evidence-Status: Solver={:?} | Knoten={} | Artefakte={} | Zertifikat={} ({short_cert}...)",
            eg.overall_verdict,
            eg.nodes.len(),
            eg.artifact_manifest.len(),
            if cert_ok { "INTAKT" } else { "MANIPULIERT" },
        ))
        .small()
        .color(tk.text_primary),
    );
    if ctrl.doc.has_verified_material() && !ctrl.is_linked_source_drifted() {
        ui.label(
            RichText::new(format!(
                "Bindung: Modell {short_model} | B-Rep {short_brep} | B-Rep-Masse {:.4} kg",
                ctrl.mass_grams / 1000.0
            ))
            .small()
            .color(tk.text_muted),
        );
    } else {
        ui.colored_label(
            tk.accent_primary,
            RichText::new(format!(
                "Bindung: Modell {short_model} | B-Rep {short_brep} | B-Rep-Masse: NOT_VERIFIED (MATERIAL_UNASSIGNED_UNKNOWN)"
            ))
            .small()
            .strong(),
        );
    }

    if let Some(ref rd) = state.release_decision {
        let pcol = match banner_status {
            EvidenceBannerStatus::CurrentPolicySatisfied => tk.accent_success,
            EvidenceBannerStatus::ConceptDraftNotReleased => tk.accent_warning,
            EvidenceBannerStatus::BlockedPolicyNotSatisfied
            | EvidenceBannerStatus::StaleNotReleasable => tk.accent_primary,
        };
        let status_word = match banner_status {
            EvidenceBannerStatus::CurrentPolicySatisfied => "KONFORM",
            EvidenceBannerStatus::ConceptDraftNotReleased => "NUR KONZEPT (NICHT FREIGEGEBEN)",
            EvidenceBannerStatus::BlockedPolicyNotSatisfied => "BLOCKIERT",
            EvidenceBannerStatus::StaleNotReleasable => "VERALTET / BLOCKIERT",
        };
        ui.colored_label(
            pcol,
            RichText::new(format!(
                "Policy '{}': {} ({} Verstoess(e))",
                rd.policy_report.policy_name,
                status_word,
                rd.policy_report.violations.len()
            ))
            .small()
            .strong(),
        );
        // Always prioritize & surface critical E1/E3 violations first so they are never truncated!
        let mut shown = 0usize;
        let is_priority_code = |code: &str| {
            matches!(
                code,
                "MATERIAL_UNASSIGNED_UNKNOWN"
                    | "FEM_PHYSICAL_VALIDITY_FAILED"
                    | "FEM_PHYSICAL_VALIDITY_NOT_VERIFIED"
                    | "MODAL_CONVERGENCE_UNVERIFIED"
                    | "MODAL_EIGEN_NOT_CONVERGED"
            )
        };
        for v in rd
            .policy_report
            .violations
            .iter()
            .filter(|v| is_priority_code(&v.code))
        {
            ui.label(
                RichText::new(format!(
                    "  [{}] {}: {}",
                    v.code,
                    v.node_id,
                    sanitize_ui_text(&v.message_de)
                ))
                .small()
                .strong()
                .color(tk.accent_primary),
            );
            shown += 1;
        }
        for v in rd
            .policy_report
            .violations
            .iter()
            .filter(|v| !is_priority_code(&v.code))
            .take(5usize.saturating_sub(shown).max(3))
        {
            ui.label(
                RichText::new(format!(
                    "  [{}] {}: {}",
                    v.code,
                    v.node_id,
                    sanitize_ui_text(&v.message_de)
                ))
                .small()
                .color(tk.accent_primary),
            );
        }
    }

    // Explicit "Nicht verifiziert" gaps (missing FEM, unverified OEM source doc, missing physical measurements)
    let gaps = eg.unverified_verification_gaps_de();
    if !gaps.is_empty() {
        ui.add_space(3.0);
        for gap in &gaps {
            ui.colored_label(
                tk.accent_warning,
                RichText::new(format!("Nicht verifiziert: {}", sanitize_ui_text(gap))).small(),
            );
        }
    }

    if let Some(tel) = eg.structural_fem_telemetry() {
        let fem_col = if fem_stale {
            tk.accent_warning
        } else {
            tk.text_primary
        };
        ui.colored_label(
            fem_col,
            RichText::new(format!(
                "Struktur-FEM ({:?} / {:?} / {:?}): {} | u_max={:.5} mm | s_vM={:.2} MPa | {} DOFs | Masse {:.4} kg | Meshing {:.1} ms | Solve {:.1} ms | Gesamt {:.1} ms",
                tel.verdict,
                tel.status,
                tel.validation,
                tel.mesher_used,
                tel.max_displacement_mm,
                tel.max_von_mises_mpa,
                tel.num_dofs,
                tel.brep_mass_kg,
                tel.meshing_ms,
                tel.solve_ms,
                tel.elapsed_ms,
            ))
            .small(),
        );
        let short_bc = short_hash(&tel.bc_provenance_sha256, 12);
        let short_fcert = short_hash(&tel.certificate_sha256, 12);
        ui.label(
            RichText::new(format!(
                "FEM-Hashes: BC/Netz {short_bc} | Zertifikat {short_fcert}"
            ))
            .small()
            .color(tk.text_muted),
        );
        if let Some(ref t10) = tel.tet10_jacobian_cert {
            let t10_col = if t10.all_certified_positive() && !fem_stale {
                tk.accent_success
            } else if t10.all_certified_positive() {
                tk.accent_warning
            } else {
                tk.accent_primary
            };
            ui.colored_label(
                t10_col,
                RichText::new(format!(
                    "Tet10 Bernstein-Zertifikat: {}/{} positiv | {} invertiert | {} unentschieden | min_bernstein_lb={:.4e}",
                    t10.certified_positive_elements,
                    t10.total_elements,
                    t10.certified_inverted_elements,
                    t10.inconclusive_elements,
                    t10.min_bernstein_lb,
                ))
                .small(),
            );
        }
        let revs = eg.structural_fem_ledger_statuses();
        if !revs.is_empty() {
            let active_n = revs.iter().filter(|r| r.is_active).count();
            let stale_n = revs.len().saturating_sub(active_n);
            ui.label(
                RichText::new(format!(
                    "FEM-Revisions-Ledger: {} gespeichert ({} aktiv, {} archiviert/veraltet)",
                    revs.len(),
                    active_n,
                    stale_n
                ))
                .small()
                .color(tk.text_muted),
            );
        }
        ui.colored_label(
            tk.accent_warning,
            RichText::new(
                "Hinweis: ValidationLevel::NumericalSimulation (keine physische Pruefstand-Validierung; IndustrialRelease bleibt mit VALIDATION_LEVEL_TOO_LOW blockiert).",
            )
            .small(),
        );
    }

    if let Some(ref note) = state.last_refresh_summary {
        ui.label(
            RichText::new(sanitize_ui_text(note))
                .small()
                .color(tk.text_muted),
        );
    }

    egui::CollapsingHeader::new(
        RichText::new(format!("Evidenzknoten-Details ({})", eg.nodes.len())).small(),
    )
    .show(ui, |ui| {
        for node in eg.nodes.values() {
            let phys_n = node.physical_validation_history.len();
            let phys_txt = if phys_n > 0 {
                format!(" | {phys_n}x Physisch")
            } else {
                String::new()
            };
            ui.label(
                RichText::new(format!(
                    "- {} [{:?} / {:?} / {:?}{phys_txt}]: {}",
                    node.id.0,
                    node.verdict,
                    node.status,
                    node.validation,
                    sanitize_ui_text(&node.summary_de)
                ))
                .small()
                .color(tk.text_muted),
            );
        }
    });

    for lim in eg.limiting_factors.iter().take(3) {
        ui.label(
            RichText::new(format!("- {}", sanitize_ui_text(lim)))
                .small()
                .color(tk.accent_warning),
        );
    }
}

fn render_workholding_screening_section(
    state: &mut OptimizeLabState,
    ui: &mut egui::Ui,
    req_valid: bool,
    action: &mut OptimizeAction,
) {
    let tk = active_theme_tokens();
    ui.strong(
        RichText::new("Spannmittel-Kandidaten-Screening (getrennt vom aktiven 3D-Modell)")
            .color(tk.text_primary),
    );
    ui.add_space(3.0);

    let load_gate = state
        .can_load_selected_workholding_candidate()
        .map(str::to_string);
    ui.horizontal_wrapped(|ui| {
        let can_run = !state.workholding_job_running && req_valid;
        if ui
            .add_enabled(
                can_run,
                egui::Button::new(
                    RichText::new("Multi-Fidelity Spannmittel optimieren")
                        .strong()
                        .color(if can_run {
                            tk.accent_info
                        } else {
                            tk.disabled_text
                        }),
                ),
            )
            .clicked()
        {
            *action = OptimizeAction::RunWorkholdingMultiFidelity;
        }

        if state.workholding_job_running {
            ui.colored_label(
                tk.accent_info,
                RichText::new("Optimierung laeuft im Hintergrund...")
                    .small()
                    .strong(),
            );
            if ui
                .add(
                    egui::Button::new(RichText::new("Abbrechen").small().color(tk.accent_primary))
                        .stroke(Stroke::new(1.0_f32, tk.accent_primary)),
                )
                .clicked()
            {
                *action = OptimizeAction::CancelBackgroundWorkholding;
            }
        }

        let load_enabled = load_gate.is_ok();
        let load_btn = ui.add_enabled(
            load_enabled,
            egui::Button::new("Konzept-Kandidat uebernehmen (ohne Fertigungsfreigabe)"),
        );
        match load_gate {
            Ok(cid) => {
                if load_btn.clicked() {
                    *action = OptimizeAction::LoadWorkholdingCandidate(cid);
                }
            }
            Err(reason) => {
                let _ = load_btn.on_disabled_hover_text(sanitize_ui_text(&reason));
            }
        }
    });

    let Some(ref wr) = state.workholding_report else {
        ui.add_space(3.0);
        ui.label(
            RichText::new(
                "Noch kein Spannmittel-Screening berechnet. Kandidaten bleiben bis zur expliziten Uebernahme strikt getrennt vom aktiven 3D-Modell.",
            )
            .small()
            .color(tk.text_muted),
        );
        return;
    };

    ui.add_space(4.0);
    if !state.workholding_stale_reasons.is_empty() {
        Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.5_f32, tk.accent_primary))
            .corner_radius(CornerRadius::same(5))
            .inner_margin(Margin::symmetric(10, 6))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new("STALE / VERALTET — KANDIDATENBERICHT NICHT UEBERNEHMBAR")
                        .strong()
                        .size(12.5),
                );
                for reason in &state.workholding_stale_reasons {
                    ui.label(
                        RichText::new(format!("- {}", sanitize_ui_text(reason)))
                            .small()
                            .color(tk.text_primary),
                    );
                }
            });
        ui.add_space(4.0);
    }

    ui.label(RichText::new(sanitize_ui_text(&wr.summary_de)).small());
    ui.label(
        RichText::new(format!(
            "Policy: {} | Screening bestanden: {}/{} | Policy-konform: {} | Bester Kandidat: {}",
            wr.policy_name,
            wr.stage3_screening_passed_count,
            wr.stage3_brep_evaluated,
            wr.stage3_verified_count,
            wr.best_candidate_id.as_deref().unwrap_or("keiner")
        ))
        .small()
        .color(tk.text_muted),
    );

    if !wr.finalists.is_empty() {
        let mut clicked_candidate: Option<String> = None;
        let current_sel = state
            .selected_candidate_id
            .as_deref()
            .or(wr.best_candidate_id.as_deref());

        ui.add_space(4.0);
        egui::Grid::new("opt_workholding_finalists")
            .striped(true)
            .spacing([8.0, 3.0])
            .show(ui, |ui| {
                ui.strong("Kandidat");
                ui.strong("Masse");
                ui.strong("F_rad");
                ui.strong("WC-Grip SF");
                ui.strong("Screening / Provenienz");
                ui.end_row();
                for fin in wr.finalists.iter().take(6) {
                    let cid = &fin.params.candidate_id;
                    let is_best = wr.best_candidate_id.as_deref() == Some(cid.as_str());
                    let is_selected = current_sel == Some(cid.as_str());
                    let label = if is_best {
                        format!("#{} {} (Best)", fin.rank, cid)
                    } else {
                        format!("#{} {}", fin.rank, cid)
                    };
                    if ui.selectable_label(is_selected, label).clicked() {
                        clicked_candidate = Some(cid.clone());
                    }
                    ui.label(format!("{:.2} kg", fin.exact_mass_kg));
                    ui.label(format!("{:.1} kN", fin.radial_clamping_force_kn));
                    ui.label(format!("{:.2}", fin.worst_case_grip_sf));

                    let fem_tag = if fin.fem_verified {
                        "FEM: OK"
                    } else {
                        "FEM: nicht verifiziert"
                    };
                    let oem_tag = match wr.requirements.manufacturer_spec.as_ref() {
                        Some(spec) if spec.is_verified_source_document() => "OEM: Datei-SHA256",
                        Some(_) => "OEM: nicht verifiziert",
                        None => "OEM: keine",
                    };
                    let status_col = if !fin.screening_passed {
                        tk.accent_primary
                    } else if fin.release_allowed && wr.policy_name != "concept_design" {
                        tk.accent_success
                    } else {
                        tk.accent_warning
                    };
                    let pareto_prefix = if fin.is_pareto_optimal {
                        "Pareto | "
                    } else {
                        ""
                    };
                    let screen_txt = if fin.screening_passed {
                        "Screening OK"
                    } else {
                        "Screening FAIL"
                    };
                    ui.colored_label(
                        status_col,
                        RichText::new(format!(
                            "{pareto_prefix}{screen_txt} | {fem_tag} | {oem_tag}"
                        ))
                        .small(),
                    );
                    ui.end_row();
                }
            });

        if let Some(cid) = clicked_candidate {
            state.selected_candidate_id = Some(cid);
        }

        // Separate candidate inspection box (NEVER mutates active document's `state.evidence_graph`!)
        let active_sel_id = state
            .selected_candidate_id
            .as_deref()
            .or(wr.best_candidate_id.as_deref());
        if let Some(fin) = active_sel_id.and_then(|cid| wr.find_finalist(cid)) {
            ui.add_space(4.0);
            Frame::NONE
                .fill(tk.faint_bg)
                .stroke(Stroke::new(1.0_f32, tk.border))
                .corner_radius(CornerRadius::same(4))
                .inner_margin(Margin::symmetric(8, 6))
                .show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.strong(
                        RichText::new(format!(
                            "Kandidaten-Vorschau '{}' (getrennt vom aktiven 3D-Modell)",
                            fin.params.candidate_id
                        ))
                        .small()
                        .color(tk.text_primary),
                    );
                    ui.label(
                        RichText::new(format!(
                            "Geometrie: OD={:.1} mm | L={:.1} mm | ID={:.1} mm | Keil={:.1} deg | Zugkraft={:.1} kN | t_min={:.2} mm | TIR_P99.73={:.1} um",
                            fin.params.outer_diameter_mm,
                            fin.params.body_length_mm,
                            fin.params.bore_diameter_mm,
                            fin.params.wedge_angle_deg,
                            fin.params.axial_draw_force_kn,
                            fin.min_wall_thickness_mm,
                            fin.p9973_tir_um,
                        ))
                        .small()
                        .color(tk.text_primary),
                    );
                    ui.colored_label(
                        if fin.release_allowed && wr.policy_name != "concept_design" {
                            tk.accent_success
                        } else {
                            tk.accent_warning
                        },
                        RichText::new(format!(
                            "Nachweisniveau: {} | {}",
                            sanitize_ui_text(&fin.verification_level_label_de),
                            if fin.fem_verified {
                                "FEM: verifiziert"
                            } else {
                                "FEM: nicht verifiziert"
                            }
                        ))
                        .small(),
                    );
                    for pv in fin.policy_violations.iter().take(3) {
                        ui.label(
                            RichText::new(format!("  Policy-Hinweis: {}", sanitize_ui_text(pv)))
                                .small()
                                .color(tk.accent_primary),
                        );
                    }
                });
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DeltaGoal {
    LowerIsBetter,
    HigherIsBetter,
    Neutral,
}

fn delta_color(delta: f64, goal: DeltaGoal) -> Color32 {
    let tk = active_theme_tokens();
    if delta.abs() < 1.0e-6 {
        return tk.text_muted;
    }
    match goal {
        DeltaGoal::LowerIsBetter => {
            if delta < 0.0 {
                tk.accent_success
            } else {
                tk.accent_primary
            }
        }
        DeltaGoal::HigherIsBetter => {
            if delta > 0.0 {
                tk.accent_success
            } else {
                tk.accent_primary
            }
        }
        DeltaGoal::Neutral => tk.accent_info,
    }
}

fn delta_row_f64(
    ui: &mut egui::Ui,
    label: &str,
    before: f64,
    after: f64,
    decimals: usize,
    goal: DeltaGoal,
) {
    let delta = after - before;
    ui.strong(label);
    ui.label(format!("{before:.decimals$}"));
    ui.label(RichText::new(format!("{after:.decimals$}")).strong());
    ui.colored_label(
        delta_color(delta, goal),
        RichText::new(format!("{delta:+.decimals$}")).strong(),
    );
    ui.end_row();
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::engineering::{TemperatureDeltaK, TorqueNm};
    use hainbuch_core::evidence::ValidationLevel;
    use hainbuch_core::optimizer::capture_engineering_snapshot;
    use hainbuch_core::workholding::optimize_workholding_system_cancellable;
    use hainbuch_core::PartDocument;

    fn collect_painted_texts(out: &egui::FullOutput) -> Vec<(String, egui::Rect)> {
        fn walk(shape: &egui::epaint::Shape, acc: &mut Vec<(String, egui::Rect)>) {
            match shape {
                egui::epaint::Shape::Text(ts) => {
                    let rect = ts.galley.rect.translate(ts.pos.to_vec2());
                    acc.push((ts.galley.text().to_string(), rect));
                }
                egui::epaint::Shape::Vec(v) => {
                    for s in v {
                        walk(s, acc);
                    }
                }
                _ => {}
            }
        }
        let mut acc = Vec::new();
        for clipped in &out.shapes {
            walk(&clipped.shape, &mut acc);
        }
        acc
    }

    fn click_raw_input(pos: egui::Pos2) -> egui::RawInput {
        let mut raw = egui::RawInput::default();
        raw.events.push(egui::Event::PointerMoved(pos));
        raw.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        raw.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        raw
    }

    fn run_optimize_frame(
        ctx: &egui::Context,
        raw: egui::RawInput,
        state: &mut OptimizeLabState,
        ctrl: &DocumentController,
        active_fem_cert: Option<&str>,
    ) -> (egui::FullOutput, OptimizeAction) {
        let mut action = OptimizeAction::None;
        let out = ctx.run(raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    action = ui_optimize_lab(state, ui, ctrl, None, &[], active_fem_cert);
                });
            });
        });
        (out, action)
    }

    fn setup_fresh_state(
        policy_choice: EvidencePolicyChoice,
    ) -> (DocumentController, OptimizeLabState) {
        let ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let mut state = OptimizeLabState {
            policy_choice,
            ..Default::default()
        };
        // Align requirements with flange envelope so all 5 analytical/B-Rep nodes pass cleanly
        state.workholding_req.operating_rpm = Rpm(30.0);
        state.workholding_req.manufacturer_max_rpm = Rpm(8_000.0);
        state.workholding_req.max_runout_um = 18.0;
        state.workholding_req.min_wall_thickness_mm = LengthMm(2.0);
        state.workholding_req.workpiece_id = LengthMm(0.0);
        state.workholding_req.delta_temp_k = TemperatureDeltaK(15.0);
        state.workholding_req.max_brep_finalists = 2;

        let build = ctrl.doc.rebuild(0.2);
        let scenario = state
            .build_engineering_scenario()
            .expect("valid default scenario");
        let graph = EngineeringEvidenceGraph::build(&ctrl.doc, &build, &scenario);
        let policy = state.selected_validation_policy();
        let decision = graph.evaluate_release(&policy);
        let ev_id = state.compute_live_evidence_identity(&ctrl, None);
        state.install_evidence_graph(graph, decision, ev_id, "Fresh test build");

        let req = state
            .effective_workholding_requirements()
            .expect("valid default workholding req");
        let wr = optimize_workholding_system_cancellable(&req, &policy, None)
            .expect("workholding optimization");
        assert!(
            wr.best_candidate_id.is_some(),
            "expected a valid screening winner: {}",
            wr.summary_de
        );
        let wh_id = state.compute_live_workholding_identity();
        state.install_workholding_report(wr, wh_id);
        (ctrl, state)
    }

    #[test]
    fn optimize_lab_headless_smoke_with_snapshot_and_delta_table() {
        let ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let mut state = OptimizeLabState::default();
        let snap = capture_engineering_snapshot(
            &ctrl.doc,
            state.balance_cfg.rpm,
            state.balance_cfg.axis,
            state.balance_cfg.target_grade,
        )
        .expect("capture engineering snapshot");
        let mut improved = snap.clone();
        improved.balancing_g_mm_s = (snap.balancing_g_mm_s * 0.1).min(0.5);
        improved.eccentricity_um = snap.eccentricity_um * 0.1;
        improved.kss_flow_l_min = snap.kss_flow_l_min + 5.0;

        state.current_snapshot = Some(snap.clone());
        state.snapshot_mesh_rev = ctrl.mesh_revision;
        state.last_result = Some(OptimizationActionResult {
            action_name: "Smoke-Test Optimierung".to_string(),
            applied: true,
            feature_id_added: Some(99),
            summary_de: "Test-Verbesserung erfolgreich verifiziert.".to_string(),
            details_de: vec!["0 OCCT Rebuild-Fehler.".to_string()],
            before: snap,
            after: improved,
        });

        let ctx = egui::Context::default();
        let (_, act) = run_optimize_frame(&ctx, egui::RawInput::default(), &mut state, &ctrl, None);
        assert_eq!(act, OptimizeAction::None);
    }

    #[test]
    fn optimize_sync_handles_22mm_part_without_clamp_panic_and_sanitizes_ui_text() {
        let mut doc = PartDocument::empty("SmallShaft_22mm");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_circle(0.0, 0.0, 11.0, false); // Ø22 mm -> 20.0 < D < 24.0
        let sk_id = doc.push_feature(
            "Skizze",
            hainbuch_core::FeatureKind::Sketch {
                plane: hainbuch_core::PlaneRef::new(hainbuch_core::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Welle",
            hainbuch_core::FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        let ctrl = DocumentController::new(doc);
        let mut state = OptimizeLabState::default();
        state.sync_from_controller(&ctrl);
        assert!(state.kss_bcd_mm.is_finite() && state.kss_bcd_mm >= 12.0);

        let clean = sanitize_ui_text("G 12.0 → 0.4 — ΔTIR ≤ 5 µm, Re ≥ 4000");
        assert!(
            clean.chars().all(|c| (c as u32) <= 0x00FF),
            "Sanitized UI text must contain only Latin-1/ASCII: {clean}"
        );
        assert!(clean.contains("->") && clean.contains("<=") && clean.contains(">="));
    }

    #[test]
    fn oem_spec_modes_enforce_honest_provenance_and_never_fabricate_defaults() {
        let mut state = OptimizeLabState::default();
        assert_eq!(state.oem_spec_mode, OemSpecMode::None);
        assert!(state.oem_vendor.is_empty());
        assert!(state.oem_product_family.is_empty());
        assert!(state.oem_product_code.is_empty());
        assert!(state.oem_product_revision.is_empty());
        assert_eq!(state.oem_max_rpm, 0.0);
        assert_eq!(state.oem_max_axial_draw_force_kn, 0.0);
        assert_eq!(state.oem_max_clamping_force_kn, 0.0);
        assert_eq!(state.oem_min_workpiece_od_mm, 0.0);
        assert_eq!(state.oem_max_workpiece_od_mm, 0.0);
        assert_eq!(state.build_manufacturer_spec().expect("none mode"), None);

        // Switching to ManualAssumption with empty fields MUST fail closed
        state.oem_spec_mode = OemSpecMode::ManualAssumption;
        assert!(state.build_manufacturer_spec().is_err());

        // Populating explicit user assumptions preserves exact values (no 0.4x or 4..120 mm invention!)
        state.oem_vendor = "TestWerkzeugbau".into();
        state.oem_product_family = "Spannkopf-Test".into();
        state.oem_product_code = "SK-50-SYN".into();
        state.oem_product_revision = "Rev-A".into();
        state.oem_max_rpm = 9_000.0;
        state.oem_max_axial_draw_force_kn = 55.0;
        state.oem_max_clamping_force_kn = 130.0;
        state.oem_min_workpiece_od_mm = 12.0;
        state.oem_max_workpiece_od_mm = 65.0;
        state.oem_assumption_note = "Vorlaeufige Ingenieur-Schaetzung fuer Konzeptstudie".into();

        let manual = state
            .build_manufacturer_spec()
            .expect("valid manual assumption")
            .expect("some spec");
        assert!(matches!(
            manual.provenance,
            ManufacturerSpecProvenance::ManualAssumption { .. }
        ));
        assert!(!manual.is_verified_source_document());
        assert!(!manual.validate_provenance_for_release().is_empty());
        assert!((manual.max_axial_draw_force_n.0 - 55_000.0).abs() < 1e-6);
        assert_eq!(manual.min_workpiece_od_mm, Some(LengthMm(12.0)));
        assert_eq!(manual.max_workpiece_od_mm, Some(LengthMm(65.0)));

        // Single source of truth: both WorkholdingRequirements and EngineeringScenario carry identical OEM spec
        let eff_req = state
            .effective_workholding_requirements()
            .expect("effective req");
        let eff_sc = state
            .build_engineering_scenario()
            .expect("effective scenario");
        assert_eq!(eff_req.manufacturer_spec, Some(manual.clone()));
        assert_eq!(eff_sc.manufacturer_spec, Some(manual));

        // VerifiedSourceDocument fails closed until a real local file is hashed & bound
        state.oem_spec_mode = OemSpecMode::VerifiedSourceDocument;
        assert!(state.build_manufacturer_spec().is_err());

        let tmp_dir = crate::workspaces::LabTempDir::new("oem_ui_test").expect("temp dir");
        let doc_path = tmp_dir.path().join("synthetic_oem_spec.txt");
        let bytes = b"SYNTHETIC-TEST-OEM-SPEC SK-50-SYN Rev-A max_rpm=9000 draw_kn=55\n";
        std::fs::write(&doc_path, bytes).expect("write synthetic doc");

        state.oem_datasheet_ref = "DS-SYN-50".into();
        state.oem_source_media_type = "text/plain".into();
        state.oem_source_units = "SI (mm, N, rpm)".into();
        state.oem_verified_by = "QA-Synthetic-Test".into();
        state.oem_verified_date_iso = "2026-12-28".into();

        let bound = state
            .bind_verified_oem_datasheet_file(&doc_path)
            .expect("bind synthetic file");
        assert!(bound.is_verified_source_document());
        assert!(bound.validate_provenance_for_release().is_empty());
        assert_eq!(
            state
                .build_manufacturer_spec()
                .expect("verified build")
                .expect("some verified"),
            bound
        );

        // Editing any form field after binding MUST immediately fail closed until re-verified
        state.oem_product_revision = "Rev-B".into();
        assert!(state.build_manufacturer_spec().is_err());
        assert!(!state.verified_binding_matches_form(&bound).is_empty());

        // Restore revision, then modify file bytes on disk -> reverify MUST fail closed with SHA mismatch
        state.oem_product_revision = "Rev-A".into();
        assert!(state.reverify_bound_oem_datasheet_file().is_ok());
        std::fs::write(&doc_path, b"TAMPERED-CONTENT").expect("tamper file");
        let err = state
            .reverify_bound_oem_datasheet_file()
            .expect_err("modified file must fail SHA check");
        assert!(err.contains("SHA-256"), "unexpected error: {err}");
        assert!(state.build_manufacturer_spec().is_err());
    }

    #[test]
    fn frame0_stale_detection_covers_all_scenario_oem_policy_and_model_inputs() {
        let (base_ctrl, base_state) = setup_fresh_state(EvidencePolicyChoice::ConceptDesign);

        // Baseline Frame 0 is fresh and Load is enabled
        {
            let ctx = egui::Context::default();
            let mut st = base_state.clone();
            let (out, _) =
                run_optimize_frame(&ctx, egui::RawInput::default(), &mut st, &base_ctrl, None);
            let texts: Vec<String> = collect_painted_texts(&out)
                .into_iter()
                .map(|(t, _)| t)
                .collect();
            assert!(st.evidence_stale_reasons.is_empty());
            assert!(st.workholding_stale_reasons.is_empty());
            assert!(st.can_load_selected_workholding_candidate().is_ok());
            assert!(texts
                .iter()
                .any(|t| t.contains("KONZEPT / ENTWURF (NICHT FREIGEGEBEN)")));
            assert!(!texts.iter().any(|t| t.contains("STALE / VERALTET")));
        }

        // Every scenario / OEM / policy mutation MUST flip stale on FRAME 0 with ZERO mesh_revision change!
        type StateMutationCase<'a> = (&'a str, Box<dyn Fn(&mut OptimizeLabState)>, bool, bool);
        let scenario_mutations: Vec<StateMutationCase<'_>> = vec![
            (
                "operating_rpm",
                Box::new(|s| s.workholding_req.operating_rpm = Rpm(1_200.0)),
                true,
                true,
            ),
            (
                "manufacturer_max_rpm",
                Box::new(|s| s.workholding_req.manufacturer_max_rpm = Rpm(9_500.0)),
                true,
                true,
            ),
            (
                "cutting_torque",
                Box::new(|s| s.workholding_req.cutting_torque = TorqueNm(145.0)),
                true,
                true,
            ),
            (
                "delta_temp_k",
                Box::new(|s| s.workholding_req.delta_temp_k = TemperatureDeltaK(35.0)),
                true,
                true,
            ),
            (
                "workpiece_friction_mu",
                Box::new(|s| s.workholding_req.workpiece_friction_mu = 0.16),
                true,
                true,
            ),
            (
                "friction_uncertainty_pct",
                Box::new(|s| s.workholding_req.friction_uncertainty_pct = 25.0),
                true,
                true,
            ),
            (
                "workpiece_od",
                Box::new(|s| s.workholding_req.workpiece_od = LengthMm(44.0)),
                true,
                true,
            ),
            (
                "workpiece_id",
                Box::new(|s| s.workholding_req.workpiece_id = LengthMm(12.0)),
                true,
                true,
            ),
            (
                "workpiece_material",
                Box::new(|s| {
                    s.workholding_req.workpiece_material = MaterialKind::Aluminum6061;
                }),
                true,
                true,
            ),
            (
                "chuck_material",
                Box::new(|s| {
                    s.workholding_req.chuck_material = MaterialKind::TitaniumTi6Al4V;
                }),
                false,
                true,
            ),
            (
                "min_wall_thickness_mm",
                Box::new(|s| s.workholding_req.min_wall_thickness_mm = LengthMm(3.5)),
                true,
                true,
            ),
            (
                "max_runout_um",
                Box::new(|s| s.workholding_req.max_runout_um = 10.0),
                true,
                true,
            ),
            (
                "min_clamping_force_kn",
                Box::new(|s| s.workholding_req.min_clamping_force_kn = 35.0),
                false,
                true,
            ),
            (
                "max_mass_kg",
                Box::new(|s| s.workholding_req.max_mass_kg = 3.2),
                false,
                true,
            ),
            (
                "oem_mode_manual",
                Box::new(|s| {
                    s.oem_spec_mode = OemSpecMode::ManualAssumption;
                    s.oem_vendor = "TestOEM".into();
                    s.oem_product_family = "Fam".into();
                    s.oem_product_code = "Code-1".into();
                    s.oem_product_revision = "R1".into();
                    s.oem_max_rpm = 8_000.0;
                    s.oem_max_axial_draw_force_kn = 50.0;
                    s.oem_assumption_note = "Annahme".into();
                }),
                true,
                true,
            ),
            (
                "policy_choice",
                Box::new(|s| s.policy_choice = EvidencePolicyChoice::DigitalTwinRelease),
                true,
                true,
            ),
        ];

        for (label, mutate, expect_ev_stale, expect_wh_stale) in scenario_mutations {
            let ctx = egui::Context::default();
            let mut st = base_state.clone();
            mutate(&mut st);

            // Frame 0: render directly after mutation without any prior sync call!
            let (out, act) =
                run_optimize_frame(&ctx, egui::RawInput::default(), &mut st, &base_ctrl, None);
            assert_eq!(act, OptimizeAction::None);
            let texts = collect_painted_texts(&out);

            if expect_ev_stale {
                assert!(
                    !st.evidence_stale_reasons.is_empty(),
                    "Mutation '{label}' must mark evidence_graph stale on Frame 0"
                );
                assert!(
                    !st.release_decision
                        .as_ref()
                        .expect("decision")
                        .release_allowed,
                    "Mutation '{label}' must block release_decision on Frame 0"
                );
                assert!(
                    texts
                        .iter()
                        .any(|(t, _)| t.contains("STALE / VERALTET — NICHT FREIGABEFAEHIG")),
                    "Mutation '{label}' must paint STALE banner on Frame 0"
                );
                assert!(
                    !texts
                        .iter()
                        .any(|(t, _)| t.contains("AKTUELL / POLICY ERFUELLT")),
                    "Mutation '{label}' must NEVER paint green AKTUELL banner on Frame 0"
                );
            }
            if expect_wh_stale {
                assert!(
                    !st.workholding_stale_reasons.is_empty(),
                    "Mutation '{label}' must mark workholding_report stale on Frame 0"
                );
                assert!(
                    st.can_load_selected_workholding_candidate().is_err(),
                    "Mutation '{label}' must disable candidate Load on Frame 0"
                );
                // Clicking disabled Load button on next frame must NOT emit LoadWorkholdingCandidate
                let load_rect = texts
                    .iter()
                    .find(|(t, _)| {
                        t.contains("Konzept-Kandidat uebernehmen (ohne Fertigungsfreigabe)")
                    })
                    .map(|(_, r)| *r)
                    .expect("load button rect");
                let (_, click_act) = run_optimize_frame(
                    &ctx,
                    click_raw_input(load_rect.center()),
                    &mut st,
                    &base_ctrl,
                    None,
                );
                assert_eq!(
                    click_act,
                    OptimizeAction::None,
                    "Disabled Load button after '{label}' must not fire action"
                );
            }
        }

        // Verify scenario_only_changed distinguishes scenario-only drift from model/FEM drift
        let mut st_sc = base_state.clone();
        st_sc.workholding_req.operating_rpm = Rpm(6_750.0);
        let sum_sc = st_sc.evaluate_live_freshness(&base_ctrl, None);
        assert!(sum_sc.evidence_scenario_only_drifted);

        // Active FEM certificate change MUST flip Evidence Graph stale on Frame 0 (and NOT scenario_only)
        let mut st_fem = base_state.clone();
        let sum_fem =
            st_fem.evaluate_live_freshness(&base_ctrl, Some("deadbeef".repeat(8).as_str()));
        assert!(!sum_fem.evidence_is_fresh);
        assert!(!sum_fem.evidence_scenario_only_drifted);
        assert!(st_fem
            .evidence_stale_reasons
            .iter()
            .any(|r| r.contains("3D-FEM-Ergebniszertifikat")));

        // Same doc_name but different model material MUST flip Evidence Graph stale on Frame 0
        let mut other_doc = PartDocument::sample_hainbuch_flange();
        other_doc.material = MaterialKind::TitaniumTi6Al4V;
        let other_ctrl = DocumentController::new(other_doc);
        let mut st_mod = base_state.clone();
        let sum_mod = st_mod.evaluate_live_freshness(&other_ctrl, None);
        assert!(!sum_mod.evidence_is_fresh);
        assert!(!sum_mod.evidence_scenario_only_drifted);
        assert!(st_mod
            .evidence_stale_reasons
            .iter()
            .any(|r| r.contains("3D-Modell")));
    }

    #[test]
    fn policy_bound_banner_separates_all_four_states_and_never_uses_raw_release_allowed() {
        let (ctrl, base_state) = setup_fresh_state(EvidencePolicyChoice::ConceptDesign);
        let eg = base_state
            .evidence_graph
            .as_ref()
            .expect("evidence graph")
            .clone();
        // Raw solver graph passed analytical checks (`eg.release_allowed == true`),
        // yet has NO FEM, NO verified OEM source document, and NO physical calibration!
        assert!(eg.release_allowed);

        // State 1: ConceptDesign (current) -> KONZEPT / ENTWURF (NICHT FREIGEGEBEN) + explicit "Nicht verifiziert"
        {
            let ctx = egui::Context::default();
            let mut st = base_state.clone();
            let (out, _) =
                run_optimize_frame(&ctx, egui::RawInput::default(), &mut st, &ctrl, None);
            let texts: Vec<String> = collect_painted_texts(&out)
                .into_iter()
                .map(|(t, _)| t)
                .collect();
            assert!(texts
                .iter()
                .any(|t| t.contains("KONZEPT / ENTWURF (NICHT FREIGEGEBEN)")));
            assert!(!texts
                .iter()
                .any(|t| t.contains("AKTUELL / POLICY ERFUELLT")));
            assert!(texts.iter().any(|t| t.contains("Nicht verifiziert")));
        }

        // State 2: IndustrialRelease (current, fresh for IndustrialRelease) -> BLOCKIERT (NEVER green!)
        {
            let ctx = egui::Context::default();
            let mut st = base_state.clone();
            st.policy_choice = EvidencePolicyChoice::IndustrialRelease;
            let dec = eg.evaluate_release(&st.selected_validation_policy());
            assert!(!dec.release_allowed);
            let id = st.compute_live_evidence_identity(&ctrl, None);
            st.install_evidence_graph(eg.clone(), dec, id, "Industrial policy check");
            let (out, _) =
                run_optimize_frame(&ctx, egui::RawInput::default(), &mut st, &ctrl, None);
            let texts: Vec<String> = collect_painted_texts(&out)
                .into_iter()
                .map(|(t, _)| t)
                .collect();
            assert!(texts
                .iter()
                .any(|t| t.contains("BLOCKIERT (POLICY NICHT ERFUELLT)")));
            assert!(!texts
                .iter()
                .any(|t| t.contains("AKTUELL / POLICY ERFUELLT")));
            assert!(!texts.iter().any(|t| t.contains("Freigabe=JA")));
            assert!(texts.iter().any(|t| t.contains("VALIDATION_LEVEL_TOO_LOW")));
            assert!(texts.iter().any(|t| t.contains("Nicht verifiziert")));
        }

        // State 3: IndustrialRelease genuinely satisfied (all nodes IndependentlyBenchmarked + valid cert)
        // -> AKTUELL / POLICY ERFUELLT
        {
            let ctx = egui::Context::default();
            let mut upgraded = eg.clone();
            for node in upgraded.nodes.values_mut() {
                if node.validation < ValidationLevel::IndependentlyBenchmarked {
                    node.validation = ValidationLevel::IndependentlyBenchmarked;
                }
            }
            upgraded.recompute_certificate();
            let mut st = base_state.clone();
            st.policy_choice = EvidencePolicyChoice::IndustrialRelease;
            let dec = upgraded.evaluate_release(&st.selected_validation_policy());
            assert!(
                dec.release_allowed,
                "upgraded benchmarked graph should satisfy industrial_release: {:?}",
                dec.policy_report.violations
            );
            let id = st.compute_live_evidence_identity(&ctrl, None);
            st.install_evidence_graph(upgraded, dec, id, "Benchmarked graph");
            // Old ConceptDesign workholding report must stay independently STALE after policy switch!
            let (out_with_stale_wh, _) =
                run_optimize_frame(&ctx, egui::RawInput::default(), &mut st, &ctrl, None);
            let texts_with_stale_wh: Vec<String> = collect_painted_texts(&out_with_stale_wh)
                .into_iter()
                .map(|(t, _)| t)
                .collect();
            assert!(texts_with_stale_wh
                .iter()
                .any(|t| t.contains("AKTUELL / POLICY ERFUELLT")));
            assert!(texts_with_stale_wh
                .iter()
                .any(|t| t.contains("KANDIDATENBERICHT NICHT UEBERNEHMBAR")));
            assert!(!texts_with_stale_wh
                .iter()
                .any(|t| t.contains("STALE / VERALTET — NICHT FREIGABEFAEHIG")));

            // Without a stale workholding report, zero STALE banner appears anywhere
            st.workholding_report = None;
            st.workholding_captured_identity = None;
            let (out, _) =
                run_optimize_frame(&ctx, egui::RawInput::default(), &mut st, &ctrl, None);
            let texts: Vec<String> = collect_painted_texts(&out)
                .into_iter()
                .map(|(t, _)| t)
                .collect();
            assert!(texts
                .iter()
                .any(|t| t.contains("AKTUELL / POLICY ERFUELLT")));
            assert!(!texts.iter().any(|t| t.contains("STALE / VERALTET")));
        }

        // State 4: Stale drift -> STALE / VERALTET — NICHT FREIGABEFAEHIG
        {
            let ctx = egui::Context::default();
            let mut st = base_state.clone();
            st.workholding_req.delta_temp_k = TemperatureDeltaK(42.0);
            let (out, _) =
                run_optimize_frame(&ctx, egui::RawInput::default(), &mut st, &ctrl, None);
            let texts: Vec<String> = collect_painted_texts(&out)
                .into_iter()
                .map(|(t, _)| t)
                .collect();
            assert!(texts
                .iter()
                .any(|t| t.contains("STALE / VERALTET — NICHT FREIGABEFAEHIG")));
            assert!(!texts
                .iter()
                .any(|t| t.contains("AKTUELL / POLICY ERFUELLT")));
        }
    }

    #[test]
    fn workholding_candidate_selection_cancel_and_load_button_gating() {
        let ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let mut state = OptimizeLabState {
            policy_choice: EvidencePolicyChoice::IndustrialRelease,
            ..Default::default()
        };
        state.workholding_req.max_brep_finalists = 2;

        let req = state
            .effective_workholding_requirements()
            .expect("valid default workholding req");
        let policy = state.selected_validation_policy();
        let wr =
            optimize_workholding_system_cancellable(&req, &policy, None).expect("workholding run");
        let best_id = wr
            .best_candidate_id
            .clone()
            .expect("expected screening winner");
        let wh_id = state.compute_live_workholding_identity();
        state.install_workholding_report(wr, wh_id);

        // Installing a workholding report MUST NEVER populate or overwrite active document's evidence_graph!
        assert!(state.evidence_graph.is_none());
        assert_eq!(
            state.selected_candidate_id.as_deref(),
            Some(best_id.as_str())
        );

        let ctx = egui::Context::default();
        // Frame 1: fresh report with screening-passed concept candidate (even under IndustrialRelease where FEM is unverified)
        let (out1, _) =
            run_optimize_frame(&ctx, egui::RawInput::default(), &mut state, &ctrl, None);
        let texts1 = collect_painted_texts(&out1);
        assert!(texts1
            .iter()
            .any(|(t, _)| t.contains("FEM: nicht verifiziert")));
        assert!(state.can_load_selected_workholding_candidate().is_ok());

        // Clicking enabled concept Load button emits LoadWorkholdingCandidate(best_id)
        let load_rect = texts1
            .iter()
            .find(|(t, _)| t.contains("Konzept-Kandidat uebernehmen (ohne Fertigungsfreigabe)"))
            .map(|(_, r)| *r)
            .expect("load button rect");
        let (_, load_act) = run_optimize_frame(
            &ctx,
            click_raw_input(load_rect.center()),
            &mut state,
            &ctrl,
            None,
        );
        assert_eq!(
            load_act,
            OptimizeAction::LoadWorkholdingCandidate(best_id.clone())
        );

        // While running in background: Load is disabled and clicking Abbrechen emits CancelBackgroundWorkholding
        state.workholding_job_running = true;
        let (out_run, _) =
            run_optimize_frame(&ctx, egui::RawInput::default(), &mut state, &ctrl, None);
        assert!(state.can_load_selected_workholding_candidate().is_err());
        let texts_run = collect_painted_texts(&out_run);
        let cancel_rect = texts_run
            .iter()
            .find(|(t, _)| t == "Abbrechen")
            .map(|(_, r)| *r)
            .expect("cancel button rect");
        let (_, cancel_act) = run_optimize_frame(
            &ctx,
            click_raw_input(cancel_rect.center()),
            &mut state,
            &ctrl,
            None,
        );
        assert_eq!(cancel_act, OptimizeAction::CancelBackgroundWorkholding);

        // If selected candidate failed screening, Load MUST be disabled
        state.workholding_job_running = false;
        if let Some(ref mut rep) = state.workholding_report {
            if let Some(fin) = rep
                .finalists
                .iter_mut()
                .find(|f| f.params.candidate_id == best_id)
            {
                fin.screening_passed = false;
            }
        }
        assert!(state.can_load_selected_workholding_candidate().is_err());

        // Evidence background job cancel button works independently
        state.evidence_job_running = true;
        let (out_ev_run, _) =
            run_optimize_frame(&ctx, egui::RawInput::default(), &mut state, &ctrl, None);
        let texts_ev = collect_painted_texts(&out_ev_run);
        let ev_cancel_rect = texts_ev
            .iter()
            .find(|(t, _)| t == "Abbrechen")
            .map(|(_, r)| *r)
            .expect("evidence cancel button rect");
        let (_, ev_cancel_act) = run_optimize_frame(
            &ctx,
            click_raw_input(ev_cancel_rect.center()),
            &mut state,
            &ctrl,
            None,
        );
        assert_eq!(ev_cancel_act, OptimizeAction::CancelBackgroundEvidence);
    }
}
