//! Transactional CAD Document Controller:
//! Guarantees that multi-drag PropertyManager edits, interactive sketch edits, and feature
//! creation previews produce EXACTLY ONE Undo step on commit and ZERO history pollution on cancel.

use crate::document::autosave;
use hainbuch_core::{
    DependencyGraph, DetectedKnurl, DetectedThread, FeatureDiagnostic, FeatureId, FeatureKind,
    FeatureTiming, InertiaTensor, MeshQualityReport, PartDocument, RebuildCache, ResolvedRefPlane,
    UndoHistory,
};
use hainbuch_kernel::{BrepSolid, DeepHealReport, GeometryAuditReport, MassProperties, RenderMesh};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;

/// Live 3D viewport tessellation quality presets mapped directly to OCCT linear deflection (mm).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MeshQualityPreset {
    Draft,
    #[default]
    Standard,
    Fine,
    UltraFine,
}

impl MeshQualityPreset {
    pub const ALL: [MeshQualityPreset; 4] = [
        MeshQualityPreset::Draft,
        MeshQualityPreset::Standard,
        MeshQualityPreset::Fine,
        MeshQualityPreset::UltraFine,
    ];

    /// OCCT linear chordal deflection in millimeters.
    pub fn deflection_mm(self) -> f64 {
        match self {
            MeshQualityPreset::Draft => 0.35,
            MeshQualityPreset::Standard => 0.15,
            MeshQualityPreset::Fine => 0.06,
            MeshQualityPreset::UltraFine => 0.025,
        }
    }

    pub fn label_de(self) -> &'static str {
        match self {
            MeshQualityPreset::Draft => "Entwurf (0.35 mm)",
            MeshQualityPreset::Standard => "Standard (0.15 mm)",
            MeshQualityPreset::Fine => "Fein (0.06 mm)",
            MeshQualityPreset::UltraFine => "Ultra-Fein (0.025 mm)",
        }
    }

    pub fn short_label(self) -> &'static str {
        match self {
            MeshQualityPreset::Draft => "Entwurf",
            MeshQualityPreset::Standard => "Standard",
            MeshQualityPreset::Fine => "Fein",
            MeshQualityPreset::UltraFine => "Ultra-Fein",
        }
    }
}

/// Outcome of an off-live staged configuration activation via
/// [`DocumentController::activate_configuration_staged_with_undo`].
#[derive(Debug, Clone, PartialEq)]
pub struct ConfigurationSwitchOutcome {
    pub config_name: String,
    pub changed: bool,
    pub geometry_changed: bool,
    pub elapsed_ms: f64,
}

/// Outcome of an atomic staged Design-Table (CSV) commit via
/// [`DocumentController::apply_staged_design_table_with_undo`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DesignTableCommitOutcome {
    pub configs_imported: usize,
    pub parameters_mapped: usize,
    pub active_geometry_changed: bool,
    pub changed: bool,
}

/// Observable autosave health state surfaced directly in the desktop status bar.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum AutosaveStatus {
    #[default]
    Idle,
    Pending,
    Saved {
        saved_count: u64,
    },
    Failed(String),
}

/// Structured UI readout for linked external CAD source drift banners across Desktop surfaces.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LinkedSourceDriftBannerInfo {
    pub reason: String,
    pub recorded_source_sha256: Option<String>,
    pub live_source_sha256: Option<String>,
    pub detected_live_material: Option<hainbuch_core::MaterialKind>,
}

#[derive(Debug, Clone)]
pub struct ActiveTransaction {
    pub label: String,
    pub feature_id: Option<FeatureId>,
    pub snapshot: PartDocument,
    pub modified: bool,
}

pub struct DocumentController {
    pub doc: PartDocument,
    pub undo: UndoHistory,
    pub undo_labels: Vec<String>,
    pub redo_labels: Vec<String>,
    pub rebuild_cache: RebuildCache,
    pub current_file: Option<PathBuf>,
    pub current_project_file: Option<PathBuf>,
    pub dirty: bool,
    pub active_tx: Option<ActiveTransaction>,

    pub solid: Option<BrepSolid>,
    pub mesh: Arc<RenderMesh>,
    pub mesh_revision: u64,
    pub mesh_quality_preset: MeshQualityPreset,
    pub mass_props: MassProperties,
    pub mass_grams: f64,
    pub inertia_tensor: Option<InertiaTensor>,
    pub mesh_quality: Option<MeshQualityReport>,
    pub diagnostics: Vec<FeatureDiagnostic>,
    pub resolved_planes: Vec<ResolvedRefPlane>,
    pub resolved_parameters: HashMap<String, f64>,
    pub detected_threads: Vec<DetectedThread>,
    pub detected_knurls: Vec<DetectedKnurl>,
    pub feature_timings: Vec<FeatureTiming>,
    pub geometry_audit: Option<GeometryAuditReport>,
    pub last_heal_report: Option<DeepHealReport>,
    pub dag: DependencyGraph,
    pub tnp_registry: hainbuch_core::tnp::TnpRegistry,
    pub geometry_stale: bool,
    pub blocked_feature_ids: Vec<FeatureId>,
    pub linked_source_audit: Option<hainbuch_core::LinkedCadSourceAuditReport>,
    pub rebuild_ms: f64,
    pub autosave_status: AutosaveStatus,
    autosave_dirty_since: Option<std::time::Instant>,
    autosave_count: u64,
    /// Tracks child features that were cascade-suppressed when a parent feature was suppressed,
    /// so re-enabling the parent (and Undo/Redo) restores the complete suppression state & exact mass.
    suppression_cascades: HashMap<FeatureId, Vec<FeatureId>>,
    undo_cascades: Vec<HashMap<FeatureId, Vec<FeatureId>>>,
    redo_cascades: Vec<HashMap<FeatureId, Vec<FeatureId>>>,
}

impl DocumentController {
    pub fn new(doc: PartDocument) -> Self {
        let mut ctrl = Self {
            doc,
            undo: UndoHistory::default(),
            undo_labels: Vec::new(),
            redo_labels: Vec::new(),
            rebuild_cache: RebuildCache::default(),
            current_file: None,
            current_project_file: None,
            dirty: false,
            active_tx: None,
            solid: None,
            mesh: Arc::new(RenderMesh::default()),
            mesh_revision: 0,
            mesh_quality_preset: MeshQualityPreset::Standard,
            mass_props: MassProperties::default(),
            mass_grams: 0.0,
            inertia_tensor: None,
            mesh_quality: None,
            diagnostics: Vec::new(),
            resolved_planes: Vec::new(),
            resolved_parameters: HashMap::new(),
            detected_threads: Vec::new(),
            detected_knurls: Vec::new(),
            feature_timings: Vec::new(),
            geometry_audit: None,
            last_heal_report: None,
            dag: DependencyGraph::default(),
            tnp_registry: hainbuch_core::tnp::TnpRegistry::new(),
            geometry_stale: false,
            blocked_feature_ids: Vec::new(),
            linked_source_audit: None,
            rebuild_ms: 0.0,
            autosave_status: AutosaveStatus::Idle,
            autosave_dirty_since: None,
            autosave_count: 0,
            suppression_cascades: HashMap::new(),
            undo_cascades: Vec::new(),
            redo_cascades: Vec::new(),
        };
        ctrl.rebuild_no_autosave();
        ctrl
    }

    pub fn in_transaction(&self) -> bool {
        self.active_tx.is_some()
    }

    /// Returns `true` only when an open transaction has actually modified document state.
    pub fn has_modified_transaction(&self) -> bool {
        self.active_tx.as_ref().is_some_and(|tx| tx.modified)
    }

    /// Starts an interactive editing transaction (e.g. when modifying an existing feature in
    /// PropertyManager). Repeated calls while already editing the same feature are idempotent.
    pub fn begin_transaction(&mut self, label: impl Into<String>, feature_id: Option<FeatureId>) {
        if let Some(ref tx) = self.active_tx {
            if tx.feature_id == feature_id && feature_id.is_some() {
                return;
            }
            // Commit previous unfinished edit transaction before starting a new one
            self.commit_transaction();
        }
        self.active_tx = Some(ActiveTransaction {
            label: label.into(),
            feature_id,
            snapshot: self.doc.clone(),
            modified: false,
        });
    }

    /// Marks the active transaction as modified and triggers an incremental rebuild for live 3D feedback.
    pub fn mark_tx_modified_and_rebuild(&mut self) {
        if let Some(ref mut tx) = self.active_tx {
            tx.modified = true;
        }
        self.rebuild_no_autosave();
    }

    fn record_undo_entry(&mut self, snapshot: PartDocument, label: String) {
        self.undo.push(snapshot);
        self.undo_labels.push(label);
        self.undo_cascades.push(self.suppression_cascades.clone());
        if self.undo_labels.len() > 50 {
            self.undo_labels.remove(0);
        }
        if self.undo_cascades.len() > 50 {
            self.undo_cascades.remove(0);
        }
        self.redo_labels.clear();
        self.redo_cascades.clear();
    }

    /// Records the exact list of previously-active child features that were cascade-suppressed
    /// alongside `parent_id`, so re-enabling `parent_id` restores the complete feature tree state.
    pub fn record_suppression_cascade(
        &mut self,
        parent_id: FeatureId,
        cascaded_children: Vec<FeatureId>,
    ) {
        if !cascaded_children.is_empty() {
            self.suppression_cascades
                .insert(parent_id, cascaded_children);
        }
    }

    /// Commits the active transaction as ONE atomic Undo step (or discards silently if unmodified).
    /// Direct-Edit (`DeleteFace`/`MoveFace`) transactions that produced a rebuild error fail closed
    /// and roll back atomically with **0** Undo entries.
    pub fn commit_transaction(&mut self) -> Option<String> {
        self.commit_transaction_checked().ok().flatten()
    }

    /// Checked variant of [`Self::commit_transaction`] returning an explicit diagnostic when a
    /// failing Direct-Edit (`DeleteFace`/`MoveFace`) transaction is atomically rolled back.
    pub fn commit_transaction_checked(&mut self) -> Result<Option<String>, String> {
        let Some(tx) = self.active_tx.take() else {
            return Ok(None);
        };
        if !tx.modified {
            return Ok(None);
        }
        if let Some(fid) = tx.feature_id {
            let is_direct_edit = self.doc.feature(fid).is_some_and(|f| {
                matches!(
                    f.kind,
                    FeatureKind::DeleteFace { .. } | FeatureKind::MoveFace { .. }
                )
            });
            if is_direct_edit {
                let err_msgs: Vec<String> = self
                    .diagnostics
                    .iter()
                    .filter(|d| {
                        d.feature_id == fid && d.severity == hainbuch_core::eval::Severity::Error
                    })
                    .map(|d| format!("[{:?}] {}", d.code, d.message))
                    .collect();
                if !err_msgs.is_empty() || self.geometry_stale || self.solid.is_none() {
                    let detail = if err_msgs.is_empty() {
                        "Kein gueltiger 3D-Koerper nach Direct-Edit-Bearbeitung".to_string()
                    } else {
                        err_msgs.join("; ")
                    };
                    self.doc = tx.snapshot;
                    self.rebuild_no_autosave();
                    return Err(format!(
                        "Direct-Edit-Aenderung '{}' konnte nicht uebernommen werden (atomarer Rollback, 0 Undo-Eintraege): {detail}",
                        tx.label
                    ));
                }
            }
        }
        self.record_undo_entry(tx.snapshot, tx.label.clone());
        self.dirty = true;
        self.rebuild();
        Ok(Some(tx.label))
    }

    /// Cancels the active transaction and restores the exact pre-edit document with ZERO undo pollution.
    pub fn rollback_transaction(&mut self) -> Option<String> {
        let tx = self.active_tx.take()?;
        if tx.modified {
            self.doc = tx.snapshot;
            self.rebuild_no_autosave();
        }
        Some(tx.label)
    }

    /// Marks the active transaction as modified without forcing a full 3D rebuild (e.g. metadata rename).
    #[cfg(test)]
    pub fn mark_tx_modified_metadata(&mut self) {
        if let Some(ref mut tx) = self.active_tx {
            tx.modified = true;
        }
        self.dirty = true;
    }

    /// Pushes a pre-captured `PartDocument` snapshot as ONE atomic Undo step with a label.
    pub fn push_undo_snapshot_labeled(&mut self, snapshot: PartDocument, label: impl Into<String>) {
        if self.active_tx.is_some() {
            self.commit_transaction();
        }
        self.record_undo_entry(snapshot, label.into());
        self.dirty = true;
    }

    /// Pushes a pre-captured `PartDocument` snapshot as ONE atomic Undo step (used when a UI widget
    /// mutates `self.doc` directly before returning `changed = true`).
    pub fn push_undo_snapshot(&mut self, snapshot: PartDocument) {
        self.push_undo_snapshot_labeled(snapshot, "Parameter / Aenderung");
    }

    /// Pushes one labeled atomic Undo checkpoint (committing any open transaction first) and marks dirty.
    pub fn push_undo_labeled(&mut self, label: impl Into<String>) {
        if self.active_tx.is_some() {
            self.commit_transaction();
        }
        let snap = self.doc.clone();
        self.record_undo_entry(snap, label.into());
        self.dirty = true;
    }

    /// Pushes one atomic Undo checkpoint (committing any open transaction first) and marks dirty.
    pub fn push_undo_atomic(&mut self) {
        self.push_undo_labeled("Modell-Aenderung");
    }

    /// Atomically commits a pre-validated, pre-rebuilt staged document + incremental cache as ONE
    /// Undo step. Callers stage and verify `new_doc` + `out` BEFORE invoking this method so any
    /// failed feature commit leaves `doc`, `undo`, `redo_labels`, `active_tx`, `rebuild_cache`,
    /// `dirty`, and `mesh` 100% untouched.
    pub fn commit_staged_document_with_undo(
        &mut self,
        new_doc: PartDocument,
        mut out: hainbuch_core::eval::RebuildOutput,
        new_cache: RebuildCache,
        label: impl Into<String>,
    ) {
        if let Some(tx) = self.active_tx.take() {
            if tx.modified {
                self.record_undo_entry(tx.snapshot, tx.label);
            }
        }
        let pre_snapshot = self.doc.clone();
        self.record_undo_entry(pre_snapshot, label.into());
        self.dirty = true;
        self.doc = new_doc;
        let audit = self.doc.reconcile_linked_cad_sources(Some(&out));
        if !audit.effective_material_verified {
            out.mass_grams = 0.0;
        }
        self.linked_source_audit = audit.has_linked_sources.then_some(audit);
        self.rebuild_cache = new_cache;
        self.apply_rebuild_output(out);
        self.mark_autosave_dirty();
    }

    /// Refreshes `RepairProvenance.doc_hash` on cached diagnostics after a non-rebuilding visual
    /// UI edit (plane visibility, saved views, material change) ONLY when the feature's parameter
    /// value and persistent TNP bindings still match verbatim.
    pub fn refresh_provenance_hashes_after_visual_edit(&mut self) {
        if !self.diagnostics.iter().any(|d| {
            d.failure_report
                .as_ref()
                .is_some_and(|r| r.provenance.is_some() && r.fit.is_some())
        }) {
            return;
        }
        let live_hash = hainbuch_core::evidence::ContentHash::from_json(&self.doc);
        for diag in &mut self.diagnostics {
            if let Some(ref mut rep) = diag.failure_report {
                if let (Some(fit), Some(prev_prov)) = (rep.fit, rep.provenance.as_ref()) {
                    if let Some(fresh) =
                        self.doc
                            .build_repair_provenance(diag.feature_id, fit.measure, &live_hash)
                    {
                        if fresh.parameter_name == prev_prov.parameter_name
                            && (fresh.original_value - prev_prov.original_value).abs() <= 1e-9
                            && fresh.tnp_ref_keys == prev_prov.tnp_ref_keys
                        {
                            rep.provenance = Some(fresh);
                        }
                    }
                }
            }
        }
    }

    /// Executes a validated [`hainbuch_core::command_engine::DomainCommand`] through the unified
    /// Command Engine (shared identically with Web, CLI, and MCP), pushing an Undo snapshot and
    /// applying the incremental rebuild ONLY when committed and state actually changed.
    pub fn apply_domain_command(
        &mut self,
        cmd: &hainbuch_core::command_engine::DomainCommand,
        opts: &hainbuch_core::command_engine::CommandExecutionOptions,
    ) -> Result<
        hainbuch_core::command_engine::CommandReceipt,
        hainbuch_core::command_engine::CommandError,
    > {
        // Hold any open interactive transaction across execution so a rejected/rolled-back
        // command NEVER prematurely commits the user's unfinished transaction!
        let saved_tx = if !opts.dry_run {
            self.active_tx.take()
        } else {
            None
        };
        let pre_snapshot = self.doc.clone();
        let exec_res = hainbuch_core::command_engine::execute_domain_command_with_cache(
            &mut self.doc,
            &mut self.rebuild_cache,
            cmd,
            opts,
        );
        let (receipt, out) = match exec_res {
            Ok(pair) => pair,
            Err(err) => {
                if saved_tx.is_some() {
                    self.active_tx = saved_tx;
                }
                return Err(err);
            }
        };
        if receipt.committed && receipt.before_doc_hash != receipt.after_doc_hash {
            if let Some(tx) = saved_tx {
                if tx.modified {
                    self.record_undo_entry(tx.snapshot, tx.label);
                }
            }
            self.push_undo_snapshot_labeled(pre_snapshot, receipt.command_summary.clone());
            self.apply_rebuild_output(out);
            self.mark_autosave_dirty();
        } else if saved_tx.is_some() {
            self.active_tx = saved_tx;
        }
        Ok(receipt)
    }

    /// Deletes a feature with DAG validation through the unified Command Engine, pushing an Undo
    /// snapshot ONLY when deletion succeeds.
    pub fn delete_feature_checked_with_undo(&mut self, feat_id: FeatureId) -> Result<(), String> {
        let opts = hainbuch_core::command_engine::CommandExecutionOptions {
            dry_run: false,
            auto_rollback_on_error: true,
            deflection_mm: self.mesh_quality_preset.deflection_mm(),
        };
        self.apply_domain_command(
            &hainbuch_core::command_engine::DomainCommand::DeleteFeature {
                feature_id: feat_id,
            },
            &opts,
        )
        .map(|_| ())
        .map_err(|e| e.to_string())
    }

    /// Deletes one or more features (in reverse FeatureManager order so selected children are deleted
    /// before their selected parents) atomically through the unified Command Engine (`Batch`),
    /// guaranteeing all-or-nothing rollback on any DAG violation or rebuild error with ONE Undo step.
    pub fn delete_features_checked_with_undo(
        &mut self,
        feat_ids: &[FeatureId],
    ) -> Result<(Vec<FeatureId>, Vec<String>), String> {
        let mut ordered: Vec<(usize, FeatureId)> = feat_ids
            .iter()
            .filter_map(|&fid| {
                self.doc
                    .features
                    .iter()
                    .position(|f| f.id == fid)
                    .map(|idx| (idx, fid))
            })
            .collect();
        ordered.sort_by_key(|a| std::cmp::Reverse(a.0));
        ordered.dedup_by_key(|(_, fid)| *fid);
        if ordered.is_empty() {
            return Err("Kein gueltiges Feature ausgewaehlt".into());
        }

        let ids: Vec<FeatureId> = ordered.into_iter().map(|(_, fid)| fid).collect();
        let cmd = if ids.len() == 1 {
            hainbuch_core::command_engine::DomainCommand::DeleteFeature { feature_id: ids[0] }
        } else {
            hainbuch_core::command_engine::DomainCommand::Batch {
                commands: ids
                    .iter()
                    .map(
                        |&fid| hainbuch_core::command_engine::DomainCommand::DeleteFeature {
                            feature_id: fid,
                        },
                    )
                    .collect(),
            }
        };
        let opts = hainbuch_core::command_engine::CommandExecutionOptions {
            dry_run: false,
            auto_rollback_on_error: true,
            deflection_mm: self.mesh_quality_preset.deflection_mm(),
        };
        self.apply_domain_command(&cmd, &opts)
            .map_err(|e| e.to_string())?;
        Ok((ids, Vec::new()))
    }

    /// Toggles feature suppression with DAG & rebuild validation through the unified Command Engine,
    /// pushing an Undo snapshot ONLY when it commits cleanly and actually modifies state.
    ///
    /// When re-enabling (`suppressed == false`) a parent feature that previously cascade-suppressed
    /// dependent child features, restores those exact children atomically in ONE Undo step so
    /// re-enable and Undo/Redo preserve the complete feature-tree state and exact mass.
    pub fn set_feature_suppressed_checked_with_undo(
        &mut self,
        feat_id: FeatureId,
        suppressed: bool,
    ) -> Result<Vec<FeatureId>, String> {
        let pre_suppressed: HashMap<FeatureId, bool> = self
            .doc
            .features
            .iter()
            .map(|f| (f.id, f.suppressed))
            .collect();

        if !suppressed {
            let recorded_children = self
                .suppression_cascades
                .get(&feat_id)
                .cloned()
                .unwrap_or_default();
            if !recorded_children.is_empty() {
                let mut candidate = self.doc.clone();
                if candidate
                    .set_feature_suppressed_checked(feat_id, false)
                    .is_ok()
                {
                    let mut restored: Vec<FeatureId> = Vec::new();
                    // Re-enable recorded cascade children in FeatureManager tree order
                    let ordered_children: Vec<FeatureId> = candidate
                        .features
                        .iter()
                        .filter(|f| f.suppressed && recorded_children.contains(&f.id))
                        .map(|f| f.id)
                        .collect();
                    for cid in &ordered_children {
                        if let Some(f) = candidate.feature_mut(*cid) {
                            f.suppressed = false;
                            restored.push(*cid);
                        }
                    }

                    let deflection = self.mesh_quality_preset.deflection_mm();
                    let mut new_cache = RebuildCache::default();
                    let mut out = candidate.rebuild_incremental(&mut new_cache, deflection);

                    // If any restored child still fails (e.g. another parent remains suppressed),
                    // re-suppress only those failing children and re-verify cleanly.
                    if out
                        .diagnostics
                        .iter()
                        .any(|d| d.severity == hainbuch_core::eval::Severity::Error)
                    {
                        let mut re_suppressed_any = false;
                        for diag in &out.diagnostics {
                            if diag.severity == hainbuch_core::eval::Severity::Error
                                && restored.contains(&diag.feature_id)
                            {
                                if let Some(f) = candidate.feature_mut(diag.feature_id) {
                                    f.suppressed = true;
                                    re_suppressed_any = true;
                                }
                            }
                        }
                        if re_suppressed_any {
                            restored.retain(|cid| {
                                candidate.feature(*cid).is_some_and(|f| !f.suppressed)
                            });
                            new_cache = RebuildCache::default();
                            out = candidate.rebuild_incremental(&mut new_cache, deflection);
                        }
                    }

                    let still_has_err = out
                        .diagnostics
                        .iter()
                        .any(|d| d.severity == hainbuch_core::eval::Severity::Error);
                    if !still_has_err {
                        let label = if restored.is_empty() {
                            format!("Feature #{feat_id} aktivieren")
                        } else {
                            format!(
                                "Feature #{feat_id} (+ {} abhängige Features) aktivieren",
                                restored.len()
                            )
                        };
                        self.commit_staged_document_with_undo(candidate, out, new_cache, label);
                        let remaining: Vec<FeatureId> = recorded_children
                            .into_iter()
                            .filter(|cid| !restored.contains(cid))
                            .collect();
                        if remaining.is_empty() {
                            self.suppression_cascades.remove(&feat_id);
                        } else {
                            self.suppression_cascades.insert(feat_id, remaining);
                        }
                        return Ok(restored);
                    }
                }
            }
        }

        let opts = hainbuch_core::command_engine::CommandExecutionOptions {
            dry_run: false,
            auto_rollback_on_error: true,
            deflection_mm: self.mesh_quality_preset.deflection_mm(),
        };
        self.apply_domain_command(
            &hainbuch_core::command_engine::DomainCommand::SetFeatureSuppressed {
                feature_id: feat_id,
                suppressed,
            },
            &opts,
        )
        .map_err(|e| e.to_string())?;
        let cascaded: Vec<FeatureId> = if suppressed {
            self.doc
                .features
                .iter()
                .filter(|f| {
                    f.id != feat_id
                        && f.suppressed
                        && !pre_suppressed.get(&f.id).copied().unwrap_or(false)
                })
                .map(|f| f.id)
                .collect()
        } else {
            self.suppression_cascades.remove(&feat_id);
            Vec::new()
        };
        if suppressed && !cascaded.is_empty() {
            self.suppression_cascades.insert(feat_id, cascaded.clone());
        }
        Ok(cascaded)
    }

    /// Activates a named configuration through off-live B-Rep / TNP / Sketch staging BEFORE any
    /// live state or Undo history is mutated.
    ///
    /// - On `Err(msg)`: `doc`, `solid`, `mesh`, `tnp_registry`, `undo`, `redo_labels`, `dirty`,
    ///   and `active_tx` remain 100% untouched (`0` Undo pushed).
    /// - On `Ok(outcome)` with `!outcome.changed`: exact no-op (`0` Undo pushed, live state
    ///   untouched).
    /// - On `Ok(outcome)` with `outcome.changed`: installs the already-computed `staged.build`
    ///   directly (no redundant second OCCT rebuild) and pushes **exactly 1** Undo snapshot.
    pub fn activate_configuration_staged_with_undo(
        &mut self,
        cname: &str,
    ) -> Result<ConfigurationSwitchOutcome, String> {
        let deflection = self.mesh_quality_preset.deflection_mm();
        let staged = hainbuch_core::design_table::stage_configuration_activation_off_live(
            &self.doc, cname, deflection,
        )?;
        if !staged.changed {
            return Ok(ConfigurationSwitchOutcome {
                config_name: staged.config_name,
                changed: false,
                geometry_changed: false,
                elapsed_ms: staged.elapsed_ms,
            });
        }

        if let Some(tx) = self.active_tx.take() {
            if tx.modified {
                self.record_undo_entry(tx.snapshot, tx.label);
            }
        }
        let pre_snapshot = self.doc.clone();
        let config_name = staged.config_name;
        let geometry_changed = staged.geometry_changed;
        let elapsed_ms = staged.elapsed_ms;
        self.record_undo_entry(pre_snapshot, format!("Konfiguration: {config_name}"));
        self.dirty = true;
        self.doc = staged.staged_doc;
        self.rebuild_cache = RebuildCache::default();
        self.apply_rebuild_output(staged.build);
        self.mark_autosave_dirty();

        Ok(ConfigurationSwitchOutcome {
            config_name,
            changed: true,
            geometry_changed,
            elapsed_ms,
        })
    }

    /// Activates a named configuration via off-live staged B-Rep / TNP / Sketch validation,
    /// pushing an Undo snapshot ONLY when activation succeeds AND actually changes document state.
    #[cfg(test)]
    pub fn activate_configuration_with_undo(&mut self, cname: &str) -> bool {
        matches!(
            self.activate_configuration_staged_with_undo(cname),
            Ok(outcome) if outcome.changed
        )
    }

    /// Saves the current part state as a new configuration with guaranteed collision-free naming
    /// (fixing `len() + 1` collisions) and fail-closed validation of custom names.
    ///
    /// Pushes **exactly 1** Undo snapshot on creation and **0** Undo snapshots on error.
    pub fn save_new_configuration_with_undo(
        &mut self,
        custom_name: Option<&str>,
    ) -> Result<String, String> {
        let name = match custom_name {
            Some(raw) => {
                if raw.chars().any(char::is_control) {
                    return Err(
                        "Konfigurationsname enthaelt unzulaessige Steuerzeichen.".to_string()
                    );
                }
                let trimmed = raw.trim();
                if trimmed.is_empty() {
                    return Err("Konfigurationsname darf nicht leer sein.".to_string());
                }
                if trimmed.len() > 256 {
                    return Err(
                        "Konfigurationsname ueberschreitet das Limit von 256 Bytes.".to_string()
                    );
                }
                if let Some(existing) = self
                    .doc
                    .configurations
                    .iter()
                    .find(|c| c.name.trim().eq_ignore_ascii_case(trimmed))
                {
                    return Err(format!(
                        "Konfiguration '{trimmed}' existiert bereits (Kollision mit '{}').",
                        existing.name
                    ));
                }
                trimmed.to_string()
            }
            None => hainbuch_core::design_table::next_unique_configuration_name(
                &self.doc.configurations,
                "Konfig",
            ),
        };

        if let Some(tx) = self.active_tx.take() {
            if tx.modified {
                self.record_undo_entry(tx.snapshot, tx.label);
            }
        }
        let pre_snapshot = self.doc.clone();
        self.doc.save_configuration(name.clone());
        self.record_undo_entry(pre_snapshot, format!("Konfiguration speichern: {name}"));
        self.dirty = true;
        self.mark_autosave_dirty();
        Ok(name)
    }

    /// Duplicates an existing configuration under a guaranteed collision-free name, pushing
    /// **exactly 1** Undo snapshot on success and **0** on error.
    pub fn duplicate_configuration_with_undo(&mut self, src_name: &str) -> Result<String, String> {
        let Some(src_cfg) = self
            .doc
            .configurations
            .iter()
            .find(|c| c.name == src_name)
            .cloned()
        else {
            return Err(format!("Konfiguration '{src_name}' nicht gefunden."));
        };

        let copy_name =
            crate::ui::manager_tabs::next_duplicate_config_name(src_name, &self.doc.configurations);

        if let Some(tx) = self.active_tx.take() {
            if tx.modified {
                self.record_undo_entry(tx.snapshot, tx.label);
            }
        }
        let pre_snapshot = self.doc.clone();
        let mut cloned = src_cfg;
        cloned.name = copy_name.clone();
        self.doc.configurations.push(cloned);
        self.record_undo_entry(
            pre_snapshot,
            format!("Konfiguration duplizieren: {copy_name}"),
        );
        self.dirty = true;
        self.mark_autosave_dirty();
        Ok(copy_name)
    }

    /// Atomically applies a pre-validated [`hainbuch_core::design_table::StagedDesignTableBatch`]
    /// through [`hainbuch_core::design_table::apply_staged_design_table_batch`].
    ///
    /// - Pushes **0** Undo snapshots on error or no-op (`!doc_changed`).
    /// - Pushes **exactly 1** Undo snapshot on a valid state-changing commit.
    /// - Installs `rebuilt_if_active_changed` directly without running a redundant second OCCT
    ///   rebuild; preserves live solid/mesh/cache untouched when only inactive configurations
    ///   changed.
    pub fn apply_staged_design_table_with_undo(
        &mut self,
        batch: &hainbuch_core::design_table::StagedDesignTableBatch,
        confirm_replace: bool,
    ) -> Result<DesignTableCommitOutcome, String> {
        let (new_doc, rebuilt_if_active_changed, doc_changed) =
            hainbuch_core::design_table::apply_staged_design_table_batch(
                &self.doc,
                self.solid.as_ref(),
                batch,
                confirm_replace,
            )?;

        if !doc_changed {
            return Ok(DesignTableCommitOutcome {
                configs_imported: 0,
                parameters_mapped: 0,
                active_geometry_changed: false,
                changed: false,
            });
        }

        if let Some(tx) = self.active_tx.take() {
            if tx.modified {
                self.record_undo_entry(tx.snapshot, tx.label);
            }
        }
        let pre_snapshot = self.doc.clone();
        let configs_imported = batch.staged_configs.len();
        let parameters_mapped = batch.parameters_mapped;
        self.record_undo_entry(
            pre_snapshot,
            format!("Design-Tabelle uebernehmen ({configs_imported} Konfig.)"),
        );
        self.dirty = true;
        self.doc = new_doc;
        let active_geometry_changed = if let Some(out) = rebuilt_if_active_changed {
            self.rebuild_cache = RebuildCache::default();
            self.apply_rebuild_output(out);
            true
        } else {
            false
        };
        self.mark_autosave_dirty();

        Ok(DesignTableCommitOutcome {
            configs_imported,
            parameters_mapped,
            active_geometry_changed,
            changed: true,
        })
    }

    /// Deletes a named configuration, pushing an Undo snapshot ONLY when a configuration was removed.
    pub fn delete_configuration_with_undo(&mut self, cname: &str) -> bool {
        if !self.doc.configurations.iter().any(|c| c.name == cname) {
            return false;
        }
        if let Some(tx) = self.active_tx.take() {
            if tx.modified {
                self.record_undo_entry(tx.snapshot, tx.label);
            }
        }
        let pre_snapshot = self.doc.clone();
        if !self.doc.delete_configuration(cname) {
            return false;
        }
        self.record_undo_entry(pre_snapshot, format!("Konfiguration loeschen: {cname}"));
        self.dirty = true;
        self.mark_autosave_dirty();
        true
    }

    pub fn undo_step(&mut self) -> bool {
        if self.has_modified_transaction() {
            self.rollback_transaction();
            return true;
        }
        // Drop any idle unmodified PropertyManager transaction so Ctrl+Z pops real undo history
        self.active_tx = None;
        if let Some(prev) = self.undo.undo(self.doc.clone()) {
            let lbl = self
                .undo_labels
                .pop()
                .unwrap_or_else(|| "Aenderung".to_string());
            self.redo_labels.push(lbl);
            self.redo_cascades.push(self.suppression_cascades.clone());
            self.suppression_cascades = self.undo_cascades.pop().unwrap_or_default();
            self.doc = prev;
            self.dirty = true;
            self.rebuild();
            true
        } else {
            false
        }
    }

    /// Jumps back `count` undo steps in one action (used by Visual Undo History dropdown).
    pub fn undo_steps(&mut self, count: usize) -> usize {
        if count == 0 {
            return 0;
        }
        let mut undone = 0usize;
        let mut popped_committed = 0usize;
        if self.has_modified_transaction() {
            self.rollback_transaction();
            undone += 1;
        } else {
            self.active_tx = None;
        }
        while undone < count {
            if let Some(prev) = self.undo.undo(self.doc.clone()) {
                let lbl = self
                    .undo_labels
                    .pop()
                    .unwrap_or_else(|| "Aenderung".to_string());
                self.redo_labels.push(lbl);
                self.redo_cascades.push(self.suppression_cascades.clone());
                self.suppression_cascades = self.undo_cascades.pop().unwrap_or_default();
                self.doc = prev;
                self.dirty = true;
                undone += 1;
                popped_committed += 1;
            } else {
                break;
            }
        }
        if popped_committed > 0 {
            self.rebuild();
        }
        undone
    }

    pub fn redo_step(&mut self) -> bool {
        if self.active_tx.is_some() {
            self.commit_transaction();
        }
        if let Some(next) = self.undo.redo(self.doc.clone()) {
            let lbl = self
                .redo_labels
                .pop()
                .unwrap_or_else(|| "Aenderung".to_string());
            self.undo_labels.push(lbl);
            self.undo_cascades.push(self.suppression_cascades.clone());
            self.suppression_cascades = self.redo_cascades.pop().unwrap_or_default();
            self.doc = next;
            self.dirty = true;
            self.rebuild();
            true
        } else {
            false
        }
    }

    pub fn rebuild(&mut self) {
        self.rebuild_no_autosave();
        self.mark_autosave_dirty();
    }

    /// Marks the document for debounced autosave (flushed cleanly after quiet interval via
    /// [`Self::tick_autosave`] instead of blocking every interactive rebuild).
    pub fn mark_autosave_dirty(&mut self) {
        self.autosave_dirty_since = Some(std::time::Instant::now());
        if !matches!(self.autosave_status, AutosaveStatus::Failed(_)) {
            self.autosave_status = AutosaveStatus::Pending;
        }
    }

    /// Flushes debounced autosave (Part + optional Assembly + Drawing session) once >= 1.5s have
    /// elapsed since the last edit.
    pub fn tick_autosave_session(
        &mut self,
        assembly: Option<&hainbuch_core::assembly::AssemblyDocument>,
        drawing: Option<&hainbuch_core::drawing::DrawingDocument>,
    ) {
        if let Some(since) = self.autosave_dirty_since {
            if since.elapsed() >= std::time::Duration::from_millis(1500) {
                let dir = autosave::autosave_dir();
                let _ = self.flush_autosave_session_in(&dir, std::process::id(), assembly, drawing);
            }
        }
    }

    /// Durably flushes the unified Part + Assembly + Drawing autosave session into `dir` under
    /// `pid`, setting `AutosaveStatus::Saved` **ONLY** when a non-empty,
    /// `is_meaningful_recovery_snapshot()`-verified file was actually written to disk.
    /// Empty documents/sessions keep `AutosaveStatus::Idle` (NEVER showing false `"Autosave OK"`).
    pub fn flush_autosave_session_in(
        &mut self,
        dir: &std::path::Path,
        pid: u32,
        assembly: Option<&hainbuch_core::assembly::AssemblyDocument>,
        drawing: Option<&hainbuch_core::drawing::DrawingDocument>,
    ) -> Result<autosave::SaveAutosaveOutcome, String> {
        let part_path = dir.join(format!("autosave_{pid}.hcpart"));
        let sess_path = dir.join(format!("autosave_{pid}.hcsess"));
        let part_outcome = match autosave::save_autosave_to_checked(&self.doc, &part_path) {
            Ok(outcome) => outcome,
            Err(err) => {
                self.autosave_dirty_since = None;
                self.autosave_status = AutosaveStatus::Failed(err.clone());
                return Err(err);
            }
        };
        let sess = autosave::AutosaveSession {
            part: self.doc.clone(),
            assembly: assembly.cloned(),
            drawing: drawing.cloned(),
        };
        let sess_outcome = match autosave::save_autosave_session_to_checked(&sess, &sess_path) {
            Ok(outcome) => outcome,
            Err(err) => {
                self.autosave_dirty_since = None;
                self.autosave_status = AutosaveStatus::Failed(err.clone());
                return Err(err);
            }
        };

        self.autosave_dirty_since = None;
        let written = matches!(part_outcome, autosave::SaveAutosaveOutcome::Written)
            || matches!(sess_outcome, autosave::SaveAutosaveOutcome::Written);
        if written {
            self.autosave_count += 1;
            self.autosave_status = AutosaveStatus::Saved {
                saved_count: self.autosave_count,
            };
            Ok(autosave::SaveAutosaveOutcome::Written)
        } else {
            self.autosave_status = AutosaveStatus::Idle;
            Ok(autosave::SaveAutosaveOutcome::SkippedEmpty)
        }
    }

    /// Durable autosave to an explicit target path (records `Saved` ONLY when a verified snapshot
    /// was written, `Idle` when skipped because document is empty, or `Failed` visibly on error).
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn flush_autosave_to(&mut self, path: &std::path::Path) -> Result<(), String> {
        match autosave::save_autosave_to_checked(&self.doc, path) {
            Ok(autosave::SaveAutosaveOutcome::Written) => {
                self.autosave_dirty_since = None;
                self.autosave_count += 1;
                self.autosave_status = AutosaveStatus::Saved {
                    saved_count: self.autosave_count,
                };
                Ok(())
            }
            Ok(autosave::SaveAutosaveOutcome::SkippedEmpty) => {
                self.autosave_dirty_since = None;
                self.autosave_status = AutosaveStatus::Idle;
                Ok(())
            }
            Err(err) => {
                self.autosave_dirty_since = None;
                self.autosave_status = AutosaveStatus::Failed(err.clone());
                Err(err)
            }
        }
    }

    fn apply_rebuild_output(&mut self, out: hainbuch_core::eval::RebuildOutput) {
        self.solid = out.solid;
        self.mesh = Arc::new(out.mesh);
        self.mesh_revision = self.mesh_revision.wrapping_add(1);
        self.mass_props = out.mass_props;
        self.mass_grams = out.mass_grams;
        self.inertia_tensor = self.solid.as_ref().map(|s| s.inertia_tensor());
        let brep_vol = (self.mass_props.volume_mm3.is_finite() && self.mass_props.volume_mm3 > 0.0)
            .then_some(self.mass_props.volume_mm3);
        self.mesh_quality = if self.solid.is_some() && !self.mesh.indices.is_empty() {
            Some(self.mesh.audit_mesh_quality(brep_vol))
        } else {
            None
        };
        self.diagnostics = out.diagnostics;
        self.resolved_planes = out.resolved_planes;
        self.resolved_parameters = out.resolved_parameters;
        self.detected_threads = out.detected_threads;
        self.detected_knurls = out.detected_knurls;
        self.feature_timings = out.feature_timings;
        self.geometry_audit = out.geometry_audit;
        self.last_heal_report = out.last_heal_report;
        self.dag = out.dag;
        self.tnp_registry = out.tnp_registry;
        self.geometry_stale = out.geometry_stale;
        self.blocked_feature_ids = out.blocked_feature_ids;
        self.rebuild_ms = out.elapsed_ms;
    }

    /// Captures the live immutable pre-solve cryptographic FEM model binding for the current
    /// active document, B-Rep solid, mesh, mass properties, and TNP registry.
    pub fn capture_fem_binding(&self) -> Option<hainbuch_core::fem::FemModelBindingContext> {
        let solid = self.solid.as_ref()?;
        hainbuch_core::fem::capture_fem_model_binding_from_parts(
            &self.doc,
            self.geometry_stale,
            &self.blocked_feature_ids,
            solid,
            &self.mesh,
            &self.mass_props,
            &self.tnp_registry,
        )
        .ok()
    }

    /// Captures an immutable coupled [`hainbuch_core::fem::FemSolveSnapshot`] owning a verified
    /// deep copy of the active `BrepSolid`, `RenderMesh`, `MassProperties`, `TnpRegistry`, and
    /// pre-solve binding context for safe execution on the background FEM worker.
    pub fn capture_fem_snapshot(&self) -> Option<hainbuch_core::fem::FemSolveSnapshot> {
        let solid = self.solid.as_ref()?;
        hainbuch_core::fem::FemSolveSnapshot::capture_from_parts(
            &self.doc,
            self.geometry_stale,
            &self.blocked_feature_ids,
            solid,
            Arc::clone(&self.mesh),
            self.mass_props,
            self.tnp_registry.clone(),
        )
        .ok()
    }

    pub fn rebuild_no_autosave(&mut self) {
        let deflection = self.mesh_quality_preset.deflection_mm();
        let (out, audit) = self
            .doc
            .rebuild_incremental_and_reconcile(&mut self.rebuild_cache, deflection);
        self.linked_source_audit = audit.has_linked_sources.then_some(audit);
        self.apply_rebuild_output(out);
    }

    /// Returns `true` iff any linked external CAD source in this document drifted, went missing,
    /// had a changed/tampered sidecar, changed geometry, or is an unbound legacy neutral import.
    /// Pure cached read (0 disk I/O, 0 OCCT locks — safe on every idle egui frame!).
    pub fn is_linked_source_drifted(&self) -> bool {
        self.linked_source_audit
            .as_ref()
            .is_some_and(|a| a.drift_detected)
            || self
                .doc
                .material_provenance
                .as_ref()
                .is_some_and(|p| p.source_drift_detected)
            || self.doc.is_legacy_unbound_neutral_import()
    }

    /// Returns structured drift details for Desktop RED banners across StatusBar, FeatureManager,
    /// Metrology, FEM, Optimize, Drawing, and Mass Properties modals (0 disk I/O, 0 OCCT locks).
    pub fn linked_source_drift_info(&self) -> Option<LinkedSourceDriftBannerInfo> {
        if !self.is_linked_source_drifted() {
            return None;
        }
        let prov = self.doc.material_provenance.as_ref();
        let audit = self.linked_source_audit.as_ref();
        let first_entry = audit.and_then(|a| a.entries.first());
        let reason = audit
            .and_then(|a| a.drift_reason.clone())
            .or_else(|| prov.and_then(|p| p.source_drift_reason.clone()))
            .unwrap_or_else(|| {
                if self.doc.is_legacy_unbound_neutral_import() {
                    "Legacy neutral CAD import without verified material/source SHA-256 binding; explicit user confirmation required."
                        .to_string()
                } else {
                    "Verknuepfte externe CAD-Quelle hat sich auf der Festplatte geaendert; explizite Benutzerbestaetigung erforderlich."
                        .to_string()
                }
            });
        let recorded_source_sha256 = first_entry
            .and_then(|e| e.recorded_source_sha256.clone())
            .or_else(|| prov.and_then(|p| p.linked_source_sha256.clone()));
        let live_source_sha256 = audit
            .and_then(|a| a.detected_live_source_sha256.clone())
            .or_else(|| prov.and_then(|p| p.detected_live_source_sha256.clone()));
        let detected_live_material = audit
            .and_then(|a| a.detected_live_material)
            .or_else(|| prov.and_then(|p| p.detected_live_material));
        Some(LinkedSourceDriftBannerInfo {
            reason,
            recorded_source_sha256,
            live_source_sha256,
            detected_live_material,
        })
    }

    /// Reconciles live external linked CAD sources against disk + live B-Rep rebuild.
    /// Used on explicit save, verify, and analysis entry points (NEVER on idle frames).
    pub fn reconcile_linked_sources_live(
        &mut self,
    ) -> Option<hainbuch_core::LinkedCadSourceAuditReport> {
        if !self.doc.has_external_linked_cad_sources() {
            self.linked_source_audit = None;
            return None;
        }
        let deflection = self.mesh_quality_preset.deflection_mm();
        let (out, audit) = self
            .doc
            .rebuild_incremental_and_reconcile(&mut self.rebuild_cache, deflection);
        self.linked_source_audit = Some(audit.clone());
        self.apply_rebuild_output(out);
        Some(audit)
    }

    /// Fast on-disk byte-check before analysis/verify: runs a full rebuild + reconcile ONLY when
    /// live disk bytes/sidecar drifted or no cached audit exists yet.
    pub fn reconcile_linked_sources_if_changed_on_disk(
        &mut self,
    ) -> Option<hainbuch_core::LinkedCadSourceAuditReport> {
        if !self.doc.has_external_linked_cad_sources() {
            self.linked_source_audit = None;
            return None;
        }
        let pre_audit = self.doc.audit_linked_cad_sources(None);
        if pre_audit.drift_detected || self.linked_source_audit.is_none() {
            self.reconcile_linked_sources_live()
        } else {
            self.linked_source_audit = Some(pre_audit.clone());
            Some(pre_audit)
        }
    }

    /// Explicitly confirms and refreshes drifted linked external CAD source(s) via
    /// [`PartDocument::confirm_linked_cad_source_refresh`], recomputing verified `mass_grams`
    /// and pushing **exactly 1** atomic Undo step on success (**0** Undo steps on failure).
    pub fn confirm_linked_source_refresh_with_undo(
        &mut self,
        explicit_material_override: Option<hainbuch_core::MaterialKind>,
    ) -> Result<hainbuch_core::LinkedCadSourceAuditReport, String> {
        let mut candidate = self.doc.clone();
        let deflection = self.mesh_quality_preset.deflection_mm();
        let mut out = candidate.rebuild_incremental(&mut self.rebuild_cache, deflection);
        match candidate.confirm_linked_cad_source_refresh(&out, explicit_material_override) {
            Ok(report) => {
                out.mass_grams = candidate
                    .verified_mass_kg(&out)
                    .map(|kg| kg * 1000.0)
                    .unwrap_or(0.0);
                if let Some(tx) = self.active_tx.take() {
                    if tx.modified {
                        self.record_undo_entry(tx.snapshot, tx.label);
                    }
                }
                let pre_snapshot = self.doc.clone();
                self.record_undo_entry(
                    pre_snapshot,
                    "Verknuepfte Quelle bestaetigen / aktualisieren".to_string(),
                );
                self.dirty = true;
                self.doc = candidate;
                self.linked_source_audit = report.has_linked_sources.then_some(report.clone());
                self.apply_rebuild_output(out);
                self.mark_autosave_dirty();
                Ok(report)
            }
            Err(err) => {
                // Keep live document honestly demoted/drifted with ZERO Undo stack pollution.
                let audit = self.doc.reconcile_linked_cad_sources(Some(&out));
                if !audit.effective_material_verified {
                    out.mass_grams = 0.0;
                }
                self.linked_source_audit = audit.has_linked_sources.then_some(audit);
                self.apply_rebuild_output(out);
                Err(err)
            }
        }
    }

    /// Rebuilds the active document once, applies authoritative neutral-CAD import provenance
    /// (`STEP` ISO 10303 semantic material, cryptographically verified `.pmi.json` sidecar,
    /// `UnassignedUnknown` fail-closed fallback, STL faceted-mesh provenance, IGES limits),
    /// and synchronizes `mass_grams` (`0.0` when `UnassignedUnknown` — NEVER fake Steel!).
    #[allow(dead_code)]
    pub fn rebuild_and_apply_cad_import_provenance(&mut self, path: &std::path::Path) {
        let deflection = self.mesh_quality_preset.deflection_mm();
        let mut out = self
            .doc
            .rebuild_incremental(&mut self.rebuild_cache, deflection);
        self.doc.apply_cad_import_provenance(path, &out);
        let audit = self.doc.audit_linked_cad_sources(Some(&out));
        self.linked_source_audit = audit.has_linked_sources.then_some(audit);
        out.mass_grams = self
            .doc
            .verified_mass_kg(&out)
            .map(|kg| kg * 1000.0)
            .unwrap_or(0.0);
        self.apply_rebuild_output(out);
        self.mark_autosave_dirty();
    }

    /// Replaces the active document with a freshly imported neutral CAD document, running a single
    /// rebuild + [`PartDocument::apply_cad_import_provenance`] pass.
    #[allow(dead_code)]
    pub fn replace_document_from_cad_import(
        &mut self,
        new_doc: PartDocument,
        path: &std::path::Path,
        push_undo: bool,
    ) {
        self.active_tx = None;
        if push_undo {
            let snap = self.doc.clone();
            self.record_undo_entry(snap, format!("CAD-Import: {}", new_doc.name));
        } else {
            self.undo = UndoHistory::default();
            self.undo_labels.clear();
            self.redo_labels.clear();
            self.suppression_cascades.clear();
            self.undo_cascades.clear();
            self.redo_cascades.clear();
        }
        self.doc = new_doc;
        self.current_file = None;
        self.current_project_file = None;
        self.dirty = false;
        self.rebuild_cache = RebuildCache::default();
        let deflection = self.mesh_quality_preset.deflection_mm();
        let mut out = self
            .doc
            .rebuild_incremental(&mut self.rebuild_cache, deflection);
        self.doc.apply_cad_import_provenance(path, &out);
        let audit = self.doc.audit_linked_cad_sources(Some(&out));
        self.linked_source_audit = audit.has_linked_sources.then_some(audit);
        out.mass_grams = self
            .doc
            .verified_mass_kg(&out)
            .map(|kg| kg * 1000.0)
            .unwrap_or(0.0);
        self.apply_rebuild_output(out);
    }

    /// Atomically installs a pre-validated, pre-built `(PartDocument, RebuildOutput)` pair
    /// without running a redundant second OCCT rebuild and without mutating controller state
    /// prior to validation.
    #[allow(dead_code, clippy::too_many_arguments)]
    pub fn install_validated_rebuild_output(
        &mut self,
        new_doc: PartDocument,
        mut out: hainbuch_core::eval::RebuildOutput,
        file: Option<PathBuf>,
        project_file: Option<PathBuf>,
        push_undo: bool,
        undo_label: &str,
        mark_dirty: bool,
    ) {
        if push_undo {
            if let Some(tx) = self.active_tx.take() {
                if tx.modified {
                    self.record_undo_entry(tx.snapshot, tx.label);
                }
            }
            let snap = self.doc.clone();
            self.record_undo_entry(snap, undo_label.to_string());
        } else {
            self.active_tx = None;
            self.undo = UndoHistory::default();
            self.undo_labels.clear();
            self.redo_labels.clear();
            self.suppression_cascades.clear();
            self.undo_cascades.clear();
            self.redo_cascades.clear();
        }
        self.doc = new_doc;
        self.current_file = file;
        self.current_project_file = project_file;
        self.dirty = mark_dirty;
        self.rebuild_cache = RebuildCache::default();
        if self.doc.has_external_linked_cad_sources() {
            let audit = self.doc.reconcile_linked_cad_sources(Some(&out));
            if !audit.effective_material_verified {
                out.mass_grams = 0.0;
            }
            self.linked_source_audit = audit.has_linked_sources.then_some(audit);
        } else {
            self.linked_source_audit = None;
        }
        self.apply_rebuild_output(out);
        if mark_dirty {
            self.mark_autosave_dirty();
        }
    }

    /// Fail-closed transactional CAD import replacement: validates and builds candidate geometry
    /// off-live BEFORE touching `doc`, `solid`, `mesh`, `undo`, `dirty`, or `active_tx`.
    /// On `Err`, controller state remains 100% untouched.
    #[allow(dead_code)]
    pub fn try_replace_document_from_cad_import(
        &mut self,
        new_doc: PartDocument,
        path: &std::path::Path,
        push_undo: bool,
    ) -> Result<(), String> {
        let Some(import_fid) = new_doc
            .features
            .iter()
            .rev()
            .find(|f| matches!(f.kind, FeatureKind::ImportedStep { .. }))
            .map(|f| f.id)
        else {
            return Err("Dokument enthält kein CAD-Import-Feature.".to_string());
        };
        let undo_label = format!("CAD-Import: {}", new_doc.name);
        let deflection = self.mesh_quality_preset.deflection_mm();
        let (validated_doc, validated_out) =
            crate::document::file_loader::validate_cad_import_document_sync(
                new_doc, import_fid, path, deflection, None,
            )
            .map_err(|err| format!("{}: {}", err.title_de, err.detail_de))?;

        self.install_validated_rebuild_output(
            validated_doc,
            validated_out,
            None,
            None,
            push_undo,
            &undo_label,
            false,
        );
        Ok(())
    }

    /// Synchronizes cached `mass_grams` from `doc.has_verified_material()` and active solid volume
    /// (`0.0` when `UnassignedUnknown` — NEVER fake default-Steel mass!).
    pub fn sync_mass_grams_from_doc(&mut self) {
        self.mass_grams = self.verified_mass_kg().map(|kg| kg * 1000.0).unwrap_or(0.0);
    }

    /// Authoritative solid mass in kilograms ONLY when `doc.has_verified_material()`, no linked
    /// source drift is present, and a valid positive-volume solid exists; `None` otherwise.
    pub fn verified_mass_kg(&self) -> Option<f64> {
        if !self.doc.has_verified_material()
            || self.is_linked_source_drifted()
            || self.solid.is_none()
        {
            return None;
        }
        let vol = self.mass_props.volume_mm3;
        if !vol.is_finite() || vol <= 0.0 {
            return None;
        }
        let kg = vol * self.doc.material.density_g_cm3() * 1e-6;
        kg.is_finite().then_some(kg)
    }

    /// Explicitly assigns a material as an authoritative manual user choice with atomic Undo/Redo,
    /// transitioning `UnassignedUnknown` cleanly to `ExplicitUserAssigned`.
    /// When external linked CAD sources are present, binds via
    /// [`PartDocument::assign_material_explicit_with_build`] against the live rebuilt solid.
    pub fn assign_material_explicit_with_undo(
        &mut self,
        mat: hainbuch_core::MaterialKind,
        label: impl Into<String>,
    ) -> bool {
        if self.doc.has_verified_material()
            && !self.is_linked_source_drifted()
            && self.doc.material == mat
        {
            return false;
        }
        self.push_undo_labeled(label.into());
        if self.doc.has_external_linked_cad_sources() {
            let deflection = self.mesh_quality_preset.deflection_mm();
            let mut out = self
                .doc
                .rebuild_incremental(&mut self.rebuild_cache, deflection);
            self.doc.assign_material_explicit_with_build(mat, &out);
            let audit = self.doc.audit_linked_cad_sources(Some(&out));
            self.linked_source_audit = audit.has_linked_sources.then_some(audit);
            out.mass_grams = self
                .doc
                .verified_mass_kg(&out)
                .map(|kg| kg * 1000.0)
                .unwrap_or(0.0);
            self.apply_rebuild_output(out);
        } else {
            self.doc.assign_material_explicit(mat);
            self.linked_source_audit = None;
            self.sync_mass_grams_from_doc();
        }
        self.refresh_provenance_hashes_after_visual_edit();
        self.dirty = true;
        true
    }

    /// Switches live tessellation quality, re-tessellating the active B-Rep solid via
    /// OCCT `BRepTools::Clean` and refreshing the cached `MeshQualityReport`.
    pub fn set_mesh_quality_preset(&mut self, preset: MeshQualityPreset) -> bool {
        if self.mesh_quality_preset == preset {
            return false;
        }
        self.mesh_quality_preset = preset;
        if let Some(ref solid) = self.solid {
            let new_mesh = solid.tessellate(preset.deflection_mm(), 0.25);
            self.mesh = Arc::new(new_mesh);
            self.mesh_revision = self.mesh_revision.wrapping_add(1);
            let brep_vol = (self.mass_props.volume_mm3.is_finite()
                && self.mass_props.volume_mm3 > 0.0)
                .then_some(self.mass_props.volume_mm3);
            self.mesh_quality = if !self.mesh.indices.is_empty() {
                Some(self.mesh.audit_mesh_quality(brep_vol))
            } else {
                None
            };
        }
        true
    }

    /// Computes a model-scaled half-extent (in mm) for rendering and picking 3D reference planes.
    pub fn auto_plane_half_size(&self) -> f32 {
        let dx = (self.mass_props.bbox_max[0] - self.mass_props.bbox_min[0]).abs();
        let dy = (self.mass_props.bbox_max[1] - self.mass_props.bbox_min[1]).abs();
        let dz = (self.mass_props.bbox_max[2] - self.mass_props.bbox_min[2]).abs();
        let max_span = dx.max(dy).max(dz) as f32;
        if max_span > 1.0 {
            (max_span * 0.74).clamp(48.0, 420.0)
        } else {
            75.0
        }
    }

    pub fn last_sketch_id(&self) -> Option<FeatureId> {
        self.doc
            .features
            .iter()
            .rev()
            .find(|f| {
                matches!(
                    f.kind,
                    FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                )
            })
            .map(|f| f.id)
    }

    pub fn replace_document(
        &mut self,
        new_doc: PartDocument,
        file: Option<PathBuf>,
        project_file: Option<PathBuf>,
        push_undo: bool,
    ) {
        self.active_tx = None;
        if push_undo {
            let snap = self.doc.clone();
            self.record_undo_entry(snap, format!("Dokument: {}", new_doc.name));
        } else {
            self.undo = UndoHistory::default();
            self.undo_labels.clear();
            self.redo_labels.clear();
            self.suppression_cascades.clear();
            self.undo_cascades.clear();
            self.redo_cascades.clear();
        }
        self.doc = new_doc;
        self.current_file = file;
        self.current_project_file = project_file;
        self.dirty = false;
        self.rebuild_cache = RebuildCache::default();
        self.rebuild_no_autosave();
    }

    /// Replaces the document from an incoming MCP live-sync envelope without ever clobbering
    /// unsaved local edits or an active transaction:
    /// - If an interactive transaction was open and modified, saves its pre-edit snapshot onto Undo.
    /// - Always saves the current document onto Undo so a single Ctrl+Z restores local work.
    /// - Preserves `dirty = true` if unsaved local changes existed prior to the live-sync push.
    pub fn replace_document_live_sync(
        &mut self,
        new_doc: PartDocument,
        file: Option<PathBuf>,
        project_file: Option<PathBuf>,
    ) {
        let had_unsaved = self.dirty || self.active_tx.as_ref().is_some_and(|tx| tx.modified);
        if let Some(tx) = self.active_tx.take() {
            if tx.modified {
                self.record_undo_entry(tx.snapshot, tx.label);
            }
        }
        let snap = self.doc.clone();
        self.record_undo_entry(snap, format!("MCP Live-Sync: {}", new_doc.name));
        self.doc = new_doc;
        self.current_file = file;
        self.current_project_file = project_file;
        self.dirty = had_unsaved;
        self.rebuild_cache = RebuildCache::default();
        self.rebuild_no_autosave();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transaction_groups_many_drag_edits_into_single_undo_step_and_rollback_leaves_zero() {
        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let boss_id = ctrl
            .doc
            .features
            .iter()
            .find(|f| matches!(f.kind, FeatureKind::ExtrudeBoss { .. }))
            .unwrap()
            .id;
        let orig_depth = match ctrl.doc.feature(boss_id).unwrap().kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => depth_mm,
            _ => unreachable!(),
        };

        // 1. Start transaction, simulate 25 live DragValue changes, then CANCEL -> 0 undo entries!
        ctrl.begin_transaction("Austragen bearbeiten", Some(boss_id));
        for step in 1..=25 {
            if let FeatureKind::ExtrudeBoss { depth_mm, .. } =
                &mut ctrl.doc.feature_mut(boss_id).unwrap().kind
            {
                *depth_mm = orig_depth + step as f64;
            }
            ctrl.mark_tx_modified_and_rebuild();
        }
        ctrl.rollback_transaction();
        assert!(
            !ctrl.undo.can_undo(),
            "rollback must not pollute undo stack"
        );
        let after_cancel = match ctrl.doc.feature(boss_id).unwrap().kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => depth_mm,
            _ => unreachable!(),
        };
        assert!((after_cancel - orig_depth).abs() < 1e-9);

        // 2. Start transaction, simulate 20 DragValue changes, then COMMIT -> EXACTLY 1 undo entry!
        ctrl.begin_transaction("Austragen bearbeiten", Some(boss_id));
        for step in 1..=20 {
            if let FeatureKind::ExtrudeBoss { depth_mm, .. } =
                &mut ctrl.doc.feature_mut(boss_id).unwrap().kind
            {
                *depth_mm = orig_depth + step as f64;
            }
            ctrl.mark_tx_modified_and_rebuild();
        }
        ctrl.commit_transaction();
        assert!(ctrl.undo.can_undo());
        assert!(ctrl.dirty);

        // Single undo must jump ALL the way back to orig_depth!
        assert!(ctrl.undo_step());
        let after_undo = match ctrl.doc.feature(boss_id).unwrap().kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => depth_mm,
            _ => unreachable!(),
        };
        assert!((after_undo - orig_depth).abs() < 1e-9);
        assert!(
            !ctrl.undo.can_undo(),
            "20 drags inside 1 transaction must produce exactly 1 undo step"
        );
    }

    #[test]
    fn undo_snapshot_before_parameter_edit_restores_previous_value() {
        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        ctrl.doc.set_parameter("Test_D", "100", "mm", "Initial");
        ctrl.rebuild_no_autosave();
        assert_eq!(ctrl.resolved_parameters.get("Test_D").copied(), Some(100.0));

        // Capture pre-mutation snapshot BEFORE mutating doc (matches ui_parameters workflow)
        let pre_snap = ctrl.doc.clone();
        ctrl.doc.set_parameter("Test_D", "145", "mm", "Geaendert");
        ctrl.push_undo_snapshot(pre_snap);
        ctrl.rebuild_no_autosave();
        assert_eq!(ctrl.resolved_parameters.get("Test_D").copied(), Some(145.0));

        // Single undo must restore exact prior parameter value 100.0 (not 145.0!)
        assert!(ctrl.undo_step());
        assert_eq!(ctrl.resolved_parameters.get("Test_D").copied(), Some(100.0));
        // Redo must restore 145.0
        assert!(ctrl.redo_step());
        assert_eq!(ctrl.resolved_parameters.get("Test_D").copied(), Some(145.0));
    }

    #[test]
    fn live_sync_replace_preserves_unsaved_edits_and_open_transaction_on_undo_stack() {
        let mut ctrl = DocumentController::new(PartDocument::empty("LocalUnsaved"));
        ctrl.begin_transaction("LocalEdit", None);
        ctrl.doc.set_parameter("KeepMe", "42", "mm", "Local");
        ctrl.mark_tx_modified_metadata();
        assert!(ctrl.dirty);

        // Incoming MCP push must not silently lose local dirty flag or local doc
        let incoming = PartDocument::empty("FromMcp");
        ctrl.replace_document_live_sync(incoming, None, None);
        assert_eq!(ctrl.doc.name, "FromMcp");
        assert!(
            ctrl.dirty,
            "dirty flag must stay true when unsaved local edits existed before live-sync"
        );
        assert!(ctrl.undo.can_undo());

        // Single undo restores the local modified document; second undo restores pre-transaction snapshot
        assert!(ctrl.undo_step());
        assert_eq!(ctrl.doc.name, "LocalUnsaved");
        assert!(ctrl.doc.parameters.iter().any(|p| p.name == "KeepMe"));
        assert!(ctrl.undo_step());
        assert!(ctrl.doc.parameters.is_empty());
    }

    #[test]
    fn visual_undo_history_labels_multi_step_jump_and_profiler_audit_populate() {
        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        assert!(
            !ctrl.feature_timings.is_empty(),
            "rebuild must populate per-feature timings for Leistungsbewertung"
        );
        let audit = ctrl
            .geometry_audit
            .as_ref()
            .expect("rebuild must populate B-Rep geometry_audit");
        assert!(audit.is_valid);
        assert_eq!(audit.open_shell_count, 0);

        ctrl.push_undo_labeled("Parameter A = 10");
        ctrl.doc.set_parameter("A", "10", "mm", "Step 1");
        ctrl.push_undo_labeled("Parameter B = 20");
        ctrl.doc.set_parameter("B", "20", "mm", "Step 2");
        ctrl.push_undo_labeled("Parameter C = 30");
        ctrl.doc.set_parameter("C", "30", "mm", "Step 3");
        assert_eq!(ctrl.undo_labels.len(), 3);
        assert_eq!(ctrl.undo_labels[2], "Parameter C = 30");

        // Jump back 2 steps in one action -> restores state after Step 1 (only A present)
        let undone = ctrl.undo_steps(2);
        assert_eq!(undone, 2);
        assert_eq!(ctrl.undo_labels.len(), 1);
        assert_eq!(ctrl.redo_labels.len(), 2);
        assert!(ctrl.doc.parameters.iter().any(|p| p.name == "A"));
        assert!(!ctrl.doc.parameters.iter().any(|p| p.name == "B"));
        assert!(!ctrl.doc.parameters.iter().any(|p| p.name == "C"));

        // Redo restores Step 2 label & parameter B
        assert!(ctrl.redo_step());
        assert_eq!(ctrl.undo_labels.len(), 2);
        assert!(ctrl.doc.parameters.iter().any(|p| p.name == "B"));
    }

    #[test]
    fn no_phantom_undo_on_blocked_delete_or_failed_and_noop_config_switch() {
        let mut base_doc = PartDocument::sample_hainbuch_flange();
        base_doc.set_parameter("Test_Cfg_D", "100", "mm", "Config A");
        base_doc.save_configuration("Config_A");
        base_doc.set_parameter("Test_Cfg_D", "125", "mm", "Config B");
        base_doc.save_configuration("Config_B");
        assert!(base_doc.activate_configuration("Config_A"));

        let mut ctrl = DocumentController::new(base_doc);
        assert!(!ctrl.undo.can_undo());
        assert!(!ctrl.dirty);

        // 1. Blocked DAG delete (sketch referenced by ExtrudeBoss) must NOT push an undo snapshot
        let sketch_id = ctrl
            .doc
            .features
            .iter()
            .find(|f| matches!(f.kind, FeatureKind::Sketch { .. }))
            .expect("flange has sketch")
            .id;
        assert!(ctrl.delete_feature_checked_with_undo(sketch_id).is_err());
        assert!(
            !ctrl.undo.can_undo(),
            "blocked feature delete must not push phantom undo snapshot"
        );
        assert!(ctrl.undo_labels.is_empty());
        assert!(!ctrl.dirty);

        // 2. Deleting a non-existent feature must NOT push an undo snapshot
        assert!(ctrl.delete_feature_checked_with_undo(999_999).is_err());
        assert!(!ctrl.undo.can_undo());
        assert!(ctrl.undo_labels.is_empty());
        assert!(!ctrl.dirty);

        // 3. Activating a non-existent configuration must NOT push an undo snapshot
        assert!(!ctrl.activate_configuration_with_undo("DoesNotExist"));
        assert!(
            !ctrl.undo.can_undo(),
            "failed config switch must not push phantom undo snapshot"
        );
        assert!(ctrl.undo_labels.is_empty());
        assert!(!ctrl.dirty);

        // 4. Re-activating the already-active unchanged configuration is a no-op -> 0 undo snapshots
        assert!(!ctrl.activate_configuration_with_undo("Config_A"));
        assert!(
            !ctrl.undo.can_undo(),
            "no-op config switch must not push phantom undo snapshot"
        );
        assert!(ctrl.undo_labels.is_empty());
        assert!(!ctrl.dirty);

        // 5. Real configuration switch pushes exactly 1 undo snapshot
        assert!(ctrl.activate_configuration_with_undo("Config_B"));
        assert!(ctrl.undo.can_undo());
        assert_eq!(ctrl.undo_labels.len(), 1);
        assert!(ctrl.dirty);

        // 6. Re-activating Config_B immediately is a no-op -> still exactly 1 undo snapshot
        assert!(!ctrl.activate_configuration_with_undo("Config_B"));
        assert_eq!(ctrl.undo_labels.len(), 1);

        // 7. Deleting a non-existent configuration pushes no phantom undo
        assert!(!ctrl.delete_configuration_with_undo("NoSuchConfig"));
        assert_eq!(ctrl.undo_labels.len(), 1);

        // 8. Valid leaf feature deletion pushes 1 undo snapshot and undo restores it
        let leaf_id = ctrl.doc.features.last().expect("leaf feature").id;
        let orig_len = ctrl.doc.features.len();
        assert!(ctrl.delete_feature_checked_with_undo(leaf_id).is_ok());
        assert_eq!(ctrl.doc.features.len(), orig_len - 1);
        assert_eq!(ctrl.undo_labels.len(), 2);
        assert!(ctrl.undo_step());
        assert_eq!(ctrl.doc.features.len(), orig_len);
    }

    #[test]
    fn unmodified_property_manager_transaction_never_traps_ctrl_z_undo() {
        let mut ctrl = DocumentController::new(PartDocument::empty("TxUndoTest"));
        ctrl.push_undo_labeled("Parameter H = 25");
        ctrl.doc.set_parameter("H", "25", "mm", "Height");
        ctrl.rebuild_no_autosave();
        assert_eq!(ctrl.undo_labels.len(), 1);

        // Simulate PropertyManager opening an idle unmodified transaction every frame
        ctrl.begin_transaction("Bearbeiten: Feature", Some(1));
        assert!(ctrl.in_transaction());
        assert!(!ctrl.has_modified_transaction());

        // Single Ctrl+Z must drop the unmodified transaction AND pop the real undo stack!
        assert!(ctrl.undo_step());
        assert!(ctrl.doc.parameters.is_empty());
        assert!(!ctrl.undo.can_undo());
    }

    #[test]
    fn mesh_quality_preset_deflections_and_live_retessellation() {
        assert!((MeshQualityPreset::Draft.deflection_mm() - 0.35).abs() < 1e-9);
        assert!((MeshQualityPreset::Standard.deflection_mm() - 0.15).abs() < 1e-9);
        assert!((MeshQualityPreset::Fine.deflection_mm() - 0.06).abs() < 1e-9);
        assert!((MeshQualityPreset::UltraFine.deflection_mm() - 0.025).abs() < 1e-9);
        for preset in MeshQualityPreset::ALL {
            assert!(preset.label_de().is_ascii());
            assert!(preset.short_label().is_ascii());
        }

        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        assert_eq!(ctrl.mesh_quality_preset, MeshQualityPreset::Standard);
        assert!(ctrl.inertia_tensor.as_ref().is_some_and(|t| t.valid));
        let mq_std = ctrl
            .mesh_quality
            .as_ref()
            .expect("mesh quality audit must be cached on rebuild");
        assert!(mq_std.watertight);
        assert!(mq_std.triangle_count > 10);

        // No-op switch returns false and keeps revision unchanged
        let rev0 = ctrl.mesh_revision;
        assert!(!ctrl.set_mesh_quality_preset(MeshQualityPreset::Standard));
        assert_eq!(ctrl.mesh_revision, rev0);

        // Switching Draft -> Fine increments mesh_revision, increases triangle density, and updates audit
        assert!(ctrl.set_mesh_quality_preset(MeshQualityPreset::Draft));
        let tris_draft = ctrl.mesh.indices.len() / 3;
        let rev_draft = ctrl.mesh_revision;
        assert!(rev_draft > rev0);

        assert!(ctrl.set_mesh_quality_preset(MeshQualityPreset::Fine));
        let tris_fine = ctrl.mesh.indices.len() / 3;
        assert!(ctrl.mesh_revision > rev_draft);
        assert!(
            tris_fine > tris_draft,
            "Fine preset ({tris_fine} tris) must refine beyond Draft ({tris_draft} tris)"
        );
        let mq_fine = ctrl
            .mesh_quality
            .as_ref()
            .expect("mesh quality audit must refresh on preset switch");
        assert_eq!(mq_fine.triangle_count, tris_fine);
        assert!(mq_fine.watertight);
    }

    #[test]
    fn desktop_apply_domain_command_supports_dry_run_undo_and_dag_validation() {
        use hainbuch_core::command_engine::{CommandExecutionOptions, DomainCommand};
        use hainbuch_core::MaterialKind;

        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let orig_mat = ctrl.doc.material;

        // 1. Dry-run evaluates without mutating doc or pushing Undo
        let dry_receipt = ctrl
            .apply_domain_command(
                &DomainCommand::SetMaterial {
                    material: MaterialKind::TitaniumTi6Al4V,
                },
                &CommandExecutionOptions {
                    dry_run: true,
                    ..Default::default()
                },
            )
            .expect("dry-run command should succeed");
        assert!(dry_receipt.dry_run && !dry_receipt.committed);
        assert_eq!(ctrl.doc.material, orig_mat);
        assert!(!ctrl.undo.can_undo());

        // 2. Committed Batch updates material + parameter in ONE atomic Undo step
        let commit_receipt = ctrl
            .apply_domain_command(
                &DomainCommand::Batch {
                    commands: vec![
                        DomainCommand::SetMaterial {
                            material: MaterialKind::TitaniumTi6Al4V,
                        },
                        DomainCommand::SetGlobalParameter {
                            name: "Wall_V17".into(),
                            expression: "6.5".into(),
                            unit: "mm".into(),
                            description: "Target wall".into(),
                        },
                    ],
                },
                &CommandExecutionOptions::default(),
            )
            .expect("batch command should commit");
        assert!(commit_receipt.committed);
        assert_eq!(ctrl.doc.material, MaterialKind::TitaniumTi6Al4V);
        assert_eq!(ctrl.undo_labels.len(), 1);
        assert!(ctrl.undo_step());
        assert_eq!(ctrl.doc.material, orig_mat);
    }

    #[test]
    fn multi_delete_and_suppress_enforce_all_or_nothing_atomic_rollback() {
        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let orig_json = serde_json::to_string(&ctrl.doc).expect("orig json");
        let orig_len = ctrl.doc.features.len();
        let sketch_id = ctrl
            .doc
            .features
            .iter()
            .find(|f| matches!(f.kind, FeatureKind::Sketch { .. }))
            .expect("parent sketch")
            .id;
        let leaf_id = ctrl.doc.features.last().expect("leaf feature").id;
        assert_ne!(sketch_id, leaf_id);

        // Selecting a deletable leaf TOGETHER with a DAG-blocked parent sketch must roll back
        // ALL-OR-NOTHING (zero partial deletion of leaf_id, zero phantom undo, dirty stays false)!
        let partial_res = ctrl.delete_features_checked_with_undo(&[leaf_id, sketch_id]);
        assert!(
            partial_res.is_err(),
            "multi-delete containing a DAG-blocked parent must fail all-or-nothing"
        );
        assert_eq!(ctrl.doc.features.len(), orig_len);
        assert!(
            ctrl.doc.feature(leaf_id).is_some(),
            "leaf feature must NOT be partially deleted when sibling parent delete fails"
        );
        assert_eq!(
            serde_json::to_string(&ctrl.doc).expect("after json"),
            orig_json
        );
        assert!(!ctrl.undo.can_undo());
        assert!(ctrl.undo_labels.is_empty());
        assert!(!ctrl.dirty);

        // Valid multi-delete of two independent leaf-compatible features (or child+parent) works in 1 Undo step
        let mut two_doc = PartDocument::empty("AtomicMultiDeleteOk");
        let mut sk = hainbuch_sketch::Sketch2D::default();
        sk.add_rectangle(0.0, 0.0, 50.0, 50.0, false);
        let s1 = two_doc.push_feature(
            "Sk1",
            FeatureKind::Sketch {
                plane: hainbuch_core::PlaneRef::new(hainbuch_core::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let e1 = two_doc.push_feature(
            "Boss1",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut ctrl2 = DocumentController::new(two_doc);
        let (deleted, errs) = ctrl2
            .delete_features_checked_with_undo(&[s1, e1])
            .expect("deleting parent+child together in one atomic batch must succeed");
        assert!(errs.is_empty());
        assert_eq!(deleted.len(), 2);
        assert!(ctrl2.doc.features.is_empty());
        assert_eq!(ctrl2.undo_labels.len(), 1);
        assert!(ctrl2.undo_step());
        assert_eq!(ctrl2.doc.features.len(), 2);
    }

    #[test]
    fn staged_config_activation_rolls_back_off_live_on_broken_brep_and_commits_cleanly_with_1_undo()
    {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let fillet_id = doc
            .features
            .iter()
            .find(|f| matches!(f.kind, FeatureKind::Fillet { .. }))
            .expect("sample flange has fillet")
            .id;
        doc.set_parameter("Verrundung_R", "1.0", "mm", "Fillet radius");
        doc.bind_parameter(fillet_id, "radius_mm", "Verrundung_R");
        doc.save_configuration("DN110_OK");

        // Create a valid variant with changed parameter
        doc.set_parameter("Flansch_H", "24", "mm", "Heavy flange");
        doc.save_configuration("DN110_Heavy");

        // Create a broken variant with positive but geometrically impossible Fillet radius (R80 on DN110)
        doc.set_parameter("Flansch_H", "18", "mm", "Standard flange");
        doc.set_parameter("Verrundung_R", "80.0", "mm", "Impossible fillet");
        doc.save_configuration("DN110_BrokenFillet");

        assert!(doc.activate_configuration("DN110_OK"));
        let mut ctrl = DocumentController::new(doc);
        assert!(!ctrl.undo.can_undo());
        assert!(!ctrl.dirty);

        let before_doc_hash = hainbuch_core::evidence::ContentHash::from_json(&ctrl.doc);
        let before_brep_sha = ctrl
            .solid
            .as_ref()
            .expect("initial solid")
            .canonical_brep_sha256()
            .expect("brep sha");
        let before_mesh_rev = ctrl.mesh_revision;
        let before_tnp_faces = ctrl.tnp_registry.face_id_to_key.clone();
        let before_tnp_edges = ctrl.tnp_registry.edge_id_to_key.clone();
        let before_vol = ctrl.mass_props.volume_mm3;

        // 1. Broken configuration must fail OFF-LIVE with ZERO mutation to live doc/solid/mesh/TNP/Undo/dirty!
        let broken_res = ctrl.activate_configuration_staged_with_undo("DN110_BrokenFillet");
        assert!(
            broken_res.is_err(),
            "impossible fillet configuration must be rejected off-live"
        );
        assert_eq!(
            hainbuch_core::evidence::ContentHash::from_json(&ctrl.doc),
            before_doc_hash,
            "live PartDocument must remain byte-identical on failed staged activation"
        );
        assert_eq!(
            ctrl.solid
                .as_ref()
                .expect("solid preserved")
                .canonical_brep_sha256()
                .expect("brep sha preserved"),
            before_brep_sha
        );
        assert_eq!(ctrl.mesh_revision, before_mesh_rev);
        assert_eq!(ctrl.tnp_registry.face_id_to_key, before_tnp_faces);
        assert_eq!(ctrl.tnp_registry.edge_id_to_key, before_tnp_edges);
        assert!(!ctrl.undo.can_undo());
        assert!(ctrl.undo_labels.is_empty());
        assert!(!ctrl.dirty);
        assert_eq!(ctrl.doc.active_configuration.as_deref(), Some("DN110_OK"));

        // 2. Legacy bool wrapper must also fail-closed on broken config
        assert!(!ctrl.activate_configuration_with_undo("DN110_BrokenFillet"));
        assert!(!ctrl.undo.can_undo());
        assert!(!ctrl.dirty);

        // 3. Re-activating unchanged active config is an exact 0-Undo no-op
        let noop = ctrl
            .activate_configuration_staged_with_undo("DN110_OK")
            .expect("unchanged active config succeeds as no-op");
        assert!(!noop.changed);
        assert!(!noop.geometry_changed);
        assert!(!ctrl.undo.can_undo());
        assert!(!ctrl.dirty);
        assert_eq!(ctrl.mesh_revision, before_mesh_rev);

        // 4. Valid switch installs pre-computed staged build with EXACTLY 1 Undo and updates solid
        let switched = ctrl
            .activate_configuration_staged_with_undo("DN110_Heavy")
            .expect("valid switch should succeed");
        assert!(switched.changed);
        assert!(switched.geometry_changed);
        assert_eq!(switched.config_name, "DN110_Heavy");
        assert_eq!(
            ctrl.doc.active_configuration.as_deref(),
            Some("DN110_Heavy")
        );
        assert!(ctrl.mass_props.volume_mm3 > before_vol);
        assert_eq!(ctrl.undo_labels.len(), 1);
        assert_eq!(ctrl.undo_labels[0], "Konfiguration: DN110_Heavy");
        assert!(ctrl.dirty);

        // Single Undo restores DN110_OK and exact prior volume
        assert!(ctrl.undo_step());
        assert_eq!(ctrl.doc.active_configuration.as_deref(), Some("DN110_OK"));
        assert!((ctrl.mass_props.volume_mm3 - before_vol).abs() < 1e-3);
        assert!(!ctrl.undo.can_undo());
    }

    #[test]
    fn save_new_configuration_fixes_len_plus_one_collision_and_rejects_invalid_names() {
        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        assert!(!ctrl.undo.can_undo());

        // Create "Konfig 1" and "Konfig 2", then delete "Konfig 1"
        let n1 = ctrl
            .save_new_configuration_with_undo(None)
            .expect("Konfig 1");
        let n2 = ctrl
            .save_new_configuration_with_undo(None)
            .expect("Konfig 2");
        assert_eq!(n1, "Konfig 1");
        assert_eq!(n2, "Konfig 2");
        assert!(ctrl.delete_configuration_with_undo("Konfig 1"));
        assert_eq!(ctrl.doc.configurations.len(), 1);
        assert_eq!(ctrl.doc.configurations[0].name, "Konfig 2");

        // Next auto-generated name MUST be "Konfig 3" (NEVER colliding with "Konfig 2"!)
        let n3 = ctrl
            .save_new_configuration_with_undo(None)
            .expect("collision-free Konfig 3");
        assert_eq!(n3, "Konfig 3");
        assert_eq!(ctrl.doc.configurations.len(), 2);
        assert!(ctrl.doc.configurations.iter().any(|c| c.name == "Konfig 2"));
        assert!(ctrl.doc.configurations.iter().any(|c| c.name == "Konfig 3"));

        let undo_count_before = ctrl.undo_labels.len();
        // Invalid names (empty, whitespace, control chars, duplicate case-insensitive) fail-closed with 0 Undo
        assert!(ctrl.save_new_configuration_with_undo(Some("")).is_err());
        assert!(ctrl.save_new_configuration_with_undo(Some("   ")).is_err());
        assert!(ctrl
            .save_new_configuration_with_undo(Some("Bad\nName"))
            .is_err());
        assert!(ctrl
            .save_new_configuration_with_undo(Some("Bad\0Name"))
            .is_err());
        assert!(ctrl
            .save_new_configuration_with_undo(Some("konfig 2"))
            .is_err());
        assert_eq!(ctrl.undo_labels.len(), undo_count_before);

        // Duplicate configuration produces collision-free name with 1 Undo
        let dup = ctrl
            .duplicate_configuration_with_undo("Konfig 2")
            .expect("duplicate succeeds");
        assert_eq!(dup, "Konfig 2 (Kopie)");
        assert_eq!(ctrl.undo_labels.len(), undo_count_before + 1);
        assert!(ctrl.duplicate_configuration_with_undo("NoSuch").is_err());
        assert_eq!(ctrl.undo_labels.len(), undo_count_before + 1);
    }

    #[test]
    fn apply_staged_design_table_enforces_replace_confirmation_and_exact_undo_semantics() {
        use hainbuch_core::design_table::{
            stage_design_table_csv_cancellable, DesignTableValidationOptions,
        };

        let mut base = PartDocument::sample_hainbuch_flange();
        base.save_configuration("DN110_Standard");
        let mut ctrl = DocumentController::new(base);
        ctrl.dirty = false;
        let opts = DesignTableValidationOptions::default();

        // 1. Inactive-only addition: 1 Undo, active_geometry_changed == false, mesh_revision untouched
        let add_only_csv = "\
ConfigName,Flansch_D,Flansch_H,$MATERIAL
DN140_Neu,140,22,Aluminum6061
";
        let batch_add = stage_design_table_csv_cancellable(
            &ctrl.doc,
            ctrl.solid.as_ref(),
            add_only_csv,
            &opts,
            None,
        );
        assert!(batch_add.all_valid);
        let mesh_rev_before = ctrl.mesh_revision;
        let out_add = ctrl
            .apply_staged_design_table_with_undo(&batch_add, false)
            .expect("add-only commit should succeed without replace confirmation");
        assert!(out_add.changed);
        assert!(!out_add.active_geometry_changed);
        assert_eq!(out_add.configs_imported, 1);
        assert_eq!(ctrl.mesh_revision, mesh_rev_before);
        assert_eq!(ctrl.undo_labels.len(), 1);

        // 2. Replacing active configuration requires explicit confirm_replace == true
        let replace_active_csv = "\
ConfigName,Flansch_D,Flansch_H,$MATERIAL
DN110_Standard,110,26,42CrMo4
";
        let batch_rep = stage_design_table_csv_cancellable(
            &ctrl.doc,
            ctrl.solid.as_ref(),
            replace_active_csv,
            &opts,
            None,
        );
        assert!(batch_rep.all_valid);
        assert!(batch_rep.requires_replace_confirmation());
        assert!(batch_rep.replaces_active_config);
        let vol_before = ctrl.mass_props.volume_mm3;

        // Without confirm_replace -> Err, 0 Undo pushed!
        assert!(ctrl
            .apply_staged_design_table_with_undo(&batch_rep, false)
            .is_err());
        assert_eq!(ctrl.undo_labels.len(), 1);
        assert!((ctrl.mass_props.volume_mm3 - vol_before).abs() < 1e-6);

        // With confirm_replace == true -> commits atomically, updates solid without 2nd rebuild, +1 Undo
        let out_rep = ctrl
            .apply_staged_design_table_with_undo(&batch_rep, true)
            .expect("confirmed replacement must succeed");
        assert!(out_rep.changed);
        assert!(out_rep.active_geometry_changed);
        assert!(ctrl.mass_props.volume_mm3 > vol_before);
        assert_eq!(ctrl.undo_labels.len(), 2);

        // 3. Re-applying exact same state (staged against current doc) is a 0-Undo no-op
        let batch_noop = stage_design_table_csv_cancellable(
            &ctrl.doc,
            ctrl.solid.as_ref(),
            replace_active_csv,
            &opts,
            None,
        );
        assert!(batch_noop.all_valid);
        let out_noop = ctrl
            .apply_staged_design_table_with_undo(&batch_noop, true)
            .expect("identical re-apply is a clean no-op");
        assert!(!out_noop.changed);
        assert!(!out_noop.active_geometry_changed);
        assert_eq!(ctrl.undo_labels.len(), 2);

        // 4. Stale batch (captured before doc changed) fails closed with 0 Undo
        assert!(ctrl
            .apply_staged_design_table_with_undo(&batch_add, true)
            .is_err());
        assert_eq!(ctrl.undo_labels.len(), 2);

        // Single undo reverts active config replacement cleanly
        assert!(ctrl.undo_step());
        assert!((ctrl.mass_props.volume_mm3 - vol_before).abs() < 1e-3);
    }

    #[test]
    fn try_replace_cad_import_fails_closed_without_mutating_state_and_install_validated_works() {
        let tmp_dir = std::env::temp_dir().join(format!(
            "hainbuch_tx_cad_import_test_{}",
            std::process::id()
        ));
        let _ = std::fs::create_dir_all(&tmp_dir);

        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        ctrl.current_file = Some(tmp_dir.join("original.hcad"));
        let before_doc_name = ctrl.doc.name.clone();
        let before_vol = ctrl.mass_props.volume_mm3;
        let before_mesh_rev = ctrl.mesh_revision;
        let before_mesh_tris = ctrl.mesh.indices.len();

        // 1. Corrupt STEP -> MUST fail closed and leave controller 100% untouched!
        let corrupt_step = tmp_dir.join("kaputt.step");
        std::fs::write(&corrupt_step, b"INVALID STEP DATA").expect("write corrupt step");
        let mut bad_doc = PartDocument::empty("Kaputt");
        bad_doc.push_feature(
            "kaputt.step",
            FeatureKind::ImportedStep {
                path: corrupt_step.clone(),
            },
        );
        assert!(ctrl
            .try_replace_document_from_cad_import(bad_doc, &corrupt_step, true)
            .is_err());
        assert_eq!(ctrl.doc.name, before_doc_name);
        assert!((ctrl.mass_props.volume_mm3 - before_vol).abs() < 1e-6);
        assert_eq!(ctrl.mesh_revision, before_mesh_rev);
        assert_eq!(ctrl.mesh.indices.len(), before_mesh_tris);
        assert!(!ctrl.undo.can_undo());
        assert!(ctrl.undo_labels.is_empty());
        assert!(!ctrl.dirty);
        assert_eq!(ctrl.current_file, Some(tmp_dir.join("original.hcad")));

        // 2. Empty ASCII STL -> MUST also fail closed with 0 state mutation!
        let empty_stl = tmp_dir.join("leer.stl");
        std::fs::write(&empty_stl, b"solid empty\nendsolid empty\n").expect("write empty stl");
        let mut empty_stl_doc = PartDocument::empty("LeerStl");
        empty_stl_doc.push_feature(
            "leer.stl",
            FeatureKind::ImportedStep {
                path: empty_stl.clone(),
            },
        );
        assert!(ctrl
            .try_replace_document_from_cad_import(empty_stl_doc, &empty_stl, true)
            .is_err());
        assert_eq!(ctrl.doc.name, before_doc_name);
        assert_eq!(ctrl.mesh_revision, before_mesh_rev);
        assert!(!ctrl.undo.can_undo());

        // 3. Valid STEP -> succeeds cleanly, pushes 1 undo entry, and updates geometry!
        let valid_step = tmp_dir.join("quader.step");
        let bx = BrepSolid::make_box([25.0, 20.0, 10.0], [0.0, 0.0, 0.0]).expect("box");
        bx.export_step(&valid_step).expect("export step");
        let mut good_doc = PartDocument::empty("Quader");
        good_doc.push_feature(
            "quader.step",
            FeatureKind::ImportedStep {
                path: valid_step.clone(),
            },
        );
        ctrl.try_replace_document_from_cad_import(good_doc, &valid_step, true)
            .expect("valid STEP import must succeed");
        assert_eq!(ctrl.doc.name, "Quader");
        assert!(ctrl.solid.is_some());
        assert!(ctrl.mesh_revision > before_mesh_rev);
        assert_eq!(ctrl.undo_labels.len(), 1);
        assert_eq!(ctrl.undo_labels[0], "CAD-Import: Quader");
        assert!(!ctrl.dirty);
        assert!(ctrl.current_file.is_none());

        // 4. install_validated_rebuild_output installs pre-built doc without a 2nd rebuild
        let fresh_doc = PartDocument::sample_hainbuch_flange();
        let mut fresh_cache = RebuildCache::default();
        let fresh_out = fresh_doc.rebuild_incremental(&mut fresh_cache, 0.15);
        let target_path = tmp_dir.join("restored.hcad");
        ctrl.install_validated_rebuild_output(
            fresh_doc,
            fresh_out,
            Some(target_path.clone()),
            None,
            true,
            "Datei geöffnet",
            true,
        );
        assert_eq!(ctrl.current_file, Some(target_path));
        assert!(ctrl.dirty);
        assert_eq!(ctrl.undo_labels.len(), 2);
        assert_eq!(ctrl.undo_labels[1], "Datei geöffnet");

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn c19c7_bug18_autosave_ok_guarantees_recoverable_snapshot_after_simulated_kill() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_bug18_autosave_contract_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create isolated autosave dir");

        // 1. Empty document: flush_autosave_to skips writing empty snapshot, so it MUST NOT
        //    display false `AutosaveStatus::Saved` ("Autosave OK") when recovery would find nothing!
        let mut empty_ctrl = DocumentController::new(PartDocument::empty("Leer"));
        empty_ctrl.mark_autosave_dirty();
        let empty_path = dir.join("autosave_881111.hcpart");
        let _ = empty_ctrl.flush_autosave_to(&empty_path);
        if matches!(empty_ctrl.autosave_status, AutosaveStatus::Saved { .. }) {
            assert!(
                autosave::has_recovery_autosave_in(&dir, Some(999_999), |_| false),
                "CONTRACT VIOLATION: AutosaveStatus::Saved ('Autosave OK') was shown, yet simulated kill recovery finds NOTHING in {:?}!",
                dir
            );
        }
        assert_eq!(
            empty_ctrl.autosave_status,
            AutosaveStatus::Idle,
            "Empty doc skipped autosave must remain AutosaveStatus::Idle, NEVER Saved!"
        );

        // 2. Non-empty document: flush_autosave_to writes verified snapshot -> AutosaveStatus::Saved
        //    AND simulated kill (dead PID) GUARANTEES has_recovery_autosave_in == true and exact restore!
        let mut real_ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        real_ctrl.mark_autosave_dirty();
        let real_path = dir.join("autosave_881112.hcpart");
        real_ctrl
            .flush_autosave_to(&real_path)
            .expect("non-empty autosave write");
        assert!(
            matches!(real_ctrl.autosave_status, AutosaveStatus::Saved { .. }),
            "Non-empty verified write must reach AutosaveStatus::Saved"
        );
        assert!(
            autosave::has_recovery_autosave_in(&dir, Some(999_999), |_| false),
            "Simulated kill after AutosaveStatus::Saved MUST guarantee recovery finds snapshot"
        );
        let restored = autosave::load_recovery_autosave_session_in(&dir, 999_999, |_| false)
            .expect("recovery must restore exact part");
        assert_eq!(restored.part.name, real_ctrl.doc.name);
        assert_eq!(restored.part.features.len(), real_ctrl.doc.features.len());

        // 3. Unified session flush: empty part + empty assembly -> Idle (no false "Autosave OK"),
        //    empty part + real assembly -> Saved + recoverable after simulated kill!
        let dir2 = std::env::temp_dir().join(format!(
            "hainbuch_bug18_autosave_session_contract_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir2);
        std::fs::create_dir_all(&dir2).expect("create isolated session dir");

        let mut sess_ctrl = DocumentController::new(PartDocument::empty("LeerSession"));
        sess_ctrl.mark_autosave_dirty();
        let empty_asm = hainbuch_core::assembly::AssemblyDocument::empty("LeerAsm");
        let empty_out = sess_ctrl
            .flush_autosave_session_in(&dir2, 771_111, Some(&empty_asm), None)
            .expect("empty session flush");
        assert_eq!(empty_out, autosave::SaveAutosaveOutcome::SkippedEmpty);
        assert_eq!(sess_ctrl.autosave_status, AutosaveStatus::Idle);
        assert!(!autosave::has_recovery_autosave_in(
            &dir2,
            Some(999_999),
            |_| false
        ));

        let real_asm = hainbuch_core::assembly::AssemblyDocument::sample_hainbuch_chuck_assembly();
        sess_ctrl.mark_autosave_dirty();
        let asm_out = sess_ctrl
            .flush_autosave_session_in(&dir2, 771_112, Some(&real_asm), None)
            .expect("assembly session flush");
        assert_eq!(asm_out, autosave::SaveAutosaveOutcome::Written);
        assert!(matches!(
            sess_ctrl.autosave_status,
            AutosaveStatus::Saved { .. }
        ));
        assert!(autosave::has_recovery_autosave_in(
            &dir2,
            Some(999_999),
            |_| false
        ));
        let restored_asm_sess =
            autosave::load_recovery_autosave_session_in(&dir2, 999_999, |_| false)
                .expect("must recover assembly-only session after kill");
        assert!(restored_asm_sess.assembly.is_some());

        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::remove_dir_all(&dir2);
    }
}
