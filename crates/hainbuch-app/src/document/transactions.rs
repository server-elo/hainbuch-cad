//! Transactional CAD Document Controller:
//! Guarantees that multi-drag PropertyManager edits, interactive sketch edits, and feature
//! creation previews produce EXACTLY ONE Undo step on commit and ZERO history pollution on cancel.

use crate::document::autosave;
use hainbuch_core::{
    DependencyGraph, DetectedKnurl, DetectedThread, FeatureDiagnostic, FeatureId, FeatureKind,
    PartDocument, RebuildCache, ResolvedRefPlane, UndoHistory,
};
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;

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
    pub rebuild_cache: RebuildCache,
    pub current_file: Option<PathBuf>,
    pub current_project_file: Option<PathBuf>,
    pub dirty: bool,
    pub active_tx: Option<ActiveTransaction>,

    pub solid: Option<BrepSolid>,
    pub mesh: Arc<RenderMesh>,
    pub mesh_revision: u64,
    pub mass_props: MassProperties,
    pub mass_grams: f64,
    pub diagnostics: Vec<FeatureDiagnostic>,
    pub resolved_planes: Vec<ResolvedRefPlane>,
    pub resolved_parameters: HashMap<String, f64>,
    pub detected_threads: Vec<DetectedThread>,
    pub detected_knurls: Vec<DetectedKnurl>,
    pub dag: DependencyGraph,
    pub rebuild_ms: f64,
}

impl DocumentController {
    pub fn new(doc: PartDocument) -> Self {
        let mut ctrl = Self {
            doc,
            undo: UndoHistory::default(),
            rebuild_cache: RebuildCache::default(),
            current_file: None,
            current_project_file: None,
            dirty: false,
            active_tx: None,
            solid: None,
            mesh: Arc::new(RenderMesh::default()),
            mesh_revision: 0,
            mass_props: MassProperties::default(),
            mass_grams: 0.0,
            diagnostics: Vec::new(),
            resolved_planes: Vec::new(),
            resolved_parameters: HashMap::new(),
            detected_threads: Vec::new(),
            detected_knurls: Vec::new(),
            dag: DependencyGraph::default(),
            rebuild_ms: 0.0,
        };
        ctrl.rebuild_no_autosave();
        ctrl
    }

    pub fn in_transaction(&self) -> bool {
        self.active_tx.is_some()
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

    /// Commits the active transaction as ONE atomic Undo step (or discards silently if unmodified).
    pub fn commit_transaction(&mut self) -> Option<String> {
        let tx = self.active_tx.take()?;
        if tx.modified {
            self.undo.push(tx.snapshot);
            self.dirty = true;
            self.rebuild();
            Some(tx.label)
        } else {
            None
        }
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
    pub fn mark_tx_modified_metadata(&mut self) {
        if let Some(ref mut tx) = self.active_tx {
            tx.modified = true;
        }
        self.dirty = true;
    }

    /// Pushes a pre-captured `PartDocument` snapshot as ONE atomic Undo step (used when a UI widget
    /// mutates `self.doc` directly before returning `changed = true`).
    pub fn push_undo_snapshot(&mut self, snapshot: PartDocument) {
        if self.active_tx.is_some() {
            self.commit_transaction();
        }
        self.undo.push(snapshot);
        self.dirty = true;
    }

    /// Pushes one atomic Undo checkpoint (committing any open transaction first) and marks dirty.
    pub fn push_undo_atomic(&mut self) {
        if self.active_tx.is_some() {
            self.commit_transaction();
        }
        self.undo.push(self.doc.clone());
        self.dirty = true;
    }

    pub fn undo_step(&mut self) -> bool {
        if self.active_tx.is_some() {
            self.rollback_transaction();
            return true;
        }
        if let Some(prev) = self.undo.undo(self.doc.clone()) {
            self.doc = prev;
            self.dirty = true;
            self.rebuild();
            true
        } else {
            false
        }
    }

    pub fn redo_step(&mut self) -> bool {
        if self.active_tx.is_some() {
            self.commit_transaction();
        }
        if let Some(next) = self.undo.redo(self.doc.clone()) {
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
        let _ = autosave::save_autosave(&self.doc);
    }

    pub fn rebuild_no_autosave(&mut self) {
        let out = self.doc.rebuild_incremental(&mut self.rebuild_cache, 0.15);
        self.solid = out.solid;
        self.mesh = Arc::new(out.mesh);
        self.mesh_revision = self.mesh_revision.wrapping_add(1);
        self.mass_props = out.mass_props;
        self.mass_grams = out.mass_grams;
        self.diagnostics = out.diagnostics;
        self.resolved_planes = out.resolved_planes;
        self.resolved_parameters = out.resolved_parameters;
        self.detected_threads = out.detected_threads;
        self.detected_knurls = out.detected_knurls;
        self.dag = out.dag;
        self.rebuild_ms = out.elapsed_ms;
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
            self.undo.push(self.doc.clone());
        } else {
            self.undo = UndoHistory::default();
        }
        self.doc = new_doc;
        self.current_file = file;
        self.current_project_file = project_file;
        self.dirty = false;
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
        assert!(!ctrl.undo.can_undo(), "rollback must not pollute undo stack");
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
}
