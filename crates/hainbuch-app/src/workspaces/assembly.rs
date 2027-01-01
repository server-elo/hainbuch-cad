//! Interactive 3D Assembly Workspace:
//! - Insert external `.hcad` / `.step` parts directly from filesystem
//! - Move / Rotate / Fix / Float components interactively with live 6-DOF SE(3) solver updates
//! - Create & delete Mates (Coincident, Concentric, Distance, Angle, Parallel, Perpendicular, Revolute, Slider)
//! - Interactive 3D projected viewport of solved assembly components + Explosion lines + Collision highlight + BOM

use crate::ui::i18n::{active_unit_system, t};
use crate::ui::theme::active_theme_tokens;
#[cfg(test)]
use crate::ui::theme::{CAD_AMBER, CAD_GREEN, HAINBUCH_RED};
use crate::viewport::bvh::AssemblyBvhVersionStamp;
use crate::viewport::{
    build_culled_lod_assembly_batches_with_visibility, AssemblyBvh, AssemblyBvhBuildKind,
    AssemblyBvhHitF64, AssemblyBvhStats, CadViewportCallback, DisplayMode, InstancedMeshBatch,
    InstancingStats, OrbitCamera, PickPrecision,
};
use crate::workspaces::sanitize_ui_text;
use egui::{Color32, CornerRadius, FontId, Frame, Margin, Pos2, RichText, Sense, Stroke, Vec2};
#[cfg(test)]
use glam::{Mat4, Vec3};
use hainbuch_core::assembly::{
    infer_mate_from_picked_faces, AssemblyBuildOutput, AssemblyComponent, AssemblyDocument,
    AssemblyMate, AssemblyPattern, AssemblySolveStatus, CompactAssemblySnapshot,
    ComponentDofStatus, ComponentId, ComponentSource, InContextLink, InContextSource, MateAxis,
    MateKind, MateStatus, MotionCoverageMode, MotionKind, MotionStudyConfig, MotionStudyReport,
    MotionStudyRequestIdentity, MotionStudyStatus, PartInternPool, UrdfExportReport,
};
use hainbuch_core::fem::{
    run_multibody_contact_on_snapshot, run_nbody_contact_on_snapshot, BoundarySide,
    ContactBodyBindingSummary, FemConfig, FemMesherKind, MultiBodyContactFemConfig,
    MultiBodyContactSnapshot, INTERNAL_INTEGRITY_SEAL_BOUNDARY_NOTE,
};
use hainbuch_core::fem_physics::{
    ContactAssumptionCaveat, ContactMode, MultiBodyContactResult, NBodyContactResult,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::{generate_toolbox_part_document, MaterialKind, PartDocument, ToolboxSpec};
use hainbuch_kernel::RenderMesh;
use std::collections::HashSet;
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

static NEXT_ASSEMBLY_WORKSPACE_ID: AtomicU64 = AtomicU64::new(1);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NewMateChoice {
    Coincident,
    Concentric,
    Distance,
    LimitDistance,
    Angle,
    Parallel,
    Perpendicular,
    Revolute,
    Slider,
}

impl NewMateChoice {
    pub fn label_de(self) -> &'static str {
        match self {
            NewMateChoice::Coincident => "Deckungsgleich (Coincident)",
            NewMateChoice::Concentric => "Konzentrisch (Concentric)",
            NewMateChoice::Distance => "Abstand (Distance)",
            NewMateChoice::LimitDistance => "Grenzabstand (LimitDistance)",
            NewMateChoice::Angle => "Winkel (Angle)",
            NewMateChoice::Parallel => "Parallel",
            NewMateChoice::Perpendicular => "Senkrecht",
            NewMateChoice::Revolute => "Drehgelenk (Revolute)",
            NewMateChoice::Slider => "Schiebegelenk (Slider)",
        }
    }
}

/// 3D picked face record inside the interactive Assembly Viewport for true `f64` measurement,
/// selection, and 2-click Mate creation.
///
/// Explicitly separates the TRUE ray-surface intersection point (`hit_point_mm_f64`) from the
/// B-Rep face centroid / geometric anchor (`face_anchor_mm_f64`) so measurements use the exact
/// surface hit while mate markers & mate alignment preserve existing face-anchor semantics.
#[derive(Debug, Clone)]
pub struct AssemblyFacePick {
    pub comp_id: u32,
    pub comp_name: String,
    pub face_id: u32,
    /// Exact `f64` world-space TRUE ray-surface intersection point (mm), preserved without global `f32` truncation.
    pub hit_point_mm_f64: [f64; 3],
    /// Exact `f64` world-space B-Rep face centroid / geometric anchor (mm) for mate overlays & anchor distance.
    pub face_anchor_mm_f64: [f64; 3],
    /// Exact `f64` world-space hit point (mm); equals `hit_point_mm_f64`.
    pub world_point_mm_f64: [f64; 3],
    /// Exact `f64` ray depth from camera/ray origin along unit ray direction (mm).
    pub hit_t_mm: f64,
    /// Stable leaf identity within the owning component (distinguishes children inside nested subassemblies).
    pub leaf_id: u64,
    /// Stable component hierarchy path from owning resolved component down to the picked leaf part.
    pub leaf_path: Vec<u32>,
    pub is_cylindrical: bool,
    pub radius_mm: f64,
    pub is_mirrored: bool,
    pub is_ldr: bool,
    pub precision: PickPrecision,
}

impl From<AssemblyBvhHitF64> for AssemblyFacePick {
    fn from(h: AssemblyBvhHitF64) -> Self {
        Self {
            comp_id: h.comp_id,
            comp_name: h.comp_name,
            face_id: h.face_id,
            hit_point_mm_f64: h.hit_point_mm_f64,
            face_anchor_mm_f64: h.face_anchor_mm_f64,
            world_point_mm_f64: h.hit_point_mm_f64,
            hit_t_mm: h.hit_t_mm,
            leaf_id: h.leaf_id,
            leaf_path: h.leaf_path,
            is_cylindrical: h.is_cylindrical,
            radius_mm: h.radius_mm,
            is_mirrored: h.is_mirrored,
            is_ldr: h.is_ldr,
            precision: if h.uses_floating_origin_local {
                PickPrecision::FloatingOriginF64
            } else {
                PickPrecision::LegacyWorldF32
            },
        }
    }
}

/// Exact `f64` Euclidean distance (mm) between two true ray-surface pick points.
pub fn measure_assembly_pick_distance_mm_f64(a: &AssemblyFacePick, b: &AssemblyFacePick) -> f64 {
    let dx = b.hit_point_mm_f64[0] - a.hit_point_mm_f64[0];
    let dy = b.hit_point_mm_f64[1] - a.hit_point_mm_f64[1];
    let dz = b.hit_point_mm_f64[2] - a.hit_point_mm_f64[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Exact `f64` Euclidean distance (mm) between two picked B-Rep face centroid anchors.
pub fn measure_assembly_anchor_distance_mm_f64(a: &AssemblyFacePick, b: &AssemblyFacePick) -> f64 {
    let dx = b.face_anchor_mm_f64[0] - a.face_anchor_mm_f64[0];
    let dy = b.face_anchor_mm_f64[1] - a.face_anchor_mm_f64[1];
    let dz = b.face_anchor_mm_f64[2] - a.face_anchor_mm_f64[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

#[derive(Clone)]
struct AssemblyWorkspaceSnapshot {
    assembly: Arc<CompactAssemblySnapshot>,
    hidden_components: HashSet<u32>,
    selected_comp: Option<u32>,
    doc_generation: u64,
}

pub struct AssemblyWorkspaceState {
    workspace_id: u64,
    pub assembly: AssemblyDocument,
    /// Strictly immutable solved output snapshot; private so external callers cannot mutate
    /// transforms, leaves, or meshes in-place after publishing (preventing BVH cache staleness
    /// by construction). Publish updates via [`Self::apply_solved_output`],
    /// [`Self::apply_solved_output_arc`], or [`Self::resolve_and_sync`].
    assembly_out: Option<Arc<AssemblyBuildOutput>>,
    pub selected_comp: Option<u32>,
    pub preview_camera: OrbitCamera,
    pub fit_camera_on_next_solve: bool,
    pub revision: u64,
    /// Private monotone scene-state epoch bumped on every pose, visibility, reparent, suppression,
    /// exploded-view, mirror/pattern, geometry, or undo/redo change (O(1) BVH token stamp).
    bvh_scene_epoch: u64,
    /// Private monotone document-mutation generation distinguishing geometry/hierarchy edits from
    /// pure visibility toggles during undo/redo.
    doc_generation: u64,
    /// Private monotone generation bumped whenever `assembly_out` is replaced or cleared.
    solved_generation: u64,
    /// Private monotone version bumped whenever `hidden_components` changes.
    hidden_version: u64,
    /// Active tessellation deflection (mm) used by workspace solve/undo/reparent helpers.
    pub solve_deflection_mm: f64,
    bvh_dirty_comp_ids: Vec<u32>,
    bvh_dirty_all: bool,
    part_intern_pool: PartInternPool,
    last_doc_snapshot: Option<(u64, Arc<CompactAssemblySnapshot>)>,
    undo_stack: Vec<AssemblyWorkspaceSnapshot>,
    redo_stack: Vec<AssemblyWorkspaceSnapshot>,

    // Hardware-accelerated wgpu GPU-instanced 3D assembly batch cache & two-level BLAS/TLAS BVH
    pub gpu_mesh: Arc<RenderMesh>,
    pub gpu_instanced_batches: Arc<Vec<InstancedMeshBatch>>,
    pub instancing_stats: InstancingStats,
    /// Private two-level Assembly BVH synchronized exclusively through versioned workspace APIs.
    assembly_bvh: AssemblyBvh,
    /// Private hidden component set; mutate ONLY through [`Self::set_component_visibility`],
    /// [`Self::set_hidden_components`], [`Self::clear_hidden_components`], [`Self::undo`],
    /// [`Self::redo`], or [`Self::load_assembly`].
    hidden_components: HashSet<u32>,
    pub last_pick: Option<AssemblyFacePick>,
    pub gpu_revision: u64,
    pub gpu_selected_comp: Option<u32>,
    pub display_mode: DisplayMode,
    pub show_grid: bool,
    pub frustum_culling_enabled: bool,
    pub lod_distance_mm: f32,
    pub lightweight_ldr_mode: bool,
    pub last_cull_view_proj: Option<[[f32; 4]; 4]>,
    pub last_viewport_aspect: f32,

    // Interactive 3D Face-Pick Mate Creator & Configurations
    pub mate_pick_mode: bool,
    pub picked_face_a: Option<AssemblyFacePick>,
    pub new_config_name: String,

    // Interactive Mate Creator inputs
    pub mate_comp_a: u32,
    pub mate_comp_b: u32,
    pub mate_choice: NewMateChoice,
    pub mate_axis: MateAxis,
    pub mate_value: f64,
    pub mate_limit_max_mm: f64,

    // Kinematic Motion Study Sweep inputs, freshness provenance, async state & latest report
    pub motion_kind: MotionKind,
    pub motion_axis: MateAxis,
    pub motion_start: f64,
    pub motion_end: f64,
    pub motion_steps: usize,
    pub motion_coverage_mode: MotionCoverageMode,
    pub motion_target_comp_id: Option<ComponentId>,
    pub motion_use_custom_axis: bool,
    pub motion_custom_origin_mm: [f64; 3],
    pub motion_custom_axis_dir: [f64; 3],
    pub motion_report: Option<MotionStudyReport>,
    pub motion_captured_identity: Option<MotionStudyRequestIdentity>,
    pub motion_stale_reasons: Vec<String>,
    pub motion_job_running: bool,
    pub motion_job_generation: u64,
    pub motion_preview_frame_idx: Option<usize>,
    pub motion_last_discarded_notice: Option<String>,
    pub motion_last_error: Option<String>,
    last_synced_motion_identity_sha: Option<String>,

    // Top-Down In-Context Links & 2-Body Contact FEM
    pub link_src_comp: u32,
    pub link_tgt_comp: u32,
    pub link_target_param: String,
    pub link_scale: f64,
    pub link_offset_mm: f64,
    pub contact_mode: ContactMode,
    pub contact_force_y_n: f64,
    pub contact_pretension_n: f64,
    pub contact_result: Option<Result<MultiBodyContactResult, String>>,
    pub contact_snapshot_bindings: Vec<ContactBodyBindingSummary>,
    pub contact_composite_material_sha256: Option<String>,
    pub contact_composite_model_hash: Option<String>,
    pub nbody_contact_result: Option<Result<NBodyContactResult, String>>,
    pub nbody_snapshot_bindings: Vec<ContactBodyBindingSummary>,
    pub nbody_composite_material_sha256: Option<String>,
    pub nbody_composite_model_hash: Option<String>,
    pub last_export_error: Option<String>,
}

impl Default for AssemblyWorkspaceState {
    fn default() -> Self {
        let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        let a = asm.components.first().map(|c| c.id).unwrap_or(1);
        let b = asm.components.get(1).map(|c| c.id).unwrap_or(2);
        let mut cam = OrbitCamera::default();
        cam.distance = 280.0;
        Self {
            workspace_id: NEXT_ASSEMBLY_WORKSPACE_ID.fetch_add(1, Ordering::Relaxed),
            assembly: asm,
            assembly_out: None,
            selected_comp: Some(b),
            preview_camera: cam,
            fit_camera_on_next_solve: true,
            revision: 0,
            bvh_scene_epoch: 1,
            doc_generation: 1,
            solved_generation: 0,
            hidden_version: 0,
            solve_deflection_mm: 0.35,
            bvh_dirty_comp_ids: Vec::new(),
            bvh_dirty_all: true,
            part_intern_pool: PartInternPool::new(),
            last_doc_snapshot: None,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            gpu_mesh: Arc::new(RenderMesh::default()),
            gpu_instanced_batches: Arc::new(Vec::new()),
            instancing_stats: InstancingStats::default(),
            assembly_bvh: AssemblyBvh::new(),
            hidden_components: HashSet::new(),
            last_pick: None,
            gpu_revision: 1u64 << 62,
            gpu_selected_comp: None,
            display_mode: DisplayMode::ShadedWithEdges,
            show_grid: true,
            frustum_culling_enabled: true,
            lod_distance_mm: 850.0,
            lightweight_ldr_mode: false,
            last_cull_view_proj: None,
            last_viewport_aspect: 16.0 / 9.0,
            mate_pick_mode: false,
            picked_face_a: None,
            new_config_name: "Variante_1".into(),
            mate_comp_a: a,
            mate_comp_b: b,
            mate_choice: NewMateChoice::Concentric,
            mate_axis: MateAxis::Y,
            mate_value: 20.0,
            mate_limit_max_mm: 40.0,
            motion_kind: MotionKind::TranslateMm,
            motion_axis: MateAxis::Y,
            motion_start: 0.0,
            motion_end: 15.0,
            motion_steps: 6,
            motion_coverage_mode: MotionCoverageMode::ConservativeInterval,
            motion_target_comp_id: None,
            motion_use_custom_axis: false,
            motion_custom_origin_mm: [0.0, 0.0, 0.0],
            motion_custom_axis_dir: [0.0, 1.0, 0.0],
            motion_report: None,
            motion_captured_identity: None,
            motion_stale_reasons: Vec::new(),
            motion_job_running: false,
            motion_job_generation: 0,
            motion_preview_frame_idx: None,
            motion_last_discarded_notice: None,
            motion_last_error: None,
            last_synced_motion_identity_sha: None,
            link_src_comp: a,
            link_tgt_comp: b,
            link_target_param: "D_bohrung".into(),
            link_scale: 1.0,
            link_offset_mm: 0.0,
            contact_mode: ContactMode::Bonded,
            contact_force_y_n: -25_000.0,
            contact_pretension_n: 10_000.0,
            contact_result: None,
            contact_snapshot_bindings: Vec::new(),
            contact_composite_material_sha256: None,
            contact_composite_model_hash: None,
            nbody_contact_result: None,
            nbody_snapshot_bindings: Vec::new(),
            nbody_composite_material_sha256: None,
            nbody_composite_model_hash: None,
            last_export_error: None,
        }
    }
}

impl AssemblyWorkspaceState {
    /// Read-only reference to the current immutable solved assembly output snapshot.
    pub fn assembly_out(&self) -> Option<&AssemblyBuildOutput> {
        self.assembly_out.as_deref()
    }

    /// Cloned immutable `Arc<AssemblyBuildOutput>` handle to the current solved assembly snapshot.
    /// Cloning preserves immutability (`Arc::get_mut` returns `None` while held by workspace/BVH).
    pub fn assembly_out_arc(&self) -> Option<Arc<AssemblyBuildOutput>> {
        self.assembly_out.as_ref().map(Arc::clone)
    }

    /// Returns `true` if a solved output snapshot is currently published.
    pub fn has_solved_output(&self) -> bool {
        self.assembly_out.is_some()
    }

    /// Read-only view of the currently hidden component IDs.
    pub fn hidden_components(&self) -> &HashSet<u32> {
        &self.hidden_components
    }

    /// Returns `true` if `comp_id` is currently hidden in the viewport and BVH.
    pub fn is_component_hidden(&self, comp_id: u32) -> bool {
        self.hidden_components.contains(&comp_id)
    }

    /// Read-only reference to the cached two-level [`AssemblyBvh`].
    pub fn assembly_bvh(&self) -> &AssemblyBvh {
        &self.assembly_bvh
    }

    /// Current private monotone BVH scene-state epoch.
    pub fn bvh_scene_epoch(&self) -> u64 {
        self.bvh_scene_epoch
    }

    /// Current private monotone document-mutation generation.
    pub fn doc_generation(&self) -> u64 {
        self.doc_generation
    }

    /// Current private monotone solved-output publication generation.
    pub fn solved_generation(&self) -> u64 {
        self.solved_generation
    }

    /// Current private monotone visibility-set version.
    pub fn hidden_version(&self) -> u64 {
        self.hidden_version
    }

    /// Replaces the active assembly document (e.g. from `.hcproj` or MCP live-sync)
    /// without bumping `revision` (preventing GUI->MCP echo loops) and schedules a
    /// fresh 6-DOF solve + camera auto-fit on the next frame.
    pub fn load_assembly(&mut self, asm: AssemblyDocument) {
        let a = asm.components.first().map(|c| c.id).unwrap_or(1);
        let b = asm.components.get(1).map(|c| c.id).unwrap_or(a);
        self.assembly = asm;
        self.assembly_out = None;
        self.selected_comp = if self.assembly.components.is_empty() {
            None
        } else {
            Some(b)
        };
        self.mate_comp_a = a;
        self.mate_comp_b = b;
        self.picked_face_a = None;
        self.last_pick = None;
        self.hidden_components.clear();
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.doc_generation = self.doc_generation.saturating_add(1);
        self.solved_generation = self.solved_generation.saturating_add(1);
        self.hidden_version = self.hidden_version.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        self.last_doc_snapshot = None;
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.part_intern_pool.prune_expired();
        self.assembly_bvh.invalidate();
        self.link_src_comp = a;
        self.link_tgt_comp = b;
        self.motion_target_comp_id = None;
        self.motion_report = None;
        self.motion_captured_identity = None;
        self.motion_stale_reasons.clear();
        self.motion_job_running = false;
        self.motion_preview_frame_idx = None;
        self.motion_last_discarded_notice = None;
        self.motion_last_error = None;
        self.last_synced_motion_identity_sha = None;
        self.bump_motion_generation();
        self.contact_result = None;
        self.contact_snapshot_bindings.clear();
        self.contact_composite_material_sha256 = None;
        self.contact_composite_model_hash = None;
        self.nbody_contact_result = None;
        self.nbody_snapshot_bindings.clear();
        self.nbody_composite_material_sha256 = None;
        self.nbody_composite_model_hash = None;
        self.last_export_error = None;
        self.fit_camera_on_next_solve = true;
    }

    fn capture_workspace_snapshot(&mut self, reuse_cached_doc: bool) -> AssemblyWorkspaceSnapshot {
        let doc_arc = if reuse_cached_doc {
            if let Some((gen, ref cached)) = self.last_doc_snapshot {
                if gen == self.doc_generation {
                    Arc::clone(cached)
                } else {
                    let fresh = Arc::new(
                        self.assembly
                            .to_compact_snapshot(&mut self.part_intern_pool),
                    );
                    self.last_doc_snapshot = Some((self.doc_generation, Arc::clone(&fresh)));
                    fresh
                }
            } else {
                let fresh = Arc::new(
                    self.assembly
                        .to_compact_snapshot(&mut self.part_intern_pool),
                );
                self.last_doc_snapshot = Some((self.doc_generation, Arc::clone(&fresh)));
                fresh
            }
        } else {
            let fresh = Arc::new(
                self.assembly
                    .to_compact_snapshot(&mut self.part_intern_pool),
            );
            self.last_doc_snapshot = Some((self.doc_generation, Arc::clone(&fresh)));
            fresh
        };
        AssemblyWorkspaceSnapshot {
            assembly: doc_arc,
            hidden_components: self.hidden_components.clone(),
            selected_comp: self.selected_comp,
            doc_generation: self.doc_generation,
        }
    }

    fn push_undo_snapshot_inner(&mut self, reuse_cached_doc: bool) {
        const MAX_UNDO: usize = 64;
        let snap = self.capture_workspace_snapshot(reuse_cached_doc);
        if self.undo_stack.len() >= MAX_UNDO {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(snap);
        self.redo_stack.clear();
        if !reuse_cached_doc {
            self.last_doc_snapshot = None;
        }
    }

    /// Captures the current document/visibility/selection snapshot onto the undo stack
    /// (bounded to 64 entries, structurally sharing immutable `PartDocument` payloads)
    /// and clears the redo stack.
    pub fn push_undo_snapshot(&mut self) {
        self.push_undo_snapshot_inner(false);
    }

    pub fn can_undo(&self) -> bool {
        !self.undo_stack.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo_stack.is_empty()
    }

    /// Restores the previous workspace snapshot (pose, visibility, suppression, reparenting,
    /// exploded factor, mates, patterns, or part edits), bumping all BVH version tokens and
    /// immediately resyncing the solved output & BVH when a solved scene is active.
    pub fn undo(&mut self) -> bool {
        let Some(prev) = self.undo_stack.pop() else {
            return false;
        };
        let cur_doc_gen = self.doc_generation;
        let reuse = prev.doc_generation == cur_doc_gen;
        let cur_snap = self.capture_workspace_snapshot(reuse);
        self.redo_stack.push(cur_snap);
        self.restore_snapshot(prev, cur_doc_gen);
        true
    }

    /// Re-applies the most recently undone workspace snapshot and immediately resyncs BVH state.
    pub fn redo(&mut self) -> bool {
        let Some(next) = self.redo_stack.pop() else {
            return false;
        };
        let cur_doc_gen = self.doc_generation;
        let reuse = next.doc_generation == cur_doc_gen;
        let cur_snap = self.capture_workspace_snapshot(reuse);
        self.undo_stack.push(cur_snap);
        self.restore_snapshot(next, cur_doc_gen);
        true
    }

    fn restore_snapshot(&mut self, snap: AssemblyWorkspaceSnapshot, prev_doc_gen: u64) {
        let had_solved = self.assembly_out.is_some();
        let doc_changed = snap.doc_generation != prev_doc_gen;
        if doc_changed {
            self.assembly = snap.assembly.to_document();
        }
        self.last_doc_snapshot = Some((snap.doc_generation, Arc::clone(&snap.assembly)));
        self.hidden_components = snap.hidden_components;
        self.selected_comp = snap.selected_comp;
        self.doc_generation = snap.doc_generation;
        self.picked_face_a = None;
        self.last_pick = None;
        self.motion_job_running = false;
        self.bump_motion_generation();
        self.contact_result = None;
        self.contact_snapshot_bindings.clear();
        self.contact_composite_material_sha256 = None;
        self.contact_composite_model_hash = None;
        self.nbody_contact_result = None;
        self.nbody_snapshot_bindings.clear();
        self.nbody_composite_material_sha256 = None;
        self.nbody_composite_model_hash = None;
        self.last_export_error = None;
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.hidden_version = self.hidden_version.saturating_add(1);
        self.revision = self.revision.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        self.assembly_bvh.invalidate_scene_token();
        if doc_changed {
            self.solved_generation = self.solved_generation.saturating_add(1);
            if had_solved {
                let out = solve_assembly_with_mode(self);
                // Immutable shared snapshot + Weak ABA-free BVH token (BrepSolid inside is !Sync).
                #[allow(clippy::arc_with_non_send_sync)]
                {
                    self.assembly_out = Some(Arc::new(out));
                }
                self.rebuild_gpu_mesh();
            } else {
                self.assembly_out = None;
            }
        } else if had_solved {
            self.rebuild_gpu_mesh();
        }
        let _ = self.sync_motion_freshness();
    }

    /// Applies a newly solved [`AssemblyBuildOutput`] as an immutable `Arc` snapshot, bumping the
    /// BVH scene epoch and solved generation so the next sync updates the TLAS/BLAS cleanly with
    /// zero stale hits.
    #[allow(clippy::arc_with_non_send_sync)]
    pub fn apply_solved_output(&mut self, out: AssemblyBuildOutput) {
        self.apply_solved_output_arc(Arc::new(out));
    }

    /// Applies a pre-wrapped immutable `Arc<AssemblyBuildOutput>` snapshot (e.g. from an async
    /// solve worker), atomically bumping `solved_generation` & `bvh_scene_epoch` and marking the
    /// BVH dirty.
    pub fn apply_solved_output_arc(&mut self, out: Arc<AssemblyBuildOutput>) {
        self.assembly_out = Some(out);
        self.solved_generation = self.solved_generation.saturating_add(1);
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        self.last_pick = None;
    }

    /// Clears the published solved output snapshot and invalidates the BVH scene token (e.g.
    /// before a deferred LDR/full re-solve or after inserting a new toolbox component).
    pub fn clear_solved_output(&mut self) {
        self.assembly_out = None;
        self.solved_generation = self.solved_generation.saturating_add(1);
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        self.last_pick = None;
        self.assembly_bvh.invalidate_scene_token();
    }

    /// Solves the active assembly with `self.solve_deflection_mm` and immediately synchronizes
    /// both GPU batches and the two-level `AssemblyBvh`.
    pub fn resolve_and_sync(&mut self) -> Option<AssemblyBvhStats> {
        let out = solve_assembly_with_mode(self);
        self.apply_solved_output(out);
        self.rebuild_gpu_mesh();
        Some(self.assembly_bvh.stats())
    }

    /// Marks the entire scene dirty (e.g., after external document edits or TNP mutations).
    pub fn mark_scene_dirty(&mut self) {
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.doc_generation = self.doc_generation.saturating_add(1);
        self.last_doc_snapshot = None;
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        self.assembly_bvh.invalidate_scene_token();
        let _ = self.sync_motion_freshness();
    }

    /// Updates a top-level component's pose (with undo snapshot) and immediately resyncs the
    /// solved assembly & BVH when active.
    pub fn set_component_pose(
        &mut self,
        comp_id: u32,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
    ) -> bool {
        let exists = self.assembly.components.iter().any(|c| c.id == comp_id);
        if !exists {
            return false;
        }
        self.push_undo_snapshot();
        if let Some(comp) = self
            .assembly
            .components
            .iter_mut()
            .find(|c| c.id == comp_id)
        {
            comp.translation_mm = translation_mm;
            comp.rotation_deg = rotation_deg;
        }
        self.doc_generation = self.doc_generation.saturating_add(1);
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.revision = self.revision.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        if self.assembly_out.is_some() {
            let out = solve_assembly_with_mode(self);
            self.apply_solved_output(out);
            self.rebuild_gpu_mesh();
        }
        let _ = self.sync_motion_freshness();
        true
    }

    /// Toggles suppression for a top-level component (with undo snapshot) and resyncs BVH.
    pub fn set_component_suppressed(&mut self, comp_id: u32, suppressed: bool) -> bool {
        let Some(cur) = self
            .assembly
            .components
            .iter()
            .find(|c| c.id == comp_id)
            .map(|c| c.suppressed)
        else {
            return false;
        };
        if cur == suppressed {
            return false;
        }
        self.push_undo_snapshot();
        if let Some(comp) = self
            .assembly
            .components
            .iter_mut()
            .find(|c| c.id == comp_id)
        {
            comp.suppressed = suppressed;
        }
        self.doc_generation = self.doc_generation.saturating_add(1);
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.revision = self.revision.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        if self.assembly_out.is_some() {
            let out = solve_assembly_with_mode(self);
            self.apply_solved_output(out);
            self.rebuild_gpu_mesh();
        }
        let _ = self.sync_motion_freshness();
        true
    }

    /// Updates exploded-view factor (with undo snapshot) and immediately resyncs BVH.
    pub fn set_exploded_factor(&mut self, factor: f64) {
        if (self.assembly.exploded_factor - factor).abs() <= 1e-12 {
            return;
        }
        self.push_undo_snapshot();
        self.assembly.exploded_factor = factor;
        self.doc_generation = self.doc_generation.saturating_add(1);
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.revision = self.revision.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        if self.assembly_out.is_some() {
            let out = solve_assembly_with_mode(self);
            self.apply_solved_output(out);
            self.rebuild_gpu_mesh();
        }
        let _ = self.sync_motion_freshness();
    }

    /// Reparents a top-level component (`comp_id`) into a top-level SubAssembly (`target_sub_id`)
    /// with full undo history, version invalidation, and immediate BVH resync so picking reflects
    /// the new composed `f64` world transform (`M_sub * M_child`) immediately.
    pub fn reparent_component_into_subassembly(
        &mut self,
        comp_id: u32,
        target_sub_id: u32,
    ) -> Option<u32> {
        let snap = self.capture_workspace_snapshot(false);
        let new_child_id = self
            .assembly
            .reparent_component_into_subassembly(comp_id, target_sub_id)?;
        const MAX_UNDO: usize = 64;
        if self.undo_stack.len() >= MAX_UNDO {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(snap);
        self.redo_stack.clear();
        self.last_doc_snapshot = None;

        self.hidden_components.remove(&comp_id);
        if self.selected_comp == Some(comp_id) {
            self.selected_comp = Some(target_sub_id);
        }
        self.picked_face_a = None;
        self.last_pick = None;
        self.doc_generation = self.doc_generation.saturating_add(1);
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.hidden_version = self.hidden_version.saturating_add(1);
        self.revision = self.revision.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        self.assembly_bvh.invalidate_scene_token();
        if self.assembly_out.is_some() {
            let out = solve_assembly_with_mode(self);
            self.apply_solved_output(out);
            self.rebuild_gpu_mesh();
        }
        let _ = self.sync_motion_freshness();
        Some(new_child_id)
    }

    /// Reparents a child component (`child_id`) out of a SubAssembly (`sub_id`) back to the root
    /// assembly with undo history and immediate BVH resync.
    pub fn reparent_component_out_of_subassembly(
        &mut self,
        sub_id: u32,
        child_id: u32,
    ) -> Option<u32> {
        let snap = self.capture_workspace_snapshot(false);
        let new_top_id = self
            .assembly
            .reparent_component_out_of_subassembly(sub_id, child_id)?;
        const MAX_UNDO: usize = 64;
        if self.undo_stack.len() >= MAX_UNDO {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(snap);
        self.redo_stack.clear();
        self.last_doc_snapshot = None;

        self.picked_face_a = None;
        self.last_pick = None;
        self.doc_generation = self.doc_generation.saturating_add(1);
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.revision = self.revision.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        self.assembly_bvh.invalidate_scene_token();
        if self.assembly_out.is_some() {
            let out = solve_assembly_with_mode(self);
            self.apply_solved_output(out);
            self.rebuild_gpu_mesh();
        }
        let _ = self.sync_motion_freshness();
        Some(new_top_id)
    }

    /// Inserts a parametric DIN/ISO Toolbox standard part directly into the active assembly.
    pub fn insert_toolbox_component(&mut self, spec: &ToolboxSpec) -> Result<u32, String> {
        let part_doc = generate_toolbox_part_document(spec).map_err(|e| e.to_string())?;
        self.push_undo_snapshot();
        let offset_x = (self.assembly.components.len() as f64) * 55.0;
        let id = self.assembly.add_part_component(
            spec.display_name(),
            spec.part_number(),
            part_doc,
            [offset_x, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            self.assembly.components.is_empty(),
            [0.64, 0.68, 0.74],
        );
        self.selected_comp = Some(id);
        self.doc_generation = self.doc_generation.saturating_add(1);
        self.revision = self.revision.saturating_add(1);
        self.clear_solved_output();
        let _ = self.sync_motion_freshness();
        Ok(id)
    }

    fn clear_contact_fem_state(&mut self) {
        self.contact_result = None;
        self.contact_snapshot_bindings.clear();
        self.contact_composite_material_sha256 = None;
        self.contact_composite_model_hash = None;
        self.nbody_contact_result = None;
        self.nbody_snapshot_bindings.clear();
        self.nbody_composite_material_sha256 = None;
        self.nbody_composite_model_hash = None;
    }

    /// Explicitly assigns a user-chosen material override on component `comp_id` with full
    /// Undo/Redo support, binding external STEP / linked CAD files to their live SHA-256 bytes,
    /// invalidating stale contact FEM results, and immediately re-solving when active.
    pub fn assign_component_material_explicit(
        &mut self,
        comp_id: u32,
        material: MaterialKind,
    ) -> Result<Option<String>, String> {
        let pre_snap = self.capture_workspace_snapshot(false);
        let bound_sha = self
            .assembly
            .assign_component_material_explicit(comp_id, material)?;
        const MAX_UNDO: usize = 64;
        if self.undo_stack.len() >= MAX_UNDO {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(pre_snap);
        self.redo_stack.clear();
        self.last_doc_snapshot = None;
        self.doc_generation = self.doc_generation.saturating_add(1);
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.revision = self.revision.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        self.clear_contact_fem_state();
        self.last_export_error = None;
        if self.assembly_out.is_some() {
            let out = solve_assembly_with_mode(self);
            self.apply_solved_output(out);
            self.rebuild_gpu_mesh();
        }
        let _ = self.sync_motion_freshness();
        Ok(bound_sha)
    }

    /// Clears any explicit component-level material override and external SHA-256 source binding
    /// on `comp_id` with full Undo/Redo support, immediately re-solving when active.
    pub fn clear_component_material_override(&mut self, comp_id: u32) -> bool {
        let has_override = self
            .assembly
            .components
            .iter()
            .find(|c| c.id == comp_id)
            .is_some_and(|c| {
                c.material.is_some()
                    || self
                        .assembly
                        .component_material_source_bindings
                        .contains_key(&comp_id)
            });
        if !has_override {
            return false;
        }
        self.push_undo_snapshot();
        let cleared = self.assembly.clear_component_material_override(comp_id);
        if cleared {
            self.last_doc_snapshot = None;
            self.doc_generation = self.doc_generation.saturating_add(1);
            self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
            self.revision = self.revision.saturating_add(1);
            self.bvh_dirty_comp_ids.clear();
            self.bvh_dirty_all = true;
            self.clear_contact_fem_state();
            self.last_export_error = None;
            if self.assembly_out.is_some() {
                let out = solve_assembly_with_mode(self);
                self.apply_solved_output(out);
                self.rebuild_gpu_mesh();
            }
            let _ = self.sync_motion_freshness();
        }
        cleared
    }

    /// Fail-closed BOM CSV export (`0` bytes written & pre-existing sentinel untouched when
    /// `!all_materials_verified` or external CAD source drift is detected).
    pub fn export_bom_csv_to_path(&mut self, path: &Path) -> Result<usize, String> {
        let Some(out) = self.assembly_out_arc() else {
            let msg = "BOM CSV Export blockiert: Baugruppe noch nicht geloest.".to_string();
            self.last_export_error = Some(msg.clone());
            return Err(msg);
        };
        match out.export_bom_csv_checked(path) {
            Ok(bytes) => {
                self.last_export_error = None;
                Ok(bytes)
            }
            Err(err) => {
                self.last_export_error = Some(err.clone());
                Err(err)
            }
        }
    }

    /// Fail-closed BOM + mass JSON export (`0` bytes written & pre-existing sentinel untouched
    /// when `!all_materials_verified` or external CAD source drift is detected).
    pub fn export_bom_json_to_path(&mut self, path: &Path) -> Result<usize, String> {
        let Some(out) = self.assembly_out_arc() else {
            let msg = "BOM JSON Export blockiert: Baugruppe noch nicht geloest.".to_string();
            self.last_export_error = Some(msg.clone());
            return Err(msg);
        };
        match out.export_bom_json_checked(path) {
            Ok(bytes) => {
                self.last_export_error = None;
                Ok(bytes)
            }
            Err(err) => {
                self.last_export_error = Some(err.clone());
                Err(err)
            }
        }
    }

    /// Fail-closed URDF export (`0` bytes written, no `_meshes` directory created, and pre-existing
    /// sentinel untouched when `!all_materials_verified` or source drift is detected).
    pub fn export_urdf_to_path(&mut self, path: &Path) -> Result<UrdfExportReport, String> {
        let Some(out) = self.assembly_out_arc() else {
            let msg = "URDF Export blockiert: Baugruppe noch nicht geloest.".to_string();
            self.last_export_error = Some(msg.clone());
            return Err(msg);
        };
        match out.export_urdf(&self.assembly, path) {
            Ok(rep) => {
                self.last_export_error = None;
                Ok(rep)
            }
            Err(err) => {
                self.last_export_error = Some(err.clone());
                Err(err)
            }
        }
    }

    /// Fail-closed assembly mass-report JSON export (`0` bytes written & pre-existing sentinel
    /// untouched when `!all_materials_verified`, `verified_total_mass_grams.is_none()`,
    /// `verified_center_of_gravity_mm.is_none()`, or external CAD source drift is detected).
    pub fn export_mass_report_to_path(&mut self, path: &Path) -> Result<usize, String> {
        let Some(out) = self.assembly_out_arc() else {
            let msg = "Massebericht-Export blockiert: Baugruppe noch nicht geloest.".to_string();
            self.last_export_error = Some(msg.clone());
            return Err(msg);
        };
        if !out.all_materials_verified
            || out.has_any_material_source_drift()
            || out.verified_total_mass_grams.is_none()
            || out.verified_center_of_gravity_mm.is_none()
            || out.bom.iter().any(|b| !b.is_mass_verified())
        {
            let detail = if !out.unverified_material_components.is_empty() {
                out.unverified_material_components.join("; ")
            } else if !out.material_warnings.is_empty() {
                out.material_warnings.join("; ")
            } else {
                "Baugruppe enthaelt unbestaetigte oder abgewichene Werkstoffe".to_string()
            };
            let msg = format!(
                "Massebericht-Export gesperrt (fail-closed): Werkstoff-Provenienz nicht verifiziert — {detail}"
            );
            self.last_export_error = Some(msg.clone());
            return Err(msg);
        }
        if std::fs::symlink_metadata(path).is_ok_and(|m| m.file_type().is_symlink()) {
            let msg = format!(
                "Massebericht-Export abgelehnt: Zielpfad '{}' ist ein Symlink",
                path.display()
            );
            self.last_export_error = Some(msg.clone());
            return Err(msg);
        }
        let verified_mass_kg = out.verified_total_mass_grams.map(|g| g / 1000.0);
        let leaves: Vec<serde_json::Value> = out
            .component_parts
            .iter()
            .map(|p| {
                serde_json::json!({
                    "leaf_id": p.leaf_id,
                    "name": p.name,
                    "part_number": p.part_number,
                    "material_status": p.material_status,
                    "verified_material": p.verified_material,
                    "verified_mass_grams": p.verified_mass_grams,
                    "material_provenance_sha256": p.material_provenance_sha256,
                    "source_sha256": p.source_sha256,
                    "sidecar_sha256": p.sidecar_sha256,
                    "source_drift_detected": p.source_drift_detected,
                })
            })
            .collect();
        let report = serde_json::json!({
            "report_kind": "assembly_mass_report",
            "assembly_name": self.assembly.name,
            "all_materials_verified": out.all_materials_verified,
            "has_material_source_drift": false,
            "unverified_material_components": out.unverified_material_components,
            "verified_total_mass_grams": out.verified_total_mass_grams,
            "verified_mass_kg": verified_mass_kg,
            "verified_center_of_gravity_mm": out.verified_center_of_gravity_mm,
            "bom": out.bom,
            "leaves": leaves,
        });
        let serialized = serde_json::to_string_pretty(&report)
            .map_err(|e| format!("Massebericht JSON-Serialisierung fehlgeschlagen: {e}"))?;
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            std::fs::create_dir_all(parent).map_err(|e| {
                format!("Massebericht Zielverzeichnis konnte nicht erstellt werden: {e}")
            })?;
        }
        std::fs::write(path, serialized.as_bytes()).map_err(|e| {
            format!(
                "Massebericht konnte nicht nach '{}' geschrieben werden: {e}",
                path.display()
            )
        })?;
        self.last_export_error = None;
        Ok(serialized.len())
    }

    /// Geometry-only assembly STEP export — intentionally remains usable even when
    /// `!all_materials_verified` (never blocked by a blanket material gate).
    pub fn export_assembly_step_to_path(&mut self, path: &Path) -> Result<(), String> {
        let Some(out) = self.assembly_out_arc() else {
            let msg = "Assembly STEP Export fehlgeschlagen: Baugruppe noch nicht geloest.".into();
            self.last_export_error = Some(msg);
            return Err(
                "Assembly STEP Export fehlgeschlagen: Baugruppe noch nicht geloest.".into(),
            );
        };
        match out.export_assembly_step(path, &self.assembly.name) {
            Ok(()) => {
                self.last_export_error = None;
                Ok(())
            }
            Err(e) => {
                let msg = format!("Assembly STEP Export fehlgeschlagen: {e}");
                self.last_export_error = Some(msg.clone());
                Err(msg)
            }
        }
    }

    /// Geometry-only assembly STL export — intentionally remains usable even when
    /// `!all_materials_verified` (never blocked by a blanket material gate).
    pub fn export_assembly_stl_to_path(&mut self, path: &Path) -> Result<(), String> {
        let Some(out) = self.assembly_out_arc() else {
            let msg =
                "Assembly STL Export fehlgeschlagen: Baugruppe noch nicht geloest.".to_string();
            self.last_export_error = Some(msg.clone());
            return Err(msg);
        };
        let Some(ref compound) = out.compound_solid else {
            let msg = "Assembly STL Export fehlgeschlagen: Kein 3D-Compound-Solid vorhanden (ggf. LDR-Modus deaktivieren).".to_string();
            self.last_export_error = Some(msg.clone());
            return Err(msg);
        };
        let defl = self.solve_deflection_mm.clamp(0.01, 2.0);
        match compound.export_stl(path, defl) {
            Ok(()) => {
                self.last_export_error = None;
                Ok(())
            }
            Err(e) => {
                let msg = format!("Assembly STL Export fehlgeschlagen: {e}");
                self.last_export_error = Some(msg.clone());
                Err(msg)
            }
        }
    }

    /// Runs authoritative 2-body pair contact FEM strictly bound to each leaf's verified material
    /// via [`MultiBodyContactSnapshot::capture_pair_from_assembly`] +
    /// [`run_multibody_contact_on_snapshot`]. Eliminates hardcoded Steel and active-part leakage,
    /// failing closed on any unverified, unknown, or drifted leaf while keeping geometry editable.
    pub fn run_pair_contact_fem(&mut self) -> Result<MultiBodyContactResult, String> {
        let Some(out) = self.assembly_out_arc() else {
            let msg = "Kontakt-FEM abgelehnt: Baugruppe noch nicht geloest.".to_string();
            self.contact_snapshot_bindings.clear();
            self.contact_composite_material_sha256 = None;
            self.contact_composite_model_hash = None;
            self.contact_result = Some(Err(msg.clone()));
            return Err(msg);
        };
        let Some(ia) = resolve_part_index_for_component(&out, self.mate_comp_a) else {
            let msg =
                "Kontakt-FEM: bitte 2 verschiedene aktive Komponenten (A & B) waehlen".to_string();
            self.contact_snapshot_bindings.clear();
            self.contact_composite_material_sha256 = None;
            self.contact_composite_model_hash = None;
            self.contact_result = Some(Err(msg.clone()));
            return Err(msg);
        };
        let Some(ib) = resolve_part_index_for_component(&out, self.mate_comp_b) else {
            let msg =
                "Kontakt-FEM: bitte 2 verschiedene aktive Komponenten (A & B) waehlen".to_string();
            self.contact_snapshot_bindings.clear();
            self.contact_composite_material_sha256 = None;
            self.contact_composite_model_hash = None;
            self.contact_result = Some(Err(msg.clone()));
            return Err(msg);
        };
        let snap = match MultiBodyContactSnapshot::capture_pair_from_assembly(
            &self.assembly.name,
            &out,
            ia,
            ib,
        ) {
            Ok(s) => s,
            Err(e) => {
                self.contact_snapshot_bindings.clear();
                self.contact_composite_material_sha256 = None;
                self.contact_composite_model_hash = None;
                self.contact_result = Some(Err(e.clone()));
                return Err(e);
            }
        };
        let bindings = snap.body_bindings();
        let Some(first_binding) = bindings.first() else {
            let msg = "Kontakt-FEM Snapshot enthaelt keine Koerper.".to_string();
            self.contact_snapshot_bindings.clear();
            self.contact_composite_material_sha256 = None;
            self.contact_composite_model_hash = None;
            self.contact_result = Some(Err(msg.clone()));
            return Err(msg);
        };
        let base_cfg = FemConfig {
            grid_resolution: 5,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, self.contact_force_y_n, 0.0],
            material: first_binding.material,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let cfg = MultiBodyContactFemConfig::from_fem_config(
            base_cfg,
            self.contact_mode,
            [0.0, 1.0, 0.0],
            2.0,
            self.contact_pretension_n,
        );
        let res = run_multibody_contact_on_snapshot(&snap, &cfg, &JobContext::new());
        match res {
            Ok(cr) => {
                self.contact_snapshot_bindings = bindings;
                self.contact_composite_material_sha256 =
                    Some(snap.composite_material_sha256().to_string());
                self.contact_composite_model_hash = Some(snap.composite_model_hash().to_string());
                self.contact_result = Some(Ok(cr.clone()));
                Ok(cr)
            }
            Err(e) => {
                self.contact_snapshot_bindings.clear();
                self.contact_composite_material_sha256 = None;
                self.contact_composite_model_hash = None;
                self.contact_result = Some(Err(e.clone()));
                Err(e)
            }
        }
    }

    /// Runs authoritative all-body N-body assembly contact FEM strictly bound to every built leaf's
    /// verified material via [`MultiBodyContactSnapshot::capture_from_assembly_authoritative`] +
    /// [`run_nbody_contact_on_snapshot`]. Eliminates hardcoded Steel and active-part leakage,
    /// failing closed on ANY unverified, unknown, or drifted leaf while keeping geometry editable.
    pub fn run_nbody_contact_fem(&mut self) -> Result<NBodyContactResult, String> {
        let Some(out) = self.assembly_out_arc() else {
            let msg = "N-Koerper Kontakt-FEM abgelehnt: Baugruppe noch nicht geloest.".to_string();
            self.nbody_snapshot_bindings.clear();
            self.nbody_composite_material_sha256 = None;
            self.nbody_composite_model_hash = None;
            self.nbody_contact_result = Some(Err(msg.clone()));
            return Err(msg);
        };
        let snap = match MultiBodyContactSnapshot::capture_from_assembly_authoritative(
            &self.assembly.name,
            &out,
        ) {
            Ok(s) => s,
            Err(e) => {
                self.nbody_snapshot_bindings.clear();
                self.nbody_composite_material_sha256 = None;
                self.nbody_composite_model_hash = None;
                self.nbody_contact_result = Some(Err(e.clone()));
                return Err(e);
            }
        };
        let n = snap.body_count();
        let fix_i = resolve_part_index_for_component(&out, self.mate_comp_a)
            .filter(|&i| i < n)
            .unwrap_or(0);
        let mut load_i = resolve_part_index_for_component(&out, self.mate_comp_b)
            .filter(|&i| i < n)
            .unwrap_or_else(|| n.saturating_sub(1));
        if load_i == fix_i && n >= 2 {
            load_i = if fix_i == 0 { 1 } else { 0 };
        }
        let bindings = snap.body_bindings();
        let Some(first_binding) = bindings.first() else {
            let msg = "N-Koerper Kontakt-FEM Snapshot enthaelt keine Koerper.".to_string();
            self.nbody_snapshot_bindings.clear();
            self.nbody_composite_material_sha256 = None;
            self.nbody_composite_model_hash = None;
            self.nbody_contact_result = Some(Err(msg.clone()));
            return Err(msg);
        };
        let base_cfg = FemConfig {
            grid_resolution: 5,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, self.contact_force_y_n, 0.0],
            material: first_binding.material,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let mut cfg = MultiBodyContactFemConfig::from_fem_config(
            base_cfg,
            self.contact_mode,
            [0.0, 1.0, 0.0],
            2.0,
            self.contact_pretension_n,
        );
        cfg.fixed_body_index = fix_i;
        cfg.loaded_body_index = load_i;
        let res = run_nbody_contact_on_snapshot(&snap, &cfg, &JobContext::new());
        match res {
            Ok(nr) => {
                self.nbody_snapshot_bindings = bindings;
                self.nbody_composite_material_sha256 =
                    Some(snap.composite_material_sha256().to_string());
                self.nbody_composite_model_hash = Some(snap.composite_model_hash().to_string());
                self.nbody_contact_result = Some(Ok(nr.clone()));
                Ok(nr)
            }
            Err(e) => {
                self.nbody_snapshot_bindings.clear();
                self.nbody_composite_material_sha256 = None;
                self.nbody_composite_model_hash = None;
                self.nbody_contact_result = Some(Err(e.clone()));
                Err(e)
            }
        }
    }

    /// Toggles viewport visibility for a resolved assembly component, updating GPU batches
    /// and incrementally refitting the affected Assembly TLAS nodes in O(log N) while reusing
    /// 100% of cached per-geometry BLASes.
    pub fn set_component_visibility(&mut self, comp_id: u32, visible: bool) {
        let would_change = if visible {
            self.hidden_components.contains(&comp_id)
        } else {
            !self.hidden_components.contains(&comp_id)
        };
        if !would_change {
            return;
        }
        self.push_undo_snapshot_inner(true);
        if visible {
            self.hidden_components.remove(&comp_id);
        } else {
            self.hidden_components.insert(comp_id);
        }
        self.hidden_version = self.hidden_version.saturating_add(1);
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.revision = self.revision.saturating_add(1);
        if !self.bvh_dirty_all && !self.bvh_dirty_comp_ids.contains(&comp_id) {
            self.bvh_dirty_comp_ids.push(comp_id);
        }
        self.rebuild_gpu_mesh();
    }

    /// Atomically replaces the entire hidden-component set (of any cardinality, including `> 64`),
    /// recording an undo snapshot, bumping private version counters, invalidating the BVH scene
    /// token, and resyncing GPU batches and TLAS while reusing 100% of cached BLASes.
    pub fn set_hidden_components(&mut self, hidden: HashSet<u32>) {
        if self.hidden_components == hidden {
            return;
        }
        self.push_undo_snapshot_inner(true);
        self.hidden_components = hidden;
        self.hidden_version = self.hidden_version.saturating_add(1);
        self.bvh_scene_epoch = self.bvh_scene_epoch.saturating_add(1);
        self.revision = self.revision.saturating_add(1);
        self.bvh_dirty_comp_ids.clear();
        self.bvh_dirty_all = true;
        self.assembly_bvh.invalidate_scene_token();
        self.rebuild_gpu_mesh();
    }

    /// Makes all assembly components visible again (no-op when none are hidden), recording an undo
    /// snapshot and resyncing GPU batches & BVH cleanly.
    pub fn clear_hidden_components(&mut self) {
        if self.hidden_components.is_empty() {
            return;
        }
        self.set_hidden_components(HashSet::new());
    }

    #[inline]
    fn current_bvh_version_stamp(&self) -> AssemblyBvhVersionStamp {
        AssemblyBvhVersionStamp {
            workspace_id: self.workspace_id,
            scene_epoch: self.bvh_scene_epoch,
            doc_revision: self.revision,
            solved_generation: self.solved_generation,
            hidden_version: self.hidden_version,
            hidden_len: self.hidden_components.len(),
        }
    }

    /// Synchronizes the cached BLAS/TLAS `AssemblyBvh` against the current immutable solved snapshot:
    /// - Warm unchanged scene -> O(1) `CacheHit` bound to immutable `Arc` identity & private counters.
    /// - Small dirty component set on same immutable snapshot -> O(K log N) incremental TLAS refit.
    /// - Any snapshot replacement / batch visibility / topology change -> full O(N) sync reusing BLASes.
    pub fn sync_assembly_bvh(&mut self) -> Option<AssemblyBvhStats> {
        let out_arc = self.assembly_out.as_ref()?;
        let stamp = self.current_bvh_version_stamp();
        let stats = if !self.bvh_dirty_all && !self.bvh_dirty_comp_ids.is_empty() {
            let dirty = std::mem::take(&mut self.bvh_dirty_comp_ids);
            self.assembly_bvh.sync_dirty_components_with_token(
                out_arc,
                &self.hidden_components,
                &dirty,
                stamp,
            )
        } else {
            self.bvh_dirty_all = false;
            self.bvh_dirty_comp_ids.clear();
            self.assembly_bvh
                .sync_with_token(out_arc, &self.hidden_components, stamp)
        };
        Some(stats)
    }

    /// Explicit full O(N) BVH validation sync across every visible leaf, mesh digest, and hidden ID,
    /// re-binding the workspace's immutable scene token afterward.
    pub fn sync_assembly_bvh_full_validate(&mut self) -> Option<AssemblyBvhStats> {
        let out_arc = self.assembly_out.as_ref()?;
        self.bvh_dirty_all = false;
        self.bvh_dirty_comp_ids.clear();
        let stamp = self.current_bvh_version_stamp();
        let stats =
            self.assembly_bvh
                .sync(out_arc.as_ref(), &self.hidden_components, self.revision);
        self.assembly_bvh.record_synced_token(out_arc, stamp);
        Some(stats)
    }

    /// Picks the nearest visible assembly surface via the cached two-level `AssemblyBvh` using
    /// exact analytical `f64` camera rays (`OrbitCamera::screen_ray_rel_f64`).
    pub fn pick_assembly_face_at(
        &mut self,
        u: f32,
        v: f32,
        aspect: f32,
    ) -> Option<AssemblyFacePick> {
        self.sync_assembly_bvh()?;
        self.assembly_bvh
            .raycast_camera_f64(&self.preview_camera, u, v, aspect)
            .map(AssemblyFacePick::from)
    }

    /// Rebuilds the deduplicated GPU-instanced batches and wireframe edge mesh for the
    /// hardware-accelerated `wgpu` 3D assembly viewport (1 draw call per unique part geometry).
    pub fn rebuild_gpu_mesh(&mut self) {
        let Some(out) = self.assembly_out_arc() else {
            self.gpu_mesh = Arc::new(RenderMesh::default());
            self.gpu_instanced_batches = Arc::new(Vec::new());
            self.instancing_stats = InstancingStats::default();
            self.assembly_bvh.invalidate();
            self.gpu_revision = (1u64 << 62) | ((self.gpu_revision + 1) & ((1u64 << 62) - 1));
            self.gpu_selected_comp = self.selected_comp;
            self.last_cull_view_proj = None;
            return;
        };
        let aspect = self.last_viewport_aspect.clamp(0.2, 5.0);
        let fo = self.preview_camera.floating_origin_frame(aspect);
        let vp_arr = fo.view_proj_rel.to_cols_array_2d();
        let (batches, edge_mesh, stats) = build_culled_lod_assembly_batches_with_visibility(
            out.as_ref(),
            &self.assembly,
            &self.hidden_components,
            self.selected_comp,
            &self.preview_camera,
            aspect,
            self.lod_distance_mm,
            self.frustum_culling_enabled,
        );
        self.gpu_mesh = Arc::new(edge_mesh);
        self.gpu_instanced_batches = Arc::new(batches);
        self.instancing_stats = stats;
        let _ = self.sync_assembly_bvh();
        self.gpu_revision = (1u64 << 62) | ((self.gpu_revision + 1) & ((1u64 << 62) - 1));
        self.gpu_selected_comp = self.selected_comp;
        self.last_cull_view_proj = Some(vp_arr);
    }

    /// Resolves the effective target component ID for motion studies: uses explicit
    /// `motion_target_comp_id` when set (failing closed to `None` if that component was deleted),
    /// otherwise falls back cleanly to `selected_comp`, the first unfixed non-suppressed
    /// component, the first unfixed component, or the first component.
    pub fn resolved_motion_target_id(&self) -> Option<ComponentId> {
        if let Some(explicit_id) = self.motion_target_comp_id {
            return self
                .assembly
                .components
                .iter()
                .find(|c| c.id == explicit_id)
                .map(|c| c.id);
        }
        self.selected_comp
            .filter(|cid| self.assembly.components.iter().any(|c| c.id == *cid))
            .or_else(|| {
                self.assembly
                    .components
                    .iter()
                    .find(|c| !c.fixed && !c.suppressed)
                    .map(|c| c.id)
            })
            .or_else(|| {
                self.assembly
                    .components
                    .iter()
                    .find(|c| !c.fixed)
                    .map(|c| c.id)
            })
            .or_else(|| self.assembly.components.first().map(|c| c.id))
    }

    /// Validates all live motion-study inputs (unambiguous target `ComponentId`, finite range,
    /// step count `2..=360`, finite non-zero `f64` axis origin/direction, and coverage mode) and
    /// builds a deterministic [`MotionStudyConfig`].
    pub fn build_motion_study_config(&self) -> Result<MotionStudyConfig, String> {
        let target_comp = if let Some(explicit_id) = self.motion_target_comp_id {
            self.assembly
                .components
                .iter()
                .find(|c| c.id == explicit_id)
                .ok_or_else(|| {
                    format!(
                        "Ausgewaehlte Zielkomponente #{explicit_id} existiert nicht mehr in der Baugruppe."
                    )
                })?
        } else {
            let fallback_id = self
                .resolved_motion_target_id()
                .ok_or_else(|| "Keine Zielkomponente in der Baugruppe vorhanden.".to_string())?;
            self.assembly
                .components
                .iter()
                .find(|c| c.id == fallback_id)
                .ok_or_else(|| {
                    format!("Zielkomponente #{fallback_id} konnte nicht aufgeloest werden.")
                })?
        };

        if !self.motion_start.is_finite() || !self.motion_end.is_finite() {
            return Err(
                "Ungueltiger Bewegungsbereich: Start- und Endwert muessen endlich (kein NaN/Inf) sein."
                    .to_string(),
            );
        }

        if !(2..=360).contains(&self.motion_steps) {
            return Err(format!(
                "Ungueltige Schrittanzahl {}: erlaubt sind 2 bis 360 Schritte.",
                self.motion_steps
            ));
        }

        let (axis_origin, raw_dir) = if self.motion_use_custom_axis {
            (self.motion_custom_origin_mm, self.motion_custom_axis_dir)
        } else {
            (target_comp.translation_mm, self.motion_axis.unit_vec())
        };

        if !axis_origin.iter().all(|v| v.is_finite()) {
            return Err(
                "Ungueltiger Achsen-Ursprung: alle Koordinaten muessen endlich (kein NaN/Inf) sein."
                    .to_string(),
            );
        }
        if !raw_dir.iter().all(|v| v.is_finite()) {
            return Err(
                "Ungueltige Achsen-Richtung: alle Komponenten muessen endlich (kein NaN/Inf) sein."
                    .to_string(),
            );
        }
        let dir_norm =
            (raw_dir[0] * raw_dir[0] + raw_dir[1] * raw_dir[1] + raw_dir[2] * raw_dir[2]).sqrt();
        if !dir_norm.is_finite() || dir_norm <= 1e-12 {
            return Err(
                "Ungueltige Achsen-Richtung: Richtungsvektor darf nicht der Nullvektor sein."
                    .to_string(),
            );
        }
        let axis_dir = [
            raw_dir[0] / dir_norm,
            raw_dir[1] / dir_norm,
            raw_dir[2] / dir_norm,
        ];

        let mut cfg = MotionStudyConfig::for_component_id(
            target_comp.id,
            axis_origin,
            axis_dir,
            self.motion_kind,
            self.motion_start,
            self.motion_end,
            self.motion_steps,
        );
        cfg.coverage_mode = self.motion_coverage_mode;
        Ok(cfg)
    }

    /// Computes the live content-addressed [`MotionStudyRequestIdentity`] for the current assembly
    /// document, solved baseline output, and motion-study controls. Returns `None` when live inputs
    /// are invalid.
    pub fn compute_live_motion_identity(&self) -> Option<MotionStudyRequestIdentity> {
        let cfg = self.build_motion_study_config().ok()?;
        Some(MotionStudyRequestIdentity::compute(
            &self.assembly,
            self.assembly_out(),
            &cfg,
        ))
    }

    /// Synchronizes [`Self::motion_stale_reasons`] against [`Self::compute_live_motion_identity`]
    /// immediately before rendering or after external mutations (Undo/Redo, assembly edits, file
    /// open/switch).
    ///
    /// Returns `true` whenever the live identity drifted since the previous sync OR an installed
    /// `motion_report` is currently stale against live inputs/assembly.
    pub fn sync_motion_freshness(&mut self) -> bool {
        let live_cfg_res = self.build_motion_study_config();
        let live_identity = live_cfg_res.as_ref().ok().map(|cfg| {
            MotionStudyRequestIdentity::compute(&self.assembly, self.assembly_out(), cfg)
        });
        let live_sha = live_identity.as_ref().map(|id| id.combined_sha256.clone());

        let new_reasons = if self.motion_report.is_some() {
            match (&self.motion_captured_identity, &live_identity) {
                (Some(captured), Some(live)) => {
                    if captured == live {
                        Vec::new()
                    } else {
                        let mut reasons = captured.diff_reasons_de(live);
                        if reasons.is_empty() {
                            reasons.push(
                                "Baugruppe, Ausgangspose oder Studienparameter wurden geaendert."
                                    .to_string(),
                            );
                        }
                        reasons
                    }
                }
                (Some(_), None) => {
                    let err_msg = live_cfg_res
                        .err()
                        .unwrap_or_else(|| "Ungueltige Bewegungsstudien-Eingaben.".to_string());
                    vec![format!("Aktuelle Studien-Eingaben ungueltig: {err_msg}")]
                }
                (None, _) => vec![
                    "Bewegungsstudien-Bericht ohne verifizierten Anforderungs-Fingerabdruck (Identity)."
                        .to_string(),
                ],
            }
        } else {
            Vec::new()
        };

        let sha_drifted = self.last_synced_motion_identity_sha.is_some()
            && self.last_synced_motion_identity_sha != live_sha;
        self.last_synced_motion_identity_sha = live_sha;
        self.motion_stale_reasons = new_reasons;
        sha_drifted || !self.motion_stale_reasons.is_empty()
    }

    /// Single fail-closed gate deciding whether `frame_index` from [`Self::motion_report`] may be
    /// applied to the live assembly via `ApplyMotionPreviewPose`.
    pub fn can_apply_motion_preview_frame(&self, frame_index: usize) -> Result<(), String> {
        if self.motion_job_running {
            return Err(
                "Laufende Hintergrund-Bewegungsstudie abwarten oder abbrechen.".to_string(),
            );
        }
        if !self.motion_stale_reasons.is_empty() {
            return Err(
                "Bewegungsstudie ist VERALTET / STALE — bitte zuerst neu berechnen.".to_string(),
            );
        }
        let Some(ref report) = self.motion_report else {
            return Err("Kein Bewegungsstudien-Bericht vorhanden.".to_string());
        };
        let Some(ref captured) = self.motion_captured_identity else {
            return Err("Bericht hat keinen verifizierten Identitaets-Nachweis.".to_string());
        };
        let Some(live) = self.compute_live_motion_identity() else {
            return Err("Aktuelle Bewegungsstudien-Eingaben sind ungueltig.".to_string());
        };
        if captured != &live {
            return Err(
                "Bewegungsstudie ist VERALTET / STALE — Live-Zustand weicht ab.".to_string(),
            );
        }
        if matches!(
            report.status,
            MotionStudyStatus::Failed | MotionStudyStatus::Cancelled
        ) {
            return Err(format!(
                "Uebernahme fuer Status '{}' gesperrt.",
                report.status.label_de()
            ));
        }
        let Some(frame) = report.frames.get(frame_index) else {
            return Err(format!(
                "Vorschau-Frame #{} existiert nicht im Bericht.",
                frame_index + 1
            ));
        };
        if !frame.valid {
            let reason = frame
                .invalid_reason
                .as_deref()
                .unwrap_or("Frame nicht kinematisch verifiziert");
            return Err(format!(
                "Vorschau-Frame #{} ist ungueltig: {reason}",
                frame_index + 1
            ));
        }
        Ok(())
    }

    /// Installs a freshly completed background [`MotionStudyReport`] together with its captured
    /// [`MotionStudyRequestIdentity`], updating preview selection and immediately checking
    /// freshness against the live assembly.
    pub fn install_motion_study_report(
        &mut self,
        report: MotionStudyReport,
        identity: MotionStudyRequestIdentity,
    ) {
        self.motion_job_running = false;
        self.motion_last_discarded_notice = None;
        self.motion_last_error = if report.status == MotionStudyStatus::Failed {
            if !report.unverified_reasons.is_empty() {
                Some(report.unverified_reasons.join(" | "))
            } else if !report.warnings.is_empty() {
                Some(report.warnings.join(" | "))
            } else {
                Some("Bewegungsstudie fehlgeschlagen.".to_string())
            }
        } else {
            None
        };
        self.motion_preview_frame_idx = report.frames.iter().position(|f| f.valid);
        self.motion_captured_identity = Some(identity.clone());
        self.motion_report = Some(report);
        self.motion_stale_reasons.clear();
        self.last_synced_motion_identity_sha = Some(identity.combined_sha256);
        let _ = self.sync_motion_freshness();
    }

    /// Records cancellation of an in-flight background motion study without modifying assembly
    /// geometry or Undo/Redo history.
    pub fn mark_motion_study_cancelled(&mut self, notice: impl Into<String>) {
        self.motion_job_running = false;
        self.motion_last_discarded_notice = Some(notice.into());
    }

    /// Monotonically bumps [`Self::motion_job_generation`] to supersede any older in-flight
    /// background motion-study job and returns the new generation token.
    pub fn bump_motion_generation(&mut self) -> u64 {
        self.motion_job_generation = self.motion_job_generation.wrapping_add(1).max(1);
        self.motion_job_generation
    }
}

#[derive(Debug, Clone, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum AssemblyUiAction {
    None,
    OpenCalculixLabFromAssembly,
    OpenAssemblyDrawing,
    RunMotionStudy {
        config: MotionStudyConfig,
        identity: MotionStudyRequestIdentity,
    },
    CancelMotionStudy,
    ApplyMotionPreviewPose {
        frame_index: usize,
    },
}

fn resolve_part_index_for_component(out: &AssemblyBuildOutput, comp_id: u32) -> Option<usize> {
    let exact_prefix = format!("root/comp_{comp_id}#");
    let nested_prefix = format!("root/comp_{comp_id}/");
    if let Some(pos) = out
        .component_parts
        .iter()
        .position(|p| p.leaf_id.starts_with(&exact_prefix) || p.leaf_id.starts_with(&nested_prefix))
    {
        return Some(pos);
    }
    out.components
        .iter()
        .position(|c| c.id == comp_id)
        .filter(|&i| i < out.component_parts.len())
}

fn format_per_leaf_contact_bindings(bindings: &[ContactBodyBindingSummary]) -> String {
    bindings
        .iter()
        .enumerate()
        .map(|(idx, b)| {
            let lid = b.leaf_id.as_deref().unwrap_or("-");
            format!("[{idx}] {} ({lid}): {}", b.name, b.material.name())
        })
        .collect::<Vec<_>>()
        .join(" | ")
}

fn format_assembly_unverified_export_reason(
    out: &AssemblyBuildOutput,
    export_kind: &str,
) -> String {
    let detail = if !out.unverified_material_components.is_empty() {
        out.unverified_material_components.join("; ")
    } else if !out.material_warnings.is_empty() {
        out.material_warnings.join("; ")
    } else {
        "Baugruppe enthaelt unbestaetigte oder abgewichene Werkstoffe".to_string()
    };
    format!(
        "{export_kind} gesperrt (fail-closed): Werkstoff-Provenienz nicht verifiziert — {detail}"
    )
}

/// Formats an explicit, honest contact history-model banner for Desktop readouts so a monotonic
/// single-shot regularized solve (`path_history_supported == false`) is NEVER presented as a
/// path-dependent multi-step unloading/recontact contact history.
pub(crate) fn format_contact_history_badge(
    contact_history_model: &str,
    path_history_supported: bool,
) -> String {
    if path_history_supported {
        format!(
            "Kontakt-Historie: Inkrementelles Return-Mapping ({contact_history_model}, path_history_supported=true | SPD-Tangente ohne unsym. Normal-Tangential-Kopplung, Kleingleiten)"
        )
    } else {
        format!(
            "Kontakt-Historie: Monoton-Einzelschritt ({contact_history_model}, path_history_supported=false — KEINE Entlastungs-/Spalt-Wiederkontakt-/Rueckwaertsgleit-Historie; SPD-Tangente, Kleingleiten)"
        )
    }
}

/// Formats structured equilibrium, open-pair, and formulation-caveat metadata for Desktop contact
/// readouts (without claiming external physical test-bench validation).
pub(crate) fn format_contact_caveat_summary(
    caveats: &[ContactAssumptionCaveat],
    equilibrium_error_rel: f64,
    open_pairs: usize,
    path_history_supported: bool,
) -> String {
    let ids = if caveats.is_empty() {
        "none".to_string()
    } else {
        caveats
            .iter()
            .map(|c| c.id.as_str())
            .collect::<Vec<_>>()
            .join(", ")
    };
    let history_hint = if path_history_supported {
        "Pfadhistorie aktiv (getrennter Haft-Ursprung u_ref vs. echter Reibschlupf u_p_fric)"
    } else {
        "Fuer Pfadhistorie/Entlastung/Wiederkontakt: explizite Lastschrittfolge (run_incremental_nbody_contact_on_snapshot / CalculiX-Lab)"
    };
    format!(
        "Diagnose: eq_rel={equilibrium_error_rel:.2e} | offen={open_pairs} Paare | Caveats=[{ids}] | {history_hint} | nicht physisch pruefstandsvalidiert"
    )
}

pub fn ui_assembly(
    state: &mut AssemblyWorkspaceState,
    ui: &mut egui::Ui,
    active_part: &PartDocument,
    status_toast: &mut String,
) -> AssemblyUiAction {
    let mut ui_action = AssemblyUiAction::None;
    let mut need_solve = !state.has_solved_output();
    let mut user_mutated = false;
    let tk = active_theme_tokens();

    ui.heading(
        RichText::new("Interaktive Baugruppe (6-DOF SE(3) Solver & 3D-Ansicht)")
            .color(tk.accent_primary),
    );

    // Top Assembly Action Bar
    ui.horizontal_wrapped(|ui| {
        if ui.button("+ Aktives Teil einfuegen").clicked() {
            state.push_undo_snapshot();
            let id = next_comp_id(&state.assembly);
            let offset_x = (state.assembly.components.len() as f64) * 90.0;
            state.assembly.components.push(AssemblyComponent {
                id,
                name: format!("{}_{id}", active_part.name),
                part_number: format!("HB-P{id:03}"),
                source: ComponentSource::EmbeddedPart(Box::new(active_part.clone())),
                translation_mm: [offset_x, 0.0, 0.0],
                rotation_deg: [0.0, 0.0, 0.0],
                fixed: state.assembly.components.is_empty(),
                flexible: false,
                suppressed: false,
                color: [0.55, 0.62, 0.72],
                material: None,
            });
            state.selected_comp = Some(id);
            state.doc_generation = state.doc_generation.saturating_add(1);
            need_solve = true;
            user_mutated = true;
            *status_toast = format!("Aktives Teil als Komponente #{id} eingefuegt");
        }
        if ui.button("+ Datei (.hcad / .step) einfuegen").clicked() {
            if let Some(p) = rfd::FileDialog::new()
                .add_filter(
                    "CAD Teil / STEP",
                    &["hcad", "json", "step", "stp", "STEP", "STP"],
                )
                .pick_file()
            {
                let ext = p
                    .extension()
                    .and_then(|e| e.to_str())
                    .unwrap_or("")
                    .to_ascii_lowercase();
                let fname = p
                    .file_stem()
                    .map(|s| s.to_string_lossy().to_string())
                    .unwrap_or_else(|| "ImportTeil".into());
                let src_res: Result<ComponentSource, String> = if ext == "step" || ext == "stp" {
                    Ok(ComponentSource::StepFile { path: p.clone() })
                } else {
                    PartDocument::load_from_file(&p)
                        .map(|d| ComponentSource::EmbeddedPart(Box::new(d)))
                        .map_err(|e| e.to_string())
                };
                match src_res {
                    Ok(source) => {
                        state.push_undo_snapshot();
                        let id = next_comp_id(&state.assembly);
                        let offset_x = (state.assembly.components.len() as f64) * 85.0;
                        state.assembly.components.push(AssemblyComponent {
                            id,
                            name: fname,
                            part_number: format!("HB-IMP-{id:03}"),
                            source,
                            translation_mm: [offset_x, 0.0, 0.0],
                            rotation_deg: [0.0, 0.0, 0.0],
                            fixed: state.assembly.components.is_empty(),
                            flexible: false,
                            suppressed: false,
                            color: [0.46, 0.56, 0.70],
                            material: None,
                        });
                        state.selected_comp = Some(id);
                        state.doc_generation = state.doc_generation.saturating_add(1);
                        need_solve = true;
                        user_mutated = true;
                        *status_toast = format!("Komponente aus {} hinzugefuegt", p.display());
                    }
                    Err(e) => *status_toast = format!("Ladefehler: {e}"),
                }
            }
        }
        if ui.button("HAINBUCH Spannfutter Beispiel").clicked() {
            state.load_assembly(AssemblyDocument::sample_hainbuch_chuck_assembly());
            need_solve = true;
            user_mutated = true;
            *status_toast = "HAINBUCH Spannfutter-Baugruppe geladen".into();
        }
        if ui.button("Neu loesen").clicked() {
            state.mark_scene_dirty();
            let _ = state.resolve_and_sync();
            let _ = state.sync_assembly_bvh_full_validate();
            need_solve = false;
            *status_toast = "Baugruppe neu geloest & BVH vollstaendig validiert".into();
        }
        if ui
            .add_enabled(state.can_undo(), egui::Button::new("Rueckgaengig"))
            .clicked()
            && state.undo()
        {
            *status_toast = "Letzte Baugruppen-Aenderung rueckgaengig gemacht".into();
        }
        if ui
            .add_enabled(state.can_redo(), egui::Button::new("Wiederholen"))
            .clicked()
            && state.redo()
        {
            *status_toast = "Baugruppen-Aenderung wiederhergestellt".into();
        }
        if !state.hidden_components().is_empty()
            && ui
                .button(format!(
                    "Alle einblenden ({})",
                    state.hidden_components().len()
                ))
                .clicked()
        {
            state.clear_hidden_components();
            *status_toast = "Alle ausgeblendeten Komponenten wieder eingeblendet".into();
        }
        if ui
            .button(format!("Ansicht: {}", state.display_mode.label()))
            .clicked()
        {
            state.display_mode = state.display_mode.next();
        }
        if ui.button("Einpassen").clicked() {
            if let Some(ref out) = state.assembly_out {
                if let Some((bmin, bmax)) = assembly_world_bbox(out) {
                    state.preview_camera.fit_bbox(bmin, bmax);
                }
            }
        }
        ui.separator();
        ui.label("Explosion:");
        let mut exploded_val = state.assembly.exploded_factor;
        if ui
            .add(egui::Slider::new(&mut exploded_val, 0.0..=2.0))
            .changed()
        {
            state.set_exploded_factor(exploded_val);
            if state.assembly_out.is_none() {
                need_solve = true;
            }
            user_mutated = true;
        }
        if let Some(out) = state.assembly_out_arc() {
            let mat_export_ok = out.all_materials_verified
                && !out.has_any_material_source_drift()
                && out.verified_total_mass_grams.is_some()
                && out.bom.iter().all(|b| b.is_mass_verified());
            if ui
                .button("BOM CSV")
                .on_hover_text(if mat_export_ok {
                    "Verifizierte Stueckliste als CSV exportieren"
                } else {
                    "Gesperrt (fail-closed): Werkstoffe nicht vollstaendig verifiziert (UNBEKANNT / N/A)"
                })
                .clicked()
            {
                if !mat_export_ok {
                    let msg = format_assembly_unverified_export_reason(&out, "BOM CSV Export");
                    state.last_export_error = Some(msg.clone());
                    *status_toast = msg;
                } else if let Some(p) = rfd::FileDialog::new()
                    .set_file_name("hainbuch_bom.csv")
                    .add_filter("CSV", &["csv"])
                    .save_file()
                {
                    match state.export_bom_csv_to_path(&p) {
                        Ok(bytes) => {
                            *status_toast =
                                format!("BOM CSV exportiert ({bytes} B): {}", p.display());
                        }
                        Err(e) => *status_toast = e,
                    }
                }
            }
            if ui
                .button("BOM JSON")
                .on_hover_text(if mat_export_ok {
                    "Verifizierte Stueckliste & Blatt-Werkstoffe als JSON exportieren"
                } else {
                    "Gesperrt (fail-closed): Werkstoffe nicht vollstaendig verifiziert (UNBEKANNT / N/A)"
                })
                .clicked()
            {
                if !mat_export_ok {
                    let msg = format_assembly_unverified_export_reason(&out, "BOM JSON Export");
                    state.last_export_error = Some(msg.clone());
                    *status_toast = msg;
                } else if let Some(p) = rfd::FileDialog::new()
                    .set_file_name("hainbuch_bom.json")
                    .add_filter("JSON", &["json"])
                    .save_file()
                {
                    match state.export_bom_json_to_path(&p) {
                        Ok(bytes) => {
                            *status_toast =
                                format!("BOM JSON exportiert ({bytes} B): {}", p.display());
                        }
                        Err(e) => *status_toast = e,
                    }
                }
            }
            if ui
                .button("Massebericht")
                .on_hover_text(if mat_export_ok {
                    "Verifizierten Baugruppen-Massebericht (JSON) exportieren"
                } else {
                    "Gesperrt (fail-closed): Werkstoffe nicht vollstaendig verifiziert (UNBEKANNT / N/A)"
                })
                .clicked()
            {
                if !mat_export_ok {
                    let msg = format_assembly_unverified_export_reason(&out, "Massebericht-Export");
                    state.last_export_error = Some(msg.clone());
                    *status_toast = msg;
                } else if let Some(p) = rfd::FileDialog::new()
                    .set_file_name("hainbuch_mass_report.json")
                    .add_filter("JSON", &["json"])
                    .save_file()
                {
                    match state.export_mass_report_to_path(&p) {
                        Ok(bytes) => {
                            *status_toast =
                                format!("Massebericht exportiert ({bytes} B): {}", p.display());
                        }
                        Err(e) => *status_toast = e,
                    }
                }
            }
            if !out.component_parts.is_empty()
                && ui
                    .button("Export URDF")
                    .on_hover_text(if mat_export_ok {
                        "Kinematisches URDF-Modell inkl. Traegheitstensoren & Meshes exportieren"
                    } else {
                        "Gesperrt (fail-closed): URDF-Massen/Traegheiten erfordern verifizierte Werkstoffe"
                    })
                    .clicked()
            {
                if !mat_export_ok {
                    let msg = format_assembly_unverified_export_reason(&out, "URDF Export");
                    state.last_export_error = Some(msg.clone());
                    *status_toast = msg;
                } else if let Some(p) = rfd::FileDialog::new()
                    .set_file_name("hainbuch_assembly.urdf")
                    .add_filter("URDF", &["urdf"])
                    .save_file()
                {
                    match state.export_urdf_to_path(&p) {
                        Ok(rep) => {
                            *status_toast = format!(
                                "URDF exportiert ({} Links, {} Joints): {}",
                                rep.link_count,
                                rep.joint_count,
                                p.display()
                            );
                        }
                        Err(e) => *status_toast = e,
                    }
                }
            }
            if (out.compound_solid.is_some() || !out.component_parts.is_empty())
                && ui
                    .button("Export .STEP")
                    .on_hover_text("Geometrie-Export als STEP (auch bei unverifizierten Werkstoffen nutzbar)")
                    .clicked()
            {
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name("hainbuch_assembly.step")
                    .add_filter("STEP", &["step", "stp"])
                    .save_file()
                {
                    match state.export_assembly_step_to_path(&p) {
                        Ok(()) => {
                            *status_toast = format!("Assembly STEP exportiert: {}", p.display());
                        }
                        Err(e) => *status_toast = e,
                    }
                }
            }
            if out.compound_solid.is_some()
                && ui
                    .button("Export .STL")
                    .on_hover_text("Geometrie-Export als STL (auch bei unverifizierten Werkstoffen nutzbar)")
                    .clicked()
            {
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name("hainbuch_assembly.stl")
                    .add_filter("STL", &["stl"])
                    .save_file()
                {
                    match state.export_assembly_stl_to_path(&p) {
                        Ok(()) => {
                            *status_toast = format!("Assembly STL exportiert: {}", p.display());
                        }
                        Err(e) => *status_toast = e,
                    }
                }
            }
            if (out.compound_solid.is_some() || !out.component_parts.is_empty())
                && ui
                    .button("2D-Baugruppenzeichnung")
                    .on_hover_text("2D-Zeichnung mit Stueckliste fuer die aktive Baugruppe oeffnen (bei unverifizierten Werkstoffen als Geometrie-Entwurf mit UNBEKANNT / N/A)")
                    .clicked()
            {
                ui_action = AssemblyUiAction::OpenAssemblyDrawing;
            }
        }
        if ui
            .selectable_label(state.mate_pick_mode, "3D-Mate-Picking")
            .on_hover_text(
                "2 Flaechen direkt im 3D-Viewport anklicken -> automatische Verknuepfung",
            )
            .clicked()
        {
            state.mate_pick_mode = !state.mate_pick_mode;
            if !state.mate_pick_mode {
                state.picked_face_a = None;
            }
        }
    });

    if let Some(err_msg) = state.last_export_error.clone() {
        let mut dismiss = false;
        Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.2_f32, tk.accent_primary))
            .corner_radius(CornerRadius::same(4))
            .inner_margin(Margin::symmetric(8, 4))
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(format!("Export-Fehler: {}", sanitize_ui_text(&err_msg)))
                            .small()
                            .strong(),
                    );
                    if ui.small_button("OK").clicked() {
                        dismiss = true;
                    }
                });
            });
        if dismiss {
            state.last_export_error = None;
        }
    }

    // Assembly Configurations bar (snapshot / switch / delete)
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Konfigurationen:").strong());
        ui.add(
            egui::TextEdit::singleline(&mut state.new_config_name)
                .desired_width(110.0)
                .hint_text("Name..."),
        );
        if ui.button("Snapshot speichern").clicked() {
            let cname = state.new_config_name.trim().to_string();
            if !cname.is_empty() {
                state
                    .assembly
                    .save_configuration(cname.clone(), "Desktop-Snapshot");
                user_mutated = true;
                *status_toast = format!("Baugruppen-Konfiguration '{cname}' gespeichert");
            }
        }
        let cfg_names: Vec<String> = state
            .assembly
            .configurations
            .iter()
            .map(|c| c.name.clone())
            .collect();
        let active_cfg = state.assembly.active_configuration.clone();
        let mut activate_name: Option<String> = None;
        let mut delete_name: Option<String> = None;
        for cname in cfg_names {
            let is_act = active_cfg.as_deref() == Some(cname.as_str());
            if ui.selectable_label(is_act, &cname).clicked() {
                activate_name = Some(cname.clone());
            }
            if ui.small_button("x").clicked() {
                delete_name = Some(cname);
            }
        }
        if let Some(an) = activate_name {
            let pre_cfg_snap = state.capture_workspace_snapshot(false);
            if let Ok(()) = state.assembly.activate_configuration(&an) {
                const MAX_UNDO: usize = 64;
                if state.undo_stack.len() >= MAX_UNDO {
                    state.undo_stack.remove(0);
                }
                state.undo_stack.push(pre_cfg_snap);
                state.redo_stack.clear();
                state.last_doc_snapshot = None;
                state.doc_generation = state.doc_generation.saturating_add(1);
                need_solve = true;
                user_mutated = true;
                *status_toast = format!("Konfiguration '{an}' aktiviert");
            }
        }
        if let Some(dn) = delete_name {
            state.assembly.delete_configuration(&dn);
            user_mutated = true;
            *status_toast = format!("Konfiguration '{dn}' geloescht");
        }
    });

    if need_solve {
        let out = solve_assembly_with_mode(state);
        if state.fit_camera_on_next_solve {
            if let Some((bmin, bmax)) = assembly_world_bbox(&out) {
                state.preview_camera.fit_bbox(bmin, bmax);
            }
            state.fit_camera_on_next_solve = false;
        }
        state.apply_solved_output(out);
        state.rebuild_gpu_mesh();
    } else if state.gpu_selected_comp != state.selected_comp {
        state.rebuild_gpu_mesh();
    }

    // Live Hardware-Accelerated wgpu 3D Colored Shaded Assembly Viewport (PBR + depth + explosion lines)
    let mut need_gpu_rebuild = false;
    let mut need_ldr_resolve = false;
    if let Some(out) = state.assembly_out_arc() {
        let bvh_stats = state.assembly_bvh().stats();
        let bvh_epoch = state.bvh_scene_epoch();
        let doc_gen = state.doc_generation();
        let solved_gen = state.solved_generation();
        let hidden_ver = state.hidden_version();
        ui.separator();
        let hits = out
            .collisions
            .iter()
            .filter(|c| c.report.interferes)
            .count();
        let any_drift = out.has_any_material_source_drift();
        let all_mat_verified =
            out.all_materials_verified && !any_drift && out.verified_total_mass_grams.is_some();
        ui.horizontal_wrapped(|ui| {
            let unit = active_unit_system();
            if all_mat_verified {
                if let Some(mass_g) = out.verified_total_mass_grams {
                    ui.label(
                        RichText::new(format!(
                            "{}: {}",
                            t("Gesamtmasse", "Total Mass"),
                            unit.format_mass_grams(mass_g)
                        ))
                        .strong(),
                    );
                }
            } else {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(format!(
                        "{}: UNBEKANNT / N/A",
                        t("Gesamtmasse", "Total Mass")
                    ))
                    .strong(),
                );
            }
            ui.separator();
            if let Some(cg) = out
                .verified_center_of_gravity_mm
                .filter(|_| all_mat_verified)
            {
                ui.label(format!(
                    "{}: ({}, {}, {})",
                    t("Schwerpunkt", "CG"),
                    unit.format_length(cg[0]),
                    unit.format_length(cg[1]),
                    unit.format_length(cg[2])
                ));
            } else {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(format!("{}: UNBEKANNT / N/A", t("Schwerpunkt", "CG"))).strong(),
                );
            }
            ui.separator();
            if all_mat_verified {
                ui.colored_label(tk.accent_success, "Werkstoffe: VERIFIZIERT");
            } else if any_drift {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new("Werkstoffe: DRIFT / UNBEKANNT / N/A").strong(),
                );
            } else {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new("Werkstoffe: UNBEKANNT / N/A (nicht verifiziert)").strong(),
                );
            }
            if state.lightweight_ldr_mode {
                ui.separator();
                if all_mat_verified {
                    ui.colored_label(tk.accent_success, "LDR-Material: VERIFIZIERT");
                } else {
                    ui.colored_label(
                        if any_drift {
                            tk.accent_primary
                        } else {
                            tk.accent_warning
                        },
                        RichText::new("LDR-Material: UNBEKANNT / N/A").strong(),
                    );
                }
            }
            ui.separator();
            ui.label(format!(
                "Restfehler: {:.4} {} | {:.2}°",
                unit.display_from_mm(out.mate_residual_mm),
                unit.length_suffix(),
                out.mate_angular_residual_deg
            ));
            ui.separator();
            let (st_txt, st_col) = match out.solve_status {
                AssemblySolveStatus::FullyConstrained => {
                    ("Voll bestimmt (0 DOF)".to_string(), tk.accent_success)
                }
                AssemblySolveStatus::UnderConstrained => (
                    format!("Unterbestimmt ({} DOF)", out.total_remaining_dof),
                    tk.accent_warning,
                ),
                AssemblySolveStatus::OverConstrained => (
                    format!("Ueberbestimmt ({} DOF)", out.total_remaining_dof),
                    tk.accent_warning,
                ),
                AssemblySolveStatus::Inconsistent => {
                    ("INKONSISTENT / KONFLIKT!".to_string(), tk.accent_primary)
                }
            };
            ui.colored_label(st_col, st_txt);
            ui.separator();
            if hits == 0 {
                ui.colored_label(tk.accent_success, "0 Kollisionen (OK)");
            } else {
                ui.colored_label(
                    tk.accent_primary,
                    format!("[!] {hits} Kollision(en) erkannt!"),
                );
            }
            if !out.missing_components.is_empty() {
                ui.separator();
                ui.colored_label(
                    tk.accent_primary,
                    format!(
                        "[!] {} fehlende Komponente(n)",
                        out.missing_components.len()
                    ),
                )
                .on_hover_text(out.missing_components.join("\n"));
            }
            if !out.material_warnings.is_empty() {
                ui.separator();
                ui.colored_label(
                    if any_drift {
                        tk.accent_primary
                    } else {
                        tk.accent_warning
                    },
                    format!(
                        "[!] {} Material-Hinweis(e)",
                        out.material_warnings.len()
                    ),
                )
                .on_hover_text(out.material_warnings.join("\n"));
            }
            if state.instancing_stats.total_instances > 0 {
                ui.separator();
                let bvh_mode = match bvh_stats.last_build_kind {
                    AssemblyBvhBuildKind::CacheHit => "Cache",
                    AssemblyBvhBuildKind::TlasRefit => "Refit",
                    AssemblyBvhBuildKind::TlasRebuild => "TLAS",
                    AssemblyBvhBuildKind::FullRebuild => "Full",
                };
                ui.colored_label(
                    tk.accent_info,
                    format!(
                        "GPU-Instancing: {}/{} sichtbar ({} culled, {} LOD) -> {} Draw-Calls ({} gespart) | BVH: {} BLAS / {} Leaves ({bvh_mode}, {:.2} ms)",
                        state.instancing_stats.visible_instances,
                        state.instancing_stats.total_instances,
                        state.instancing_stats.culled_instances,
                        state.instancing_stats.lod_instances,
                        state.instancing_stats.unique_meshes,
                        state.instancing_stats.draw_calls_saved,
                        bvh_stats.blas_count,
                        bvh_stats.tlas_leaf_count,
                        bvh_stats.last_sync_ms,
                    ),
                )
                .on_hover_text(format!(
                    "BLAS wiederverwendet: {}, neu gebaut: {}, TLAS-Knoten: {} | Epoch {bvh_epoch}, Doc {doc_gen}, Solve {solved_gen}, Vis {hidden_ver}",
                    bvh_stats.blas_reused,
                    bvh_stats.blas_built,
                    bvh_stats.tlas_node_count,
                ));
            }
            ui.separator();
            if ui
                .checkbox(&mut state.lightweight_ldr_mode, "Lightweight (LDR-Cache)")
                .on_hover_text("Laedt Baugruppen-Meshes direkt aus dem persistenten SHA-256 Disk-Cache ohne OCCT-Rebuild")
                .changed()
            {
                need_ldr_resolve = true;
            }
            if ui
                .checkbox(&mut state.frustum_culling_enabled, "Frustum-Culling")
                .changed()
            {
                need_gpu_rebuild = true;
            }
            let mut lod_mm = state.lod_distance_mm as f64;
            if crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                &mut lod_mm,
                "LOD > ",
                25.0,
                0.0..=50_000.0,
            )
            .changed()
            {
                state.lod_distance_mm = lod_mm as f32;
                need_gpu_rebuild = true;
            }
            if !out.in_context_resolved.is_empty() {
                let ok_links = out.in_context_resolved.iter().filter(|l| l.ok).count();
                ui.separator();
                ui.colored_label(
                    if ok_links == out.in_context_resolved.len() {
                        tk.accent_success
                    } else {
                        tk.accent_primary
                    },
                    format!(
                        "In-Context: {}/{} aktiv",
                        ok_links,
                        out.in_context_resolved.len()
                    ),
                );
            }
        });
        if hits > 0 {
            ui.add_space(4.0);
            Frame::NONE
                .fill(tk.error_bg)
                .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                .corner_radius(CornerRadius::same(4))
                .inner_margin(Margin::symmetric(8, 6))
                .show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(format!(
                            "[!] Kollisions-Diagnose: {hits} Durchdringung(en) erkannt"
                        ))
                        .small()
                        .strong(),
                    );
                    for col in out.collisions.iter().filter(|c| c.report.interferes) {
                        ui.label(
                            RichText::new(format!(
                                "• #{} {} <-> #{} {} (Volumen: {:.2} mm³)",
                                col.comp_a_id,
                                sanitize_ui_text(&col.comp_a_name),
                                col.comp_b_id,
                                sanitize_ui_text(&col.comp_b_name),
                                col.report.interference_volume_mm3,
                            ))
                            .small()
                            .color(tk.text_primary),
                        );
                    }
                });
        }
        if !all_mat_verified {
            let banner_col = if any_drift {
                tk.accent_primary
            } else {
                tk.accent_warning
            };
            let banner_bg = if any_drift {
                tk.error_bg
            } else {
                tk.warning_bg
            };
            Frame::NONE
                .fill(banner_bg)
                .stroke(Stroke::new(1.3_f32, banner_col))
                .corner_radius(CornerRadius::same(4))
                .inner_margin(Margin::symmetric(8, 5))
                .show(ui, |ui| {
                    let hdr = if any_drift {
                        "DRIFT / NOT_VERIFIED: Externe CAD-Quelle geaendert — Masse & Schwerpunkt: UNBEKANNT / N/A (BOM-/URDF-/Masse-Exporte & Kontakt-FEM gesperrt; Geometrie-Exporte STEP/STL & Entwurfszeichnung verfuegbar)"
                    } else {
                        "NOT_VERIFIED: Unbestaetigte Werkstoffe — Masse & Schwerpunkt: UNBEKANNT / N/A (BOM-/URDF-/Masse-Exporte & Kontakt-FEM gesperrt; Geometrie-Exporte STEP/STL & Entwurfszeichnung verfuegbar)"
                    };
                    ui.colored_label(tk.accent_primary, RichText::new(hdr).small().strong());
                    if !out.unverified_material_components.is_empty() {
                        ui.label(
                            RichText::new(format!(
                                "Betroffene Komponenten: {}",
                                sanitize_ui_text(&out.unverified_material_components.join(" | "))
                            ))
                            .small()
                            .color(tk.text_primary),
                        );
                    } else if !out.material_warnings.is_empty() {
                        ui.label(
                            RichText::new(format!(
                                "Material-Hinweise: {}",
                                sanitize_ui_text(&out.material_warnings.join(" | "))
                            ))
                            .small()
                            .color(tk.text_primary),
                        );
                    }
                });
        }
    }
    if state.assembly_out.is_some() {
        let clicked_pick = draw_assembly_3d_preview(ui, state);
        if let Some(pick) = clicked_pick {
            if state.mate_pick_mode {
                if let Some(first) = state.picked_face_a.take() {
                    if first.comp_id != pick.comp_id {
                        let inferred = state.assembly_out.as_ref().and_then(|out| {
                            let ca = out.components.iter().find(|c| c.id == first.comp_id)?;
                            let cb = out.components.iter().find(|c| c.id == pick.comp_id)?;
                            Some(infer_mate_from_picked_faces(
                                ca,
                                first.face_id,
                                cb,
                                pick.face_id,
                            ))
                        });
                        if let Some(res) = inferred {
                            match res {
                                Ok((kind, anchor_a, anchor_b, label)) => {
                                    state.push_undo_snapshot();
                                    state.assembly.add_geometric_mate(
                                        label.clone(),
                                        first.comp_id,
                                        pick.comp_id,
                                        kind,
                                        Some(anchor_a),
                                        Some(anchor_b),
                                    );
                                    state.doc_generation = state.doc_generation.saturating_add(1);
                                    let solved = solve_assembly_with_mode(state);
                                    state.apply_solved_output(solved);
                                    state.rebuild_gpu_mesh();
                                    user_mutated = true;
                                    *status_toast = format!(
                                        "3D-Mate erstellt: {label} ({} <-> {})",
                                        first.comp_name, pick.comp_name
                                    );
                                }
                                Err(e) => {
                                    *status_toast = format!("3D-Mate fehlgeschlagen: {e}");
                                }
                            }
                        }
                    } else {
                        state.picked_face_a = Some(pick.clone());
                        *status_toast = format!(
                            "Flaeche A neu gesetzt: {} F{} - jetzt Flaeche B auf zweiter Komponente anklicken",
                            pick.comp_name, pick.face_id
                        );
                    }
                } else {
                    let geom_info = if pick.is_cylindrical {
                        format!(
                            "Zylinder D={}",
                            active_unit_system().format_length(2.0 * pick.radius_mm)
                        )
                    } else {
                        "Ebene".to_string()
                    };
                    *status_toast = format!(
                        "Flaeche A gewaehlt: {} F{} ({geom_info}) - jetzt Flaeche B auf zweiter Komponente anklicken",
                        pick.comp_name, pick.face_id
                    );
                    state.picked_face_a = Some(pick);
                }
            } else {
                let unit = active_unit_system();
                let prec_lbl = match pick.precision {
                    PickPrecision::FloatingOriginF64 => "f64",
                    PickPrecision::LegacyWorldF32 => "f32-legacy",
                };
                let mirror_tag = if pick.is_mirrored { " [Spiegel]" } else { "" };
                let ldr_tag = if pick.is_ldr { " [LDR]" } else { "" };
                let dist_suffix = if let Some(ref prev) = state.last_pick {
                    let hit_d = measure_assembly_pick_distance_mm_f64(prev, &pick);
                    let anc_d = measure_assembly_anchor_distance_mm_f64(prev, &pick);
                    format!(
                        " | d_Hit={} (d_Anker={})",
                        unit.format_length(hit_d),
                        unit.format_length(anc_d)
                    )
                } else {
                    String::new()
                };
                state.selected_comp = Some(pick.comp_id);
                *status_toast = format!(
                    "Komponente '{}' (F{}, Pfad {:?}, Leaf #{:#x}, t={:.2} mm, Treffer [{:.4}, {:.4}, {:.4}] mm, {prec_lbl}{mirror_tag}{ldr_tag}){dist_suffix}",
                    pick.comp_name,
                    pick.face_id,
                    pick.leaf_path,
                    pick.leaf_id,
                    pick.hit_t_mm,
                    pick.world_point_mm_f64[0],
                    pick.world_point_mm_f64[1],
                    pick.world_point_mm_f64[2],
                );
                state.last_pick = Some(pick);
            }
        }
    }
    if need_ldr_resolve {
        state.clear_solved_output();
    } else if need_gpu_rebuild {
        state.rebuild_gpu_mesh();
    }

    ui.separator();

    // Interactive Component Position / Fix Editor + Mate Creator
    // Responsive layout: side-by-side themed cards >= 860 px, cleanly stacked < 860 px
    // so long component names, material badges, Mate tables, and BOM grids NEVER overlap.
    let mut comp_changed = false;
    const TWO_COL_MIN_WIDTH: f32 = 860.0;
    let use_two_cols = ui.available_width() >= TWO_COL_MIN_WIDTH;

    let render_left_pane = |ui: &mut egui::Ui,
                            state: &mut AssemblyWorkspaceState,
                            comp_changed: &mut bool,
                            user_mutated: &mut bool,
                            status_toast: &mut String| {
        let tk = active_theme_tokens();
        ui.set_width(ui.available_width());
        ui.set_max_width(ui.available_width());
        ui.strong("Komponenten (Anklicken zum Verschieben/Fixieren)");
        ui.add_space(4.0);
        let mut vis_toggle: Option<(u32, bool)> = None;
        let mut sup_toggle: Option<(u32, bool)> = None;
        let mut reparent_into: Option<(u32, u32)> = None;
        let mut reparent_out: Option<(u32, u32)> = None;
        let mut remove_comp_id: Option<u32> = None;
        let first_sub_id = state
            .assembly
            .components
            .iter()
            .find(|c| matches!(c.source, ComponentSource::SubAssembly(_)))
            .map(|c| c.id);
        struct SolvedComponentMaterialMeta {
            id: u32,
            leaf_id: String,
            material_status: hainbuch_core::MaterialAssignmentStatus,
            verified_material: Option<MaterialKind>,
            verified_mass_grams: Option<f64>,
            source_drift_detected: bool,
        }
        let solved_comp_meta: Vec<SolvedComponentMaterialMeta> = state
            .assembly_out
            .as_ref()
            .map(|out| {
                out.components
                    .iter()
                    .map(|rc| SolvedComponentMaterialMeta {
                        id: rc.id,
                        leaf_id: rc.leaf_id.clone(),
                        material_status: rc.material_status,
                        verified_material: rc.verified_material,
                        verified_mass_grams: rc.verified_mass_grams,
                        source_drift_detected: rc.source_drift_detected,
                    })
                    .collect()
            })
            .unwrap_or_default();
        for c in &mut state.assembly.components {
            let sel = state.selected_comp == Some(c.id);
            let swatch = component_color32(c.color);
            let mut is_visible = !state.hidden_components.contains(&c.id);
            let mut is_suppressed = c.suppressed;
            let meta_opt = solved_comp_meta.iter().find(|m| m.id == c.id);
            let row_title = format!(
                "#{} {} {}",
                c.id,
                c.name,
                if c.fixed { "[FIX]" } else { "[FREI]" }
            );
            Frame::NONE
                .fill(if sel { tk.active_bg } else { tk.faint_bg })
                .stroke(Stroke::new(
                    1.0_f32,
                    if sel { tk.accent_primary } else { tk.border },
                ))
                .corner_radius(CornerRadius::same(4))
                .inner_margin(Margin::symmetric(6, 4))
                .show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.horizontal(|ui| {
                        let (sw_rect, _) = ui.allocate_exact_size(Vec2::splat(10.0), Sense::hover());
                        ui.painter().rect_filled(sw_rect, 2.0, swatch);
                        let title_rt = if sel {
                            RichText::new(&row_title).strong().color(Color32::WHITE)
                        } else {
                            RichText::new(&row_title).color(tk.text_primary)
                        };
                        let btn_w = ui.available_width().max(1.0);
                        let lbl_btn = egui::Button::new(title_rt)
                            .selected(sel)
                            .min_size(Vec2::new(btn_w, 22.0))
                            .truncate();
                        if ui.add(lbl_btn).on_hover_text(&row_title).clicked() {
                            state.selected_comp = Some(c.id);
                        }
                    });
                    ui.horizontal_wrapped(|ui| {
                        if let Some(meta) = meta_opt {
                            if meta.source_drift_detected {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new("[DRIFT: UNBEKANNT / N/A]").small().strong(),
                                );
                            } else if !meta.material_status.is_verified() {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new("[UNBEKANNT / N/A]").small().strong(),
                                );
                            } else if let Some(mat) = meta.verified_material {
                                ui.colored_label(
                                    tk.accent_success,
                                    RichText::new(format!("[{}]", mat.name())).small(),
                                );
                            }
                        }
                        if ui.checkbox(&mut is_visible, "Sichtbar").changed() {
                            vis_toggle = Some((c.id, is_visible));
                        }
                        if ui.checkbox(&mut is_suppressed, "Unterdr.").changed() {
                            sup_toggle = Some((c.id, is_suppressed));
                        }
                        if ui.checkbox(&mut c.fixed, "Fixiert").changed() {
                            *comp_changed = true;
                        }
                        if let ComponentSource::SubAssembly(ref sub_doc) = c.source {
                            if ui
                                .checkbox(&mut c.flexible, "Flexible")
                                .on_hover_text(
                                    "Unterbaugruppe flexibel loesen (interne Freiheitsgrade aktivieren)",
                                )
                                .changed()
                            {
                                *comp_changed = true;
                            }
                            if let Some(last_child) = sub_doc.components.last() {
                                if ui
                                    .small_button("↑")
                                    .on_hover_text("Letztes Kind aus Unterbaugruppe herausloesen")
                                    .clicked()
                                {
                                    reparent_out = Some((c.id, last_child.id));
                                }
                            }
                        } else if let Some(target_sub) = first_sub_id {
                            if ui
                                .small_button("→Sub")
                                .on_hover_text("In Unterbaugruppe verschieben (Reparent)")
                                .clicked()
                            {
                                reparent_into = Some((c.id, target_sub));
                            }
                        }
                        if ui
                            .small_button("×")
                            .on_hover_text("Komponente entfernen")
                            .clicked()
                        {
                            remove_comp_id = Some(c.id);
                        }
                    });
                });
            ui.add_space(3.0);
        }
        if let Some((cid, vis)) = vis_toggle {
            if state.is_component_hidden(cid) == vis {
                state.set_component_visibility(cid, vis);
            }
        }
        if let Some((cid, sup)) = sup_toggle {
            state.set_component_suppressed(cid, sup);
        }
        if let Some((cid, target_sub)) = reparent_into {
            if let Some(new_cid) = state.reparent_component_into_subassembly(cid, target_sub) {
                *status_toast = format!(
                    "Komponente #{cid} in Unterbaugruppe #{target_sub} verschoben (Kind #{new_cid})"
                );
            }
        }
        if let Some((sub_id, child_id)) = reparent_out {
            if let Some(new_top) = state.reparent_component_out_of_subassembly(sub_id, child_id) {
                *status_toast = format!(
                    "Kind #{child_id} aus Unterbaugruppe #{sub_id} auf Hauptebene (#{new_top}) verschoben"
                );
            }
        }
        if let Some(cid) = remove_comp_id {
            state.push_undo_snapshot();
            state.assembly.components.retain(|c| c.id != cid);
            state
                .assembly
                .mates
                .retain(|m| m.comp_a != cid && m.comp_b != cid);
            state
                .assembly
                .patterns
                .retain(|p| p.source_component_id() != cid);
            state
                .assembly
                .in_context_links
                .retain(|l| l.source_comp_id != cid && l.target_comp_id != cid);
            if state.hidden_components.remove(&cid) {
                state.hidden_version = state.hidden_version.saturating_add(1);
            }
            if state.selected_comp == Some(cid) {
                state.selected_comp = None;
            }
            if state
                .picked_face_a
                .as_ref()
                .is_some_and(|pick| pick.comp_id == cid)
            {
                state.picked_face_a = None;
            }
            state.clear_contact_fem_state();
            *comp_changed = true;
        }

        let mut pose_update: Option<(u32, [f64; 3], [f64; 3])> = None;
        let mut assign_mat_req: Option<(u32, MaterialKind)> = None;
        let mut clear_mat_req: Option<u32> = None;
        if let Some(sel_id) = state.selected_comp {
            let has_source_binding = state
                .assembly
                .component_material_source_bindings
                .contains_key(&sel_id);
            let sel_meta = solved_comp_meta.iter().find(|m| m.id == sel_id);
            if let Some(comp) = state.assembly.components.iter().find(|c| c.id == sel_id) {
                let mut tr = comp.translation_mm;
                let mut rot = comp.rotation_deg;
                let mut pose_dirty = false;
                ui.separator();
                ui.add(
                    egui::Label::new(
                        RichText::new(format!("Position / Drehung: #{} {}", comp.id, comp.name))
                            .strong(),
                    )
                    .wrap(),
                );
                ui.horizontal_wrapped(|ui| {
                    ui.label("Pos:");
                    pose_dirty |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut tr[0],
                        "X ",
                        1.0,
                        -10_000.0..=10_000.0,
                    )
                    .changed();
                    pose_dirty |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut tr[1],
                        "Y ",
                        1.0,
                        -10_000.0..=10_000.0,
                    )
                    .changed();
                    pose_dirty |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut tr[2],
                        "Z ",
                        1.0,
                        -10_000.0..=10_000.0,
                    )
                    .changed();
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label("Rot (°):");
                    pose_dirty |= ui
                        .add(egui::DragValue::new(&mut rot[0]).prefix("Rx ").speed(2.0))
                        .changed();
                    pose_dirty |= ui
                        .add(egui::DragValue::new(&mut rot[1]).prefix("Ry ").speed(2.0))
                        .changed();
                    pose_dirty |= ui
                        .add(egui::DragValue::new(&mut rot[2]).prefix("Rz ").speed(2.0))
                        .changed();
                });
                if pose_dirty {
                    pose_update = Some((sel_id, tr, rot));
                }

                // Per-component authoritative material provenance & explicit manual override UI
                let unit = active_unit_system();
                ui.add_space(4.0);
                ui.strong("Werkstoff & Provenienz (Komponente):");
                if let Some(meta) = sel_meta {
                    let verified_ok = meta.material_status.is_verified()
                        && !meta.source_drift_detected
                        && meta.verified_mass_grams.is_some();
                    let mass_txt = if verified_ok {
                        meta.verified_mass_grams
                            .map(|m| unit.format_mass_grams(m))
                            .unwrap_or_else(|| "UNBEKANNT / N/A".to_string())
                    } else {
                        "UNBEKANNT / N/A".to_string()
                    };
                    let mat_txt = if verified_ok {
                        meta.verified_material
                            .map(|m| m.name().to_string())
                            .unwrap_or_else(|| "UNBEKANNT / N/A".to_string())
                    } else {
                        "UNBEKANNT / N/A".to_string()
                    };
                    ui.colored_label(
                        if verified_ok {
                            tk.accent_success
                        } else {
                            tk.accent_primary
                        },
                        RichText::new(format!(
                            "Leaf: {} | Status: {} | Werkstoff: {} | Masse: {}{}",
                            if meta.leaf_id.is_empty() {
                                "-"
                            } else {
                                meta.leaf_id.as_str()
                            },
                            meta.material_status.as_str(),
                            mat_txt,
                            mass_txt,
                            if meta.source_drift_detected {
                                " | DRIFT ERKANNT!"
                            } else {
                                ""
                            },
                        ))
                        .small()
                        .strong(),
                    );
                }
                if !matches!(comp.source, ComponentSource::SubAssembly(_)) {
                    let current_override = comp.material;
                    let selected_lbl = current_override
                        .map(|m| format!("Override: {}", m.name()))
                        .or_else(|| {
                            sel_meta
                                .and_then(|m| m.verified_material)
                                .map(|m| format!("Quelle: {}", m.name()))
                        })
                        .unwrap_or_else(|| "Werkstoff waehlen (UNBEKANNT)...".to_string());
                    let cb_w = (ui.available_width() - 120.0).clamp(140.0, 240.0);
                    ui.horizontal_wrapped(|ui| {
                        ui.label("Expliziter Werkstoff:");
                        egui::ComboBox::from_id_salt(("asm_comp_mat_override_cb", sel_id))
                            .selected_text(selected_lbl)
                            .width(cb_w)
                            .show_ui(ui, |ui| {
                                for mat in MaterialKind::ALL {
                                    let checked = current_override == Some(mat);
                                    if ui.selectable_label(checked, mat.name()).clicked() {
                                        assign_mat_req = Some((sel_id, mat));
                                    }
                                }
                            });
                        if (current_override.is_some() || has_source_binding)
                            && ui
                                .small_button("Override löschen")
                                .on_hover_text(
                                    "Expliziten Komponenten-Werkstoff-Override & SHA-256-Bindung entfernen (mit Undo)",
                                )
                                .clicked()
                        {
                            clear_mat_req = Some(sel_id);
                        }
                    });
                }
            }
        }
        if let Some((cid, tr, rot)) = pose_update {
            state.set_component_pose(cid, tr, rot);
        }
        if let Some((cid, mat)) = assign_mat_req {
            match state.assign_component_material_explicit(cid, mat) {
                Ok(Some(sha)) => {
                    let short = &sha[..sha.len().min(12)];
                    *status_toast = format!(
                        "Komponente #{cid}: Werkstoff explizit auf {} gesetzt (SHA-256:{short} gebunden)",
                        mat.name()
                    );
                }
                Ok(None) => {
                    *status_toast = format!(
                        "Komponente #{cid}: Werkstoff explizit auf {} gesetzt",
                        mat.name()
                    );
                }
                Err(e) => {
                    *status_toast = format!("Werkstoffzuweisung fehlgeschlagen: {e}");
                }
            }
        }
        if let Some(cid) = clear_mat_req {
            if state.clear_component_material_override(cid) {
                let reverted_suffix = state
                    .assembly_out
                    .as_ref()
                    .and_then(|out| out.components.iter().find(|c| c.id == cid))
                    .map(|rc| {
                        if rc.material_status.is_verified() && !rc.source_drift_detected {
                            rc.verified_material
                                .map(|m| format!(" (zurück auf {})", m.name()))
                                .unwrap_or_default()
                        } else {
                            " (Werkstoff: UNBEKANNT / N/A)".to_string()
                        }
                    })
                    .unwrap_or_default();
                *status_toast =
                    format!("Komponente #{cid}: Werkstoff-Override entfernt{reverted_suffix}");
            }
        }

        // Komponenten-Muster (Linear / Kreis / Spiegeln)
        ui.add_space(6.0);
        ui.separator();
        ui.strong("Komponenten-Muster (Linear / Kreis / Spiegeln)");
        let pat_source_id = state
            .selected_comp
            .filter(|id| state.assembly.components.iter().any(|c| c.id == *id))
            .or_else(|| state.assembly.components.first().map(|c| c.id));
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    pat_source_id.is_some(),
                    egui::Button::new("+ Linear-Muster"),
                )
                .on_hover_text("Lineares 3x-Komponentenmuster entlang +X (60 mm) erzeugen")
                .clicked()
            {
                if let Some(src_id) = pat_source_id {
                    let pid = state.assembly.add_linear_pattern(
                        format!("Linear-Muster #{src_id}"),
                        src_id,
                        [1.0, 0.0, 0.0],
                        60.0,
                        3,
                        [0.0, 0.0, 1.0],
                        60.0,
                        1,
                    );
                    *comp_changed = true;
                    *status_toast = format!("Lineares Komponentenmuster #{pid} hinzugefuegt");
                }
            }
            if ui
                .add_enabled(pat_source_id.is_some(), egui::Button::new("+ Kreis-Muster"))
                .on_hover_text("Kreismuster (4x 360 Grad um Y-Achse) erzeugen")
                .clicked()
            {
                if let Some(src_id) = pat_source_id {
                    let pid = state.assembly.add_circular_pattern(
                        format!("Kreis-Muster #{src_id}"),
                        src_id,
                        [0.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        4,
                        360.0,
                    );
                    *comp_changed = true;
                    *status_toast = format!("Kreis-Komponentenmuster #{pid} hinzugefuegt");
                }
            }
            if ui
                .add_enabled(pat_source_id.is_some(), egui::Button::new("+ Spiegeln"))
                .on_hover_text("Komponente an der YZ-Spiegelebene (X=0) spiegeln")
                .clicked()
            {
                if let Some(src_id) = pat_source_id {
                    let pid = state.assembly.add_mirror_pattern(
                        format!("Spiegeln #{src_id}"),
                        src_id,
                        [0.0, 0.0, 0.0],
                        [1.0, 0.0, 0.0],
                    );
                    *comp_changed = true;
                    *status_toast = format!("Spiegelmuster #{pid} hinzugefuegt");
                }
            }
        });
        if state.assembly.patterns.is_empty() {
            ui.label(
                RichText::new("(Keine Komponenten-Muster aktiv)")
                    .small()
                    .color(tk.text_muted),
            );
        } else {
            let mut remove_pattern_id: Option<u32> = None;
            for pat in &state.assembly.patterns {
                let unit = active_unit_system();
                let desc = match pat {
                    AssemblyPattern::Linear {
                        id,
                        name,
                        count_1,
                        step_1_mm,
                        ..
                    } => format!(
                        "#{id} {name} ({count_1}x, {})",
                        unit.format_length(*step_1_mm)
                    ),
                    AssemblyPattern::Circular {
                        id,
                        name,
                        count,
                        total_angle_deg,
                        ..
                    } => format!("#{id} {name} ({count}x, {total_angle_deg:.0}°)"),
                    AssemblyPattern::Mirror { id, name, .. } => {
                        format!("#{id} {name} (Spiegelebene)")
                    }
                };
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(desc).small().color(tk.text_primary));
                    if ui
                        .small_button("×")
                        .on_hover_text("Komponenten-Muster entfernen")
                        .clicked()
                    {
                        remove_pattern_id = Some(pat.id());
                    }
                });
            }
            if let Some(pid) = remove_pattern_id {
                state.assembly.patterns.retain(|p| p.id() != pid);
                *comp_changed = true;
            }
        }

        if *comp_changed {
            state.doc_generation = state.doc_generation.saturating_add(1);
            let solved = solve_assembly_with_mode(state);
            state.apply_solved_output(solved);
            state.rebuild_gpu_mesh();
            *user_mutated = true;
            *comp_changed = false;
        }

        // Per-component DOF & leaf material provenance table
        if let Some(out) = state.assembly_out_arc() {
            let unit = active_unit_system();
            ui.add_space(8.0);
            ui.separator();
            ui.strong("Freiheitsgrade (Jacobian-Rang) & Blatt-Status");
            for c in &out.components {
                let st = match out.dof_status.get(&c.id) {
                    Some(ComponentDofStatus::Fixed) => "Fixiert (0 DOF)".to_string(),
                    Some(ComponentDofStatus::FullyConstrained) => {
                        "Voll bestimmt (0 DOF)".to_string()
                    }
                    Some(ComponentDofStatus::UnderConstrained(d)) => {
                        format!("Unterbestimmt ({d} DOF)")
                    }
                    Some(ComponentDofStatus::Unverified) => {
                        "Beweglich (lokale DOF nicht verifiziert)".to_string()
                    }
                    None => "-".to_string(),
                };
                let comp_mass_ok = c.material_status.is_verified()
                    && !c.source_drift_detected
                    && c.verified_mass_grams.is_some();
                let mass_txt = if comp_mass_ok {
                    c.verified_mass_grams
                        .map(|m| unit.format_mass_grams(m))
                        .unwrap_or_else(|| "UNBEKANNT / N/A".to_string())
                } else {
                    "UNBEKANNT / N/A".to_string()
                };
                let leaf_tag = if c.leaf_id.is_empty() {
                    String::new()
                } else {
                    format!(" [{}]", c.leaf_id)
                };
                let drift_tag = if c.source_drift_detected {
                    " [DRIFT]"
                } else {
                    ""
                };
                let line = format!(
                    "- {}{} - {} ({}{}) - {st}",
                    c.name,
                    leaf_tag,
                    mass_txt,
                    c.material_status.as_str(),
                    drift_tag
                );
                if comp_mass_ok {
                    ui.add(egui::Label::new(RichText::new(line).small()).wrap());
                } else {
                    ui.add(
                        egui::Label::new(
                            RichText::new(line)
                                .small()
                                .strong()
                                .color(tk.accent_primary),
                        )
                        .wrap(),
                    );
                }
            }
        }
    };

    let render_right_pane = |ui: &mut egui::Ui,
                             state: &mut AssemblyWorkspaceState,
                             comp_changed: &mut bool,
                             user_mutated: &mut bool,
                             ui_action: &mut AssemblyUiAction,
                             status_toast: &mut String| {
        let tk = active_theme_tokens();
        ui.set_width(ui.available_width());
        ui.set_max_width(ui.available_width());

        // Interactive Mate Creator + Active Mates + Motion Study + BOM
        ui.strong("Neue Verknuepfung (Mate) hinzufuegen");
        let comp_list: Vec<(u32, String)> = state
            .assembly
            .components
            .iter()
            .map(|c| (c.id, format!("#{} {}", c.id, c.name)))
            .collect();
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("mate_a_cb")
                .selected_text(format!("A: #{}", state.mate_comp_a))
                .width(95.0)
                .show_ui(ui, |ui| {
                    for (id, lbl) in &comp_list {
                        ui.selectable_value(&mut state.mate_comp_a, *id, lbl);
                    }
                });
            egui::ComboBox::from_id_salt("mate_b_cb")
                .selected_text(format!("B: #{}", state.mate_comp_b))
                .width(95.0)
                .show_ui(ui, |ui| {
                    for (id, lbl) in &comp_list {
                        ui.selectable_value(&mut state.mate_comp_b, *id, lbl);
                    }
                });
            egui::ComboBox::from_id_salt("mate_kind_cb")
                .selected_text(state.mate_choice.label_de())
                .width(140.0)
                .show_ui(ui, |ui| {
                    for k in [
                        NewMateChoice::Coincident,
                        NewMateChoice::Concentric,
                        NewMateChoice::Distance,
                        NewMateChoice::LimitDistance,
                        NewMateChoice::Angle,
                        NewMateChoice::Parallel,
                        NewMateChoice::Perpendicular,
                        NewMateChoice::Revolute,
                        NewMateChoice::Slider,
                    ] {
                        ui.selectable_value(&mut state.mate_choice, k, k.label_de());
                    }
                });
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("Achse:");
            for ax in [MateAxis::X, MateAxis::Y, MateAxis::Z] {
                ui.selectable_value(&mut state.mate_axis, ax, format!("{ax:?}"));
            }
            match state.mate_choice {
                NewMateChoice::Distance => {
                    crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut state.mate_value,
                        "Wert ",
                        1.0,
                        -10_000.0..=10_000.0,
                    );
                }
                NewMateChoice::LimitDistance => {
                    crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut state.mate_value,
                        "Min ",
                        1.0,
                        -10_000.0..=10_000.0,
                    );
                    crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut state.mate_limit_max_mm,
                        "Max ",
                        1.0,
                        -10_000.0..=10_000.0,
                    );
                }
                NewMateChoice::Angle => {
                    ui.add(
                        egui::DragValue::new(&mut state.mate_value)
                            .prefix("Winkel ")
                            .suffix("°")
                            .speed(1.0),
                    );
                }
                _ => {}
            }
            if ui.button("+ Mate hinzufuegen").clicked() && state.mate_comp_a != state.mate_comp_b {
                let kind = match state.mate_choice {
                    NewMateChoice::Coincident => MateKind::Coincident {
                        axis: state.mate_axis,
                        offset_mm: 0.0,
                    },
                    NewMateChoice::Concentric => MateKind::Concentric {
                        axis: state.mate_axis,
                    },
                    NewMateChoice::Distance => MateKind::Distance {
                        axis: state.mate_axis,
                        distance_mm: state.mate_value,
                    },
                    NewMateChoice::LimitDistance => MateKind::LimitDistance {
                        axis: state.mate_axis,
                        min_mm: state.mate_value.min(state.mate_limit_max_mm),
                        max_mm: state.mate_value.max(state.mate_limit_max_mm),
                    },
                    NewMateChoice::Angle => MateKind::Angle {
                        axis: state.mate_axis,
                        angle_deg: state.mate_value,
                    },
                    NewMateChoice::Parallel => MateKind::Parallel {
                        axis: state.mate_axis,
                    },
                    NewMateChoice::Perpendicular => MateKind::Perpendicular {
                        axis: state.mate_axis,
                    },
                    NewMateChoice::Revolute => MateKind::Revolute {
                        axis: state.mate_axis,
                        axial_offset_mm: 0.0,
                    },
                    NewMateChoice::Slider => MateKind::Slider {
                        axis: state.mate_axis,
                        angle_deg: 0.0,
                    },
                };
                let next_mid = state.assembly.mates.iter().map(|m| m.id).max().unwrap_or(0) + 1;
                state.assembly.mates.push(AssemblyMate {
                    id: next_mid,
                    name: format!(
                        "{:?} #{}-#{}",
                        state.mate_choice, state.mate_comp_a, state.mate_comp_b
                    ),
                    comp_a: state.mate_comp_a,
                    comp_b: state.mate_comp_b,
                    kind,
                    anchor_a: None,
                    anchor_b: None,
                    suppressed: false,
                });
                *comp_changed = true;
            }
        });

        ui.add_space(6.0);
        let mut flip_mate_id: Option<u32> = None;
        let mut remove_mate_id: Option<u32> = None;
        if let Some(out) = state.assembly_out_arc() {
            ui.strong("Aktive Verknuepfungen & Diagnose");
            let unit = active_unit_system();
            egui::ScrollArea::horizontal()
                .id_salt("asm_mates_hscroll_v4")
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    egui::Grid::new("asm_mates_v3")
                        .striped(true)
                        .spacing([10.0, 4.0])
                        .show(ui, |ui| {
                            ui.strong("Mate");
                            ui.strong("Status");
                            ui.strong("Fehler");
                            ui.strong("");
                            ui.strong("");
                            ui.end_row();
                            for md in &out.mate_diagnostics {
                                ui.scope(|ui| {
                                    ui.set_max_width(190.0);
                                    ui.add(egui::Label::new(&md.name).truncate())
                                        .on_hover_text(&md.name);
                                });
                                let (ms, mc) = match md.status {
                                    MateStatus::Satisfied => ("OK", tk.accent_success),
                                    MateStatus::PartiallyRedundant => {
                                        ("Teil-Redundant", tk.accent_warning)
                                    }
                                    MateStatus::Redundant => ("Redundant", tk.accent_warning),
                                    MateStatus::Conflicting => ("Konflikt!", tk.accent_primary),
                                };
                                ui.colored_label(mc, ms);
                                ui.label(format!(
                                    "{:.3} {}/{:.1}°",
                                    unit.display_from_mm(md.residual_mm),
                                    unit.length_suffix(),
                                    md.angular_residual_deg
                                ));
                                let can_flip = state
                                    .assembly
                                    .mates
                                    .iter()
                                    .find(|m| m.id == md.mate_id)
                                    .is_some_and(|m| {
                                        matches!(
                                            m.kind,
                                            MateKind::Coincident { .. }
                                                | MateKind::Parallel { .. }
                                                | MateKind::Concentric { .. }
                                                | MateKind::Revolute { .. }
                                                | MateKind::Slider { .. }
                                        )
                                    });
                                if can_flip {
                                    if ui
                                        .small_button("Umkehren")
                                        .on_hover_text("Mate-Ausrichtung umkehren (Flip Alignment)")
                                        .clicked()
                                    {
                                        flip_mate_id = Some(md.mate_id);
                                    }
                                } else {
                                    ui.label("");
                                }
                                if ui
                                    .small_button("×")
                                    .on_hover_text("Mate entfernen")
                                    .clicked()
                                {
                                    remove_mate_id = Some(md.mate_id);
                                }
                                ui.end_row();
                            }
                        });
                });

            // Detailed Mate Failure / Redundancy Diagnostics (cause + suggestion)
            let problem_diags: Vec<_> = out
                .mate_diagnostics
                .iter()
                .filter(|d| d.status != MateStatus::Satisfied)
                .collect();
            if !problem_diags.is_empty() {
                ui.add_space(4.0);
                egui::Frame::group(ui.style())
                    .fill(tk.warning_bg)
                    .stroke(Stroke::new(1.0_f32, tk.accent_warning))
                    .show(ui, |ui| {
                        ui.label(
                            RichText::new("Mate-Diagnose (Ursache & Loesungsvorschlag):")
                                .strong()
                                .small()
                                .color(tk.accent_primary),
                        );
                        for d in problem_diags {
                            let col = if d.severity == "error" {
                                tk.accent_primary
                            } else {
                                tk.accent_warning
                            };
                            let cause = d.cause_de.replace('\u{2194}', "<->");
                            ui.colored_label(col, RichText::new(format!("- {cause}")).small());
                            if !d.suggestion_de.is_empty() {
                                ui.label(
                                    RichText::new(format!("  Tipp: {}", d.suggestion_de))
                                        .small()
                                        .color(tk.text_muted),
                                );
                            }
                        }
                    });
            }
        }
        if let Some(target_mate_id) = flip_mate_id {
            if state.assembly.flip_mate_alignment(target_mate_id) {
                *comp_changed = true;
                *status_toast = format!("Mate #{target_mate_id}: Ausrichtung umgekehrt");
            }
        }
        if let Some(target_mate_id) = remove_mate_id {
            let before = state.assembly.mates.len();
            state.assembly.mates.retain(|m| m.id != target_mate_id);
            if state.assembly.mates.len() != before {
                *comp_changed = true;
            }
        }
        if *comp_changed {
            state.doc_generation = state.doc_generation.saturating_add(1);
            let solved = solve_assembly_with_mode(state);
            state.apply_solved_output(solved);
            state.rebuild_gpu_mesh();
            *user_mutated = true;
            *comp_changed = false;
        }

        // Non-blocking Kinematic Motion Study Panel (Frame-0 freshness sync + honest 6-state UI)
        let motion_act = ui_motion_study_panel(state, ui, status_toast);
        if motion_act != AssemblyUiAction::None {
            *ui_action = motion_act;
        }

        if let Some(out) = state.assembly_out_arc() {
            let unit = active_unit_system();
            ui.add_space(6.0);
            ui.strong("Stueckliste (BOM)");
            egui::ScrollArea::horizontal()
                .id_salt("asm_bom_hscroll_v4")
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    egui::Grid::new("asm_bom_v3")
                        .striped(true)
                        .spacing([10.0, 4.0])
                        .show(ui, |ui| {
                            ui.strong("Pos");
                            ui.strong("Art.-Nr.");
                            ui.strong("Benennung");
                            ui.strong("Werkstoff");
                            ui.strong("Status");
                            ui.strong("Menge");
                            ui.strong("Masse");
                            ui.end_row();
                            for row in &out.bom {
                                let row_ok = row.is_mass_verified();
                                ui.label(format!("{}", row.item_no));
                                ui.label(&row.part_number);
                                ui.scope(|ui| {
                                    ui.set_max_width(160.0);
                                    ui.add(egui::Label::new(&row.name).truncate())
                                        .on_hover_text(&row.name);
                                });
                                if row_ok {
                                    ui.scope(|ui| {
                                        ui.set_max_width(145.0);
                                        ui.add(egui::Label::new(&row.material).truncate())
                                            .on_hover_text(&row.material);
                                    });
                                    ui.colored_label(
                                        tk.accent_success,
                                        row.material_status.as_str(),
                                    );
                                } else {
                                    ui.scope(|ui| {
                                        ui.set_max_width(145.0);
                                        ui.add(
                                            egui::Label::new(
                                                RichText::new(&row.material)
                                                    .color(tk.accent_primary),
                                            )
                                            .truncate(),
                                        )
                                        .on_hover_text(&row.material);
                                    });
                                    ui.colored_label(
                                        tk.accent_primary,
                                        if row.source_drift_detected {
                                            "DRIFT"
                                        } else {
                                            row.material_status.as_str()
                                        },
                                    );
                                }
                                ui.label(format!("{}x", row.quantity));
                                if row_ok {
                                    if let Some(m) = row.verified_mass_grams {
                                        ui.label(unit.format_mass_grams(m));
                                    } else {
                                        ui.colored_label(
                                            tk.accent_primary,
                                            RichText::new("UNBEKANNT / N/A").strong(),
                                        );
                                    }
                                } else {
                                    ui.colored_label(
                                        tk.accent_primary,
                                        RichText::new("UNBEKANNT / N/A").strong(),
                                    );
                                }
                                ui.end_row();
                            }
                        });
                });
        }
    };

    if use_two_cols {
        ui.columns(2, |cols| {
            Frame::NONE
                .fill(tk.surface_bg)
                .stroke(Stroke::new(1.0_f32, tk.border))
                .corner_radius(CornerRadius::same(5))
                .inner_margin(Margin::same(8))
                .show(&mut cols[0], |ui| {
                    render_left_pane(
                        ui,
                        state,
                        &mut comp_changed,
                        &mut user_mutated,
                        status_toast,
                    );
                });
            Frame::NONE
                .fill(tk.surface_bg)
                .stroke(Stroke::new(1.0_f32, tk.border))
                .corner_radius(CornerRadius::same(5))
                .inner_margin(Margin::same(8))
                .show(&mut cols[1], |ui| {
                    render_right_pane(
                        ui,
                        state,
                        &mut comp_changed,
                        &mut user_mutated,
                        &mut ui_action,
                        status_toast,
                    );
                });
        });
    } else {
        Frame::NONE
            .fill(tk.surface_bg)
            .stroke(Stroke::new(1.0_f32, tk.border))
            .corner_radius(CornerRadius::same(5))
            .inner_margin(Margin::same(8))
            .show(ui, |ui| {
                render_left_pane(
                    ui,
                    state,
                    &mut comp_changed,
                    &mut user_mutated,
                    status_toast,
                );
            });
        ui.add_space(8.0);
        Frame::NONE
            .fill(tk.surface_bg)
            .stroke(Stroke::new(1.0_f32, tk.border))
            .corner_radius(CornerRadius::same(5))
            .inner_margin(Margin::same(8))
            .show(ui, |ui| {
                render_right_pane(
                    ui,
                    state,
                    &mut comp_changed,
                    &mut user_mutated,
                    &mut ui_action,
                    status_toast,
                );
            });
    }

    // Top-Down In-Context Links & 2-Body Contact FEM panels
    ui.add_space(6.0);
    ui.separator();
    ui.collapsing(
        format!(
            "Top-Down In-Context Links ({}) & 2-Koerper Kontakt-FEM",
            state.assembly.in_context_links.len()
        ),
        |ui| {
            let comp_choices: Vec<(u32, String)> = state
                .assembly
                .components
                .iter()
                .map(|c| (c.id, c.name.clone()))
                .collect();
            let comp_label = |cid: u32| -> String {
                comp_choices
                    .iter()
                    .find(|(id, _)| *id == cid)
                    .map(|(_, n)| format!("#{cid} {n}"))
                    .unwrap_or_else(|| format!("#{cid}"))
            };

            ui.horizontal_wrapped(|ui| {
                ui.strong("In-Context Link:");
                egui::ComboBox::from_id_salt("asm_ic_src_v81")
                    .selected_text(comp_label(state.link_src_comp))
                    .show_ui(ui, |ui| {
                        for (cid, cname) in &comp_choices {
                            ui.selectable_value(
                                &mut state.link_src_comp,
                                *cid,
                                format!("#{cid} {cname}"),
                            );
                        }
                    });
                ui.label("BBox-X ->");
                egui::ComboBox::from_id_salt("asm_ic_tgt_v81")
                    .selected_text(comp_label(state.link_tgt_comp))
                    .show_ui(ui, |ui| {
                        for (cid, cname) in &comp_choices {
                            ui.selectable_value(
                                &mut state.link_tgt_comp,
                                *cid,
                                format!("#{cid} {cname}"),
                            );
                        }
                    });
                ui.add(
                    egui::TextEdit::singleline(&mut state.link_target_param)
                        .desired_width(86.0)
                        .hint_text("Ziel-Param"),
                );
                ui.add(
                    egui::DragValue::new(&mut state.link_scale)
                        .prefix("x")
                        .speed(0.05),
                );
                crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    &mut state.link_offset_mm,
                    "+",
                    0.5,
                    -5000.0..=5000.0,
                );
                if ui.small_button("+ Link").clicked()
                    && state.link_src_comp != state.link_tgt_comp
                    && !state.link_target_param.trim().is_empty()
                {
                    let next_id = state
                        .assembly
                        .in_context_links
                        .iter()
                        .map(|l| l.id)
                        .max()
                        .unwrap_or(0)
                        + 1;
                    state.assembly.in_context_links.push(InContextLink {
                        id: next_id,
                        name: format!("Link_{next_id}"),
                        source_comp_id: state.link_src_comp,
                        source: InContextSource::BboxSizeX,
                        target_comp_id: state.link_tgt_comp,
                        target_param: state.link_target_param.trim().to_string(),
                        scale: state.link_scale,
                        offset_mm: state.link_offset_mm,
                        suppressed: false,
                    });
                    comp_changed = true;
                }
            });
            let mut rm_link: Option<usize> = None;
            for (li, l) in state.assembly.in_context_links.iter().enumerate() {
                ui.horizontal_wrapped(|ui| {
                    let u = active_unit_system();
                    ui.label(
                        RichText::new(format!(
                            "#{}: Comp#{} ({:?}) * {:.2} + {} -> Comp#{}.{}",
                            l.id,
                            l.source_comp_id,
                            l.source,
                            l.scale,
                            u.format_length(l.offset_mm),
                            l.target_comp_id,
                            l.target_param
                        ))
                        .small(),
                    );
                    if ui
                        .small_button(RichText::new("X").color(tk.accent_primary))
                        .clicked()
                    {
                        rm_link = Some(li);
                    }
                });
            }
            if let Some(li) = rm_link {
                state.assembly.in_context_links.remove(li);
                comp_changed = true;
            }

            ui.separator();
            ui.horizontal_wrapped(|ui| {
                ui.strong("Kontakt-FEM (2-Koerper & N-Koerper Baugruppe):");
                egui::ComboBox::from_id_salt("asm_contact_mode_v81")
                    .selected_text(match state.contact_mode {
                        ContactMode::Bonded => "Gekoppelt (Bonded)",
                        ContactMode::FrictionlessCompressionOnly => "Druckkontakt (Reibungsfrei)",
                        ContactMode::FrictionalCompressionOnly { friction_mu } => {
                            if friction_mu > 0.2 {
                                "Coulomb-Reibung (mu=0.25)"
                            } else {
                                "Coulomb-Reibung (mu=0.15)"
                            }
                        }
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(
                            &mut state.contact_mode,
                            ContactMode::Bonded,
                            "Gekoppelt (Bonded)",
                        );
                        ui.selectable_value(
                            &mut state.contact_mode,
                            ContactMode::FrictionlessCompressionOnly,
                            "Druckkontakt (Reibungsfrei)",
                        );
                        ui.selectable_value(
                            &mut state.contact_mode,
                            ContactMode::FrictionalCompressionOnly { friction_mu: 0.15 },
                            "Coulomb-Reibung (mu=0.15)",
                        );
                        ui.selectable_value(
                            &mut state.contact_mode,
                            ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
                            "Coulomb-Reibung (mu=0.25)",
                        );
                    });
                crate::ui::i18n::drag_force_n_prefixed(
                    ui,
                    &mut state.contact_force_y_n,
                    "Fy ",
                    250.0,
                    -5_000_000.0..=5_000_000.0,
                );
                crate::ui::i18n::drag_force_n_prefixed(
                    ui,
                    &mut state.contact_pretension_n,
                    "Vorspannung ",
                    250.0,
                    0.0..=500_000.0,
                );
                if ui
                    .button("Kontakt-FEM berechnen")
                    .on_hover_text(
                        "Autoritative 2-Koerper Kontakt-FEM mit blattgenauen verifizierten Werkstoffen (Einzelschritt monoton/regularisiert, path_history_supported=false)",
                    )
                    .clicked()
                {
                    let res = state.run_pair_contact_fem();
                    let u = active_unit_system();
                    *status_toast = match &res {
                        Ok(cr) => format!(
                            "Kontakt-FEM fertig: {}/{} Paare aktiv | Fn={} | p={} | u_max={:.5} {}",
                            cr.active_contact_pairs,
                            cr.total_candidate_pairs,
                            u.format_force_n(cr.transmitted_normal_force_n),
                            u.format_stress_mpa(cr.mean_contact_pressure_mpa),
                            u.display_from_mm(cr.max_displacement_mm),
                            u.length_suffix(),
                        ),
                        Err(e) => format!("Kontakt-FEM Fehler: {e}"),
                    };
                }
                if ui
                    .button("N-Koerper Kontakt-FEM (Alle)")
                    .on_hover_text(
                        "Autoritative N-Koerper Kontakt-FEM ueber alle Baugruppen-Blaetter mit blattgenauen verifizierten Werkstoffen (Einzelschritt monoton/regularisiert, path_history_supported=false)",
                    )
                    .clicked()
                {
                    let res = state.run_nbody_contact_fem();
                    let unit = active_unit_system();
                    *status_toast = match &res {
                        Ok(nr) => format!(
                            "N-Koerper Kontakt-FEM: {} Koerper, {} Interfaces | Fn={} | Ft={} | u_max={:.5} {}",
                            nr.body_count,
                            nr.interface_count,
                            unit.format_force_n(nr.total_transmitted_normal_force_n),
                            unit.format_force_n(nr.total_transmitted_tangential_force_n),
                            unit.display_from_mm(nr.max_displacement_mm),
                            unit.length_suffix(),
                        ),
                        Err(e) => format!("N-Koerper Kontakt-FEM Fehler: {e}"),
                    };
                }
            });
            ui.label(
                RichText::new(
                    "Hinweis: Die Baugruppen-Schnellberechnung nutzt einen monotonen Einzelschritt-Kontaktloeser (path_history_supported=false, reversibel bei Entlastung, SPD-Tangente, Kleingleiten). Pfadabhaengige Entlastung, Spalt-Wiederkontakt oder Rueckwaertsgleiten erfordern explizite Lastschritte (run_incremental_nbody_contact_on_snapshot / CalculiX-Lab).",
                )
                .small()
                .color(tk.text_muted),
            );
            if let Some(ref cres) = state.contact_result {
                match cres {
                    Ok(cr) => {
                        let unit = active_unit_system();
                        ui.colored_label(
                            tk.accent_success,
                            format!(
                                "Kontakt-Ergebnis: {}/{} Paare aktiv ({} Gleit., {} offen, {} It.) | Fn={} | Ft={} | p={} | u_max={:.5} {} | s_vM={}",
                                cr.active_contact_pairs,
                                cr.total_candidate_pairs,
                                cr.sliding_contact_pairs,
                                cr.open_contact_pairs,
                                cr.active_set_iterations,
                                unit.format_force_n(cr.transmitted_normal_force_n),
                                unit.format_force_n(cr.transmitted_tangential_force_n),
                                unit.format_stress_mpa(cr.mean_contact_pressure_mpa),
                                unit.display_from_mm(cr.max_displacement_mm),
                                unit.length_suffix(),
                                unit.format_stress_mpa(cr.max_von_mises_mpa)
                            ),
                        );
                        if !state.contact_snapshot_bindings.is_empty() {
                            ui.label(
                                RichText::new(format!(
                                    "Blatt-Werkstoffe (2-Koerper): {}",
                                    format_per_leaf_contact_bindings(
                                        &state.contact_snapshot_bindings
                                    )
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                        }
                        if let Some(ref mat_sha) = state.contact_composite_material_sha256 {
                            let model_hash = state
                                .contact_composite_model_hash
                                .as_deref()
                                .unwrap_or("-");
                            ui.label(
                                RichText::new(format!(
                                    "composite_material_sha256={mat_sha} | composite_model_hash={model_hash}"
                                ))
                                .small()
                                .color(tk.text_muted),
                            );
                        }
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(INTERNAL_INTEGRITY_SEAL_BOUNDARY_NOTE).small(),
                        );
                        ui.label(
                            RichText::new(format_contact_history_badge(
                                &cr.contact_history_model,
                                cr.path_history_supported,
                            ))
                            .small()
                            .color(if cr.path_history_supported {
                                tk.accent_info
                            } else {
                                tk.accent_warning
                            }),
                        );
                        ui.label(
                            RichText::new(format_contact_caveat_summary(
                                &cr.contact_model_caveats,
                                cr.equilibrium_error_rel,
                                cr.open_contact_pairs,
                                cr.path_history_supported,
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                    }
                    Err(e) => {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(format!("Kontakt-FEM Fehler: {}", sanitize_ui_text(e)))
                                .strong(),
                        );
                    }
                }
            }
            if let Some(ref nres) = state.nbody_contact_result {
                match nres {
                    Ok(nr) => {
                        let unit = active_unit_system();
                        ui.colored_label(
                            tk.accent_info,
                            format!(
                                "N-Koerper Kontakt ({} Koerper, {} Interfaces, {} DOFs): {} Paare aktiv ({} Gleit., {} offen) | Fn={} | Ft={} | u_max={:.5} {} | s_vM={}",
                                nr.body_count,
                                nr.interface_count,
                                nr.dof_count,
                                nr.total_active_pairs,
                                nr.total_sliding_pairs,
                                nr.total_open_pairs,
                                unit.format_force_n(nr.total_transmitted_normal_force_n),
                                unit.format_force_n(nr.total_transmitted_tangential_force_n),
                                unit.display_from_mm(nr.max_displacement_mm),
                                unit.length_suffix(),
                                unit.format_stress_mpa(nr.max_von_mises_mpa)
                            ),
                        );
                        if !state.nbody_snapshot_bindings.is_empty() {
                            ui.label(
                                RichText::new(format!(
                                    "Blatt-Werkstoffe (N-Koerper): {}",
                                    format_per_leaf_contact_bindings(
                                        &state.nbody_snapshot_bindings
                                    )
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                        }
                        if let Some(ref mat_sha) = state.nbody_composite_material_sha256 {
                            let model_hash = state
                                .nbody_composite_model_hash
                                .as_deref()
                                .unwrap_or("-");
                            ui.label(
                                RichText::new(format!(
                                    "composite_material_sha256={mat_sha} | composite_model_hash={model_hash}"
                                ))
                                .small()
                                .color(tk.text_muted),
                            );
                        }
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(INTERNAL_INTEGRITY_SEAL_BOUNDARY_NOTE).small(),
                        );
                        ui.label(
                            RichText::new(format_contact_history_badge(
                                &nr.contact_history_model,
                                nr.path_history_supported,
                            ))
                            .small()
                            .color(if nr.path_history_supported {
                                tk.accent_info
                            } else {
                                tk.accent_warning
                            }),
                        );
                        ui.label(
                            RichText::new(format_contact_caveat_summary(
                                &nr.contact_model_caveats,
                                nr.equilibrium_error_rel,
                                nr.total_open_pairs,
                                nr.path_history_supported,
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                    }
                    Err(e) => {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(format!(
                                "N-Koerper Kontakt-FEM Fehler: {}",
                                sanitize_ui_text(e)
                            ))
                            .strong(),
                        );
                    }
                }
            }
        },
    );
    if comp_changed {
        state.doc_generation = state.doc_generation.saturating_add(1);
        let solved = solve_assembly_with_mode(state);
        state.apply_solved_output(solved);
        state.rebuild_gpu_mesh();
        let _ = state.sync_motion_freshness();
        user_mutated = true;
    }

    // Clean 1-click handoff card to the dedicated CalculiX & 360-Degree Tolerance Studio Lab
    ui.add_space(6.0);
    ui.separator();
    Frame::NONE
        .fill(tk.surface_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
        .corner_radius(CornerRadius::same(5))
        .inner_margin(Margin::symmetric(10, 6))
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(
                        "360-Grad Elastische Toleranzen (Angst-Toleranzen) & Mehrkoerper-CalculiX (.inp / ccx) sind jetzt im eigenen Studio-Lab:",
                    )
                    .small()
                    .color(tk.text_muted),
                );
                if ui
                    .button(
                        RichText::new("360-Grad Toleranz & CalculiX-Lab oeffnen ->")
                            .strong()
                            .color(tk.accent_primary),
                    )
                    .on_hover_text(
                        "Uebernimmt die Geometrie der aktiven Baugruppe automatisch ins CalculiX & Toleranz-Lab",
                    )
                    .clicked()
                {
                    ui_action = AssemblyUiAction::OpenCalculixLabFromAssembly;
                }
            });
        });

    if user_mutated {
        state.bvh_scene_epoch = state.bvh_scene_epoch.saturating_add(1);
        state.revision = state.revision.saturating_add(1);
    }
    ui_action
}

fn format_motion_value(kind: MotionKind, val: f64, unit: crate::ui::i18n::UnitSystem) -> String {
    if !val.is_finite() {
        return "ungueltig".to_string();
    }
    match kind {
        MotionKind::TranslateMm => unit.format_length(val),
        MotionKind::RotateDeg => format!("{val:.2}°"),
    }
}

fn format_optional_clearance(
    clearance_mm: Option<f64>,
    unit: crate::ui::i18n::UnitSystem,
) -> String {
    match clearance_mm {
        Some(v) if v.is_finite() => unit.format_length(v),
        _ => "n/v".to_string(),
    }
}

fn format_point_mm_f64(pt: [f64; 3]) -> String {
    if pt.iter().all(|v| v.is_finite()) {
        format!("[{:.3}, {:.3}, {:.3}] mm", pt[0], pt[1], pt[2])
    } else {
        "[ungueltig]".to_string()
    }
}

fn drag_motion_length_mm(ui: &mut egui::Ui, val: &mut f64, prefix: &str) {
    if val.is_finite() {
        crate::ui::i18n::drag_length_mm_prefixed(ui, val, prefix, 1.0, -10_000.0..=10_000.0);
    } else {
        let mut edit = 0.0_f64;
        let resp = crate::ui::i18n::drag_length_mm_prefixed(
            ui,
            &mut edit,
            prefix,
            1.0,
            -10_000.0..=10_000.0,
        );
        if (resp.dragged() || resp.lost_focus()) && edit.is_finite() {
            *val = edit;
        }
    }
}

fn drag_motion_scalar(ui: &mut egui::Ui, val: &mut f64, prefix: &str, suffix: &str, speed: f64) {
    if val.is_finite() {
        let mut dv = egui::DragValue::new(val).prefix(prefix).speed(speed);
        if !suffix.is_empty() {
            dv = dv.suffix(suffix);
        }
        ui.add(dv);
    } else {
        let mut edit = 0.0_f64;
        let mut dv = egui::DragValue::new(&mut edit).prefix(prefix).speed(speed);
        if !suffix.is_empty() {
            dv = dv.suffix(suffix);
        }
        let resp = ui.add(dv);
        if (resp.dragged() || resp.lost_focus()) && edit.is_finite() {
            *val = edit;
        }
    }
}

fn ui_motion_study_panel(
    state: &mut AssemblyWorkspaceState,
    ui: &mut egui::Ui,
    status_toast: &mut String,
) -> AssemblyUiAction {
    let mut action = AssemblyUiAction::None;
    let unit = active_unit_system();
    let tk = active_theme_tokens();

    ui.add_space(6.0);
    ui.separator();
    ui.strong("Kinematik-Bewegungsstudie (Kollisions- & Abstandspruefung)");

    // 1. Target ComponentId selector (unambiguous `#{id} {name}`) & Coverage Mode selector
    let comp_choices: Vec<(ComponentId, String)> = state
        .assembly
        .components
        .iter()
        .map(|c| {
            let tag = if c.fixed {
                " [FIX]"
            } else if c.suppressed {
                " [UNTERDR.]"
            } else {
                ""
            };
            (c.id, format!("#{} {}{}", c.id, c.name, tag))
        })
        .collect();

    let target_selected_text = if let Some(explicit_id) = state.motion_target_comp_id {
        comp_choices
            .iter()
            .find(|(cid, _)| *cid == explicit_id)
            .map(|(_, lbl)| lbl.clone())
            .unwrap_or_else(|| format!("#{explicit_id} [FEHLT]"))
    } else if let Some(auto_id) = state.resolved_motion_target_id() {
        comp_choices
            .iter()
            .find(|(cid, _)| *cid == auto_id)
            .map(|(_, lbl)| format!("Auto: {lbl}"))
            .unwrap_or_else(|| format!("Auto: #{auto_id}"))
    } else {
        "(Keine Komponente)".to_string()
    };

    ui.horizontal_wrapped(|ui| {
        ui.label("Ziel:");
        egui::ComboBox::from_id_salt("motion_target_comp_cb")
            .selected_text(target_selected_text)
            .width(175.0)
            .show_ui(ui, |ui| {
                ui.selectable_value(
                    &mut state.motion_target_comp_id,
                    None,
                    "Auto (Auswahl / frei)",
                );
                for (cid, lbl) in &comp_choices {
                    ui.selectable_value(&mut state.motion_target_comp_id, Some(*cid), lbl);
                }
            });
        ui.label("Abdeckung:");
        ui.selectable_value(
            &mut state.motion_coverage_mode,
            MotionCoverageMode::ConservativeInterval,
            MotionCoverageMode::ConservativeInterval.label_de(),
        )
        .on_hover_text(
            "Mathematisch konservative Lipschitz-Intervallpruefung mit adaptiver Bisektion ueber den gesamten Bereich",
        );
        ui.selectable_value(
            &mut state.motion_coverage_mode,
            MotionCoverageMode::DiscreteSamplesOnly,
            MotionCoverageMode::DiscreteSamplesOnly.label_de(),
        )
        .on_hover_text(
            "Prueft nur diskrete Stichproben-Frames — Zwischenraeume bleiben ungeprueft (kein verifiziertes Bereichsurteil)",
        );
    });

    // 2. Motion kind, axis (X/Y/Z + custom f64 origin/dir), range (f64), expanded steps (2..=360)
    ui.horizontal_wrapped(|ui| {
        let len_sfx = unit.length_suffix();
        ui.selectable_value(
            &mut state.motion_kind,
            MotionKind::TranslateMm,
            format!("Linear ({len_sfx})"),
        );
        ui.selectable_value(
            &mut state.motion_kind,
            MotionKind::RotateDeg,
            "Rotation (°)",
        );
        for ax in [MateAxis::X, MateAxis::Y, MateAxis::Z] {
            let selected = !state.motion_use_custom_axis && state.motion_axis == ax;
            if ui.selectable_label(selected, format!("{ax:?}")).clicked() {
                state.motion_axis = ax;
                state.motion_use_custom_axis = false;
            }
        }
        let custom_toggled = ui
            .checkbox(&mut state.motion_use_custom_axis, "Freie Achse (f64)")
            .on_hover_text(
                "Benutzerdefinierten Achsen-Ursprung (mm) und Richtungsvektor in f64 vorgeben",
            )
            .changed();
        if custom_toggled && state.motion_use_custom_axis {
            let dir_norm = (state.motion_custom_axis_dir[0].powi(2)
                + state.motion_custom_axis_dir[1].powi(2)
                + state.motion_custom_axis_dir[2].powi(2))
            .sqrt();
            if !dir_norm.is_finite() || dir_norm <= 1e-12 {
                state.motion_custom_axis_dir = state.motion_axis.unit_vec();
            }
            if state
                .motion_custom_origin_mm
                .iter()
                .all(|v| v.is_finite() && v.abs() <= 1e-12)
            {
                if let Some(tid) = state.resolved_motion_target_id() {
                    if let Some(tc) = state.assembly.components.iter().find(|c| c.id == tid) {
                        state.motion_custom_origin_mm = tc.translation_mm;
                    }
                }
            }
        }
        if state.motion_kind == MotionKind::TranslateMm {
            drag_motion_length_mm(ui, &mut state.motion_start, "Start ");
            drag_motion_length_mm(ui, &mut state.motion_end, "Ende ");
        } else {
            drag_motion_scalar(ui, &mut state.motion_start, "Start ", "°", 1.0);
            drag_motion_scalar(ui, &mut state.motion_end, "Ende ", "°", 1.0);
        }
        if (2..=360).contains(&state.motion_steps) {
            ui.add(
                egui::DragValue::new(&mut state.motion_steps)
                    .prefix("Schritte ")
                    .range(2..=360),
            );
        } else {
            let mut edit_steps = state.motion_steps.clamp(2, 360);
            let resp = ui.add(
                egui::DragValue::new(&mut edit_steps)
                    .prefix("Schritte ")
                    .range(2..=360),
            );
            if resp.dragged() || resp.lost_focus() {
                state.motion_steps = edit_steps;
            }
        }
    });

    if state.motion_use_custom_axis {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Ursprung (mm):").small());
            drag_motion_scalar(ui, &mut state.motion_custom_origin_mm[0], "Ox ", "", 0.5);
            drag_motion_scalar(ui, &mut state.motion_custom_origin_mm[1], "Oy ", "", 0.5);
            drag_motion_scalar(ui, &mut state.motion_custom_origin_mm[2], "Oz ", "", 0.5);
            ui.separator();
            ui.label(RichText::new("Richtung:").small());
            drag_motion_scalar(ui, &mut state.motion_custom_axis_dir[0], "Dx ", "", 0.05);
            drag_motion_scalar(ui, &mut state.motion_custom_axis_dir[1], "Dy ", "", 0.05);
            drag_motion_scalar(ui, &mut state.motion_custom_axis_dir[2], "Dz ", "", 0.05);
        });
    }

    // 3. Pre-render Frame-0 freshness invalidation BEFORE rendering Run/Cancel, status badges,
    //    frame scrubber, or Apply button (ZERO stale green text even for 1 frame!).
    let _ = state.sync_motion_freshness();
    let live_cfg_res = state.build_motion_study_config();
    let live_identity = live_cfg_res
        .as_ref()
        .ok()
        .map(|cfg| MotionStudyRequestIdentity::compute(&state.assembly, state.assembly_out(), cfg));

    // 4. Non-blocking Run / Cancel controls
    ui.horizontal_wrapped(|ui| {
        let can_start = !state.motion_job_running && live_cfg_res.is_ok();
        let start_btn = ui.add_enabled(
            can_start,
            egui::Button::new(
                RichText::new("Bewegungsstudie starten")
                    .strong()
                    .color(tk.accent_info),
            ),
        );
        if start_btn.clicked() {
            if let (Ok(config), Some(identity)) = (live_cfg_res.clone(), live_identity.clone()) {
                action = AssemblyUiAction::RunMotionStudy { config, identity };
                *status_toast = "Bewegungsstudie wird im Hintergrund gestartet...".to_string();
            }
        }
        if state.motion_job_running {
            ui.colored_label(
                tk.accent_info,
                RichText::new(format!(
                    "Hintergrund-Bewegungsstudie laeuft (Gen #{})...",
                    state.motion_job_generation
                ))
                .strong(),
            );
            if ui
                .button(RichText::new("Abbrechen").strong().color(tk.accent_primary))
                .on_hover_text("Laufende Hintergrund-Bewegungsstudie sofort abbrechen")
                .clicked()
            {
                action = AssemblyUiAction::CancelMotionStudy;
                *status_toast = "Abbruch der laufenden Bewegungsstudie angefordert...".to_string();
            }
        }
    });

    if let Err(ref cfg_err) = live_cfg_res {
        ui.colored_label(
            tk.accent_primary,
            RichText::new(format!("Eingabefehler: {cfg_err}")).small(),
        );
    }

    if let Some(ref notice) = state.motion_last_discarded_notice {
        Frame::NONE
            .fill(tk.warning_bg)
            .stroke(Stroke::new(1.0_f32, tk.accent_warning))
            .corner_radius(CornerRadius::same(4))
            .inner_margin(Margin::symmetric(8, 5))
            .show(ui, |ui| {
                ui.colored_label(
                    tk.accent_warning,
                    RichText::new(format!("Hinweis: {notice}")).small().strong(),
                );
            });
    }

    if let Some(ref err) = state.motion_last_error {
        let duplicate_in_fresh_failed = state.motion_report.as_ref().is_some_and(|r| {
            r.status == MotionStudyStatus::Failed && state.motion_stale_reasons.is_empty()
        });
        if !duplicate_in_fresh_failed {
            ui.colored_label(
                tk.accent_primary,
                RichText::new(format!("Fehler: {err}")).small(),
            );
        }
    }

    // 5. Honest Status Banner (STALE FIRST, otherwise exhaustive 6-state MotionStudyStatus)
    let is_stale = state.motion_report.is_some()
        && (!state.motion_stale_reasons.is_empty()
            || state.motion_captured_identity.is_none()
            || state.motion_captured_identity.as_ref() != live_identity.as_ref());

    if is_stale {
        let stale_summary = state.motion_report.as_ref().map(|mrep| {
            format!(
                "Vorheriger Bericht fuer '{}' ({} Frames) passt nicht mehr zum aktuellen Stand:",
                mrep.component_name,
                mrep.frames.len()
            )
        });
        Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.5_f32, tk.accent_primary))
            .corner_radius(CornerRadius::same(5))
            .inner_margin(Margin::symmetric(10, 8))
            .show(ui, |ui| {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new("VERALTET / STALE — NEUBERECHNUNG ERFORDERLICH")
                        .strong()
                        .size(13.0),
                );
                if let Some(summary) = stale_summary {
                    ui.label(RichText::new(summary).small().color(tk.text_primary));
                }
                if state.motion_stale_reasons.is_empty() {
                    ui.label(
                        RichText::new(
                            "- Baugruppe, Zielkomponente oder Studienparameter wurden geaendert.",
                        )
                        .small()
                        .color(tk.text_primary),
                    );
                } else {
                    for reason in &state.motion_stale_reasons {
                        ui.label(
                            RichText::new(format!("- {reason}"))
                                .small()
                                .color(tk.text_primary),
                        );
                    }
                }
                ui.label(
                    RichText::new(
                        "Keine gueltige Kollisionsaussage fuer den aktuellen Stand. Vorschau-Uebernahme ist gesperrt.",
                    )
                    .small()
                    .color(tk.accent_warning),
                );
            });
        ui.add_space(3.0);
        ui.add_enabled(
            false,
            egui::Button::new("Vorschau-Position uebernehmen (1 Undo)"),
        )
        .on_disabled_hover_text(
            "Gesperrt: Bewegungsstudie ist VERALTET / STALE — bitte zuerst neu berechnen.",
        );
    } else if state.motion_report.is_some() {
        if let Some(ref mrep) = state.motion_report {
            let range_txt = format!(
                "{} .. {}",
                format_motion_value(mrep.kind, mrep.start_val, unit),
                format_motion_value(mrep.kind, mrep.end_val, unit)
            );
            let target_txt = match mrep.resolved_component_id {
                Some(cid) => format!("#{cid} {}", mrep.component_name),
                None => mrep.component_name.clone(),
            };
            let timing_txt = format!(
                "Zeit: Gesamt {:.1} ms | Berechnung {:.1} ms | OCCT-Wartezeit {:.1} ms",
                mrep.timing.total_elapsed_ms,
                mrep.timing.compute_ms,
                mrep.timing.occt_mutex_wait_ms
            );

            match mrep.status {
                MotionStudyStatus::Colliding => {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.5_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new("KOLLISION ERKANNT").strong().size(13.0),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Ziel: {target_txt} | Bereich: {range_txt} | Gueltige Frames: {} (ungueltig: {})",
                                    mrep.valid_frame_count, mrep.invalid_frame_count
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                            if let Some(ref cd) = mrep.first_collision_detail {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!(
                                        "Kollisionspaar: #{} {} <-> #{} {}",
                                        cd.comp_a_id, cd.comp_a_name, cd.comp_b_id, cd.comp_b_name
                                    ))
                                    .small()
                                    .strong(),
                                );
                                let sample_txt = format_motion_value(mrep.kind, cd.value, unit);
                                let interval_txt = match cd.interval {
                                    Some((a, b)) => format!(
                                        " | Klammer-Intervall: [{} .. {}] (Toleranz: {})",
                                        format_motion_value(mrep.kind, a, unit),
                                        format_motion_value(mrep.kind, b, unit),
                                        format_motion_value(mrep.kind, cd.interval_tolerance, unit)
                                    ),
                                    None => format!(
                                        " | Intervall-Toleranz: {}",
                                        format_motion_value(mrep.kind, cd.interval_tolerance, unit)
                                    ),
                                };
                                ui.label(
                                    RichText::new(format!(
                                        "Stichprobe: {sample_txt}{interval_txt}"
                                    ))
                                    .small()
                                    .color(tk.text_primary),
                                );
                                ui.label(
                                    RichText::new(format!(
                                        "Kontakt-/Naeherungspunkte: A {} | B {}",
                                        format_point_mm_f64(cd.point_a_mm),
                                        format_point_mm_f64(cd.point_b_mm)
                                    ))
                                    .small()
                                    .color(tk.text_primary),
                                );
                                ui.label(
                                    RichText::new(format!(
                                        "Durchdringungsvolumen: {} | Min. Abstand (Paar): {} | Min. Gesamtabstand: {}",
                                        unit.format_volume_mm3(cd.interference_volume_mm3),
                                        unit.format_length(cd.min_distance_mm),
                                        format_optional_clearance(
                                            mrep.overall_min_clearance_mm,
                                            unit
                                        )
                                    ))
                                    .small()
                                    .color(tk.text_primary),
                                );
                            } else {
                                let first_txt = mrep
                                    .first_collision_value
                                    .map(|v| format_motion_value(mrep.kind, v, unit))
                                    .unwrap_or_else(|| "n/v".to_string());
                                ui.label(
                                    RichText::new(format!(
                                        "Erste erkannte Kollision bei: {first_txt} | Min. Abstand: {}",
                                        format_optional_clearance(
                                            mrep.overall_min_clearance_mm,
                                            unit
                                        )
                                    ))
                                    .small()
                                    .color(tk.text_primary),
                                );
                            }
                            ui.label(RichText::new(&timing_txt).small().color(tk.text_muted));
                            for reason in &mrep.unverified_reasons {
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(format!("- Hinweis: {reason}")).small(),
                                );
                            }
                            for warn in &mrep.warnings {
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(format!("- Warnung: {warn}")).small(),
                                );
                            }
                        });
                }
                MotionStudyStatus::VerifiedRange => {
                    Frame::NONE
                        .fill(tk.success_bg)
                        .stroke(Stroke::new(1.5_f32, tk.accent_success))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_success,
                                RichText::new("BEREICH KONSERVATIV GEPRUEFT (KEINE KOLLISION)")
                                    .strong()
                                    .size(13.0),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Ziel: {target_txt} | Verifizierter Bereich: {range_txt} | Zertifizierte Intervalle: {} (adaptive Auswertungen: {}, Frames: {})",
                                    mrep.certified_interval_count,
                                    mrep.adaptive_eval_count,
                                    mrep.valid_frame_count
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Min. Abstand: {} | {timing_txt}",
                                    format_optional_clearance(mrep.overall_min_clearance_mm, unit)
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                            if !mrep.coverage_summary_de.is_empty() {
                                ui.label(
                                    RichText::new(&mrep.coverage_summary_de)
                                        .small()
                                        .color(tk.text_primary),
                                );
                            }
                            ui.label(
                                RichText::new(
                                    "Hinweis: Geometrisches Kollisions- & Abstands-Screening — KEINE reale Maschinen- oder Betriebsfreigabe.",
                                )
                                .small()
                                .color(tk.text_muted),
                            );
                        });
                }
                MotionStudyStatus::SampledOnly => {
                    Frame::NONE
                        .fill(tk.info_bg)
                        .stroke(Stroke::new(1.5_f32, tk.accent_warning))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new(
                                    "NUR STICHPROBEN GEPRUEFT (ZWISCHENRAEUME UNGEPRUEFT)",
                                )
                                .strong()
                                .size(13.0),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Ziel: {target_txt} | Bereich: {range_txt} | Stichproben: {} gueltig | Min. Stichproben-Abstand: {}",
                                    mrep.valid_frame_count,
                                    format_optional_clearance(mrep.overall_min_clearance_mm, unit)
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                            ui.label(RichText::new(&timing_txt).small().color(tk.text_muted));
                            ui.colored_label(
                                tk.accent_info,
                                RichText::new(
                                    "Zwischen den Stichproben liegende Hindernisse wurden NICHT geprueft. Fuer kontinuierliche Bereichspruefung 'Konservative Intervallpruefung' waehlen.",
                                )
                                .small(),
                            );
                            for reason in &mrep.unverified_reasons {
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(format!("- {reason}")).small(),
                                );
                            }
                        });
                }
                MotionStudyStatus::IncompleteUnverified => {
                    Frame::NONE
                        .fill(tk.warning_bg)
                        .stroke(Stroke::new(1.5_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new("UNVOLLSTAENDIG / NICHT VERIFIZIERT")
                                    .strong()
                                    .size(13.0),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Ziel: {target_txt} | Bereich: {range_txt} | Frames: {} gueltig / {} ungueltig | Intervalle: {} zertifiziert / {} unzertifiziert (adaptive Auswertungen: {})",
                                    mrep.valid_frame_count,
                                    mrep.invalid_frame_count,
                                    mrep.certified_interval_count,
                                    mrep.uncertified_interval_count,
                                    mrep.adaptive_eval_count
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                            if mrep.unverified_reasons.is_empty() && mrep.warnings.is_empty() {
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(
                                        "- Bereich konnte nicht vollstaendig verifiziert werden.",
                                    )
                                    .small(),
                                );
                            } else {
                                for reason in &mrep.unverified_reasons {
                                    ui.colored_label(
                                        tk.accent_primary,
                                        RichText::new(format!("- {reason}")).small(),
                                    );
                                }
                                for warn in &mrep.warnings {
                                    ui.colored_label(
                                        tk.accent_warning,
                                        RichText::new(format!("- Warnung: {warn}")).small(),
                                    );
                                }
                            }
                            ui.label(RichText::new(&timing_txt).small().color(tk.text_muted));
                        });
                }
                MotionStudyStatus::Cancelled => {
                    Frame::NONE
                        .fill(tk.warning_bg)
                        .stroke(Stroke::new(1.5_f32, tk.accent_warning))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new("ABGEBROCHEN").strong().size(13.0),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Ziel: {target_txt} | Abgebrochen nach {} gueltigen Frames ({} adaptive Auswertungen). {timing_txt}",
                                    mrep.valid_frame_count, mrep.adaptive_eval_count
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                            for reason in &mrep.unverified_reasons {
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(format!("- {reason}")).small(),
                                );
                            }
                        });
                }
                MotionStudyStatus::Failed => {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.5_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new("FEHLGESCHLAGEN").strong().size(13.0),
                            );
                            ui.label(
                                RichText::new(format!("Ziel: {target_txt} | {timing_txt}"))
                                    .small()
                                    .color(tk.text_primary),
                            );
                            for reason in &mrep.unverified_reasons {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!("- {reason}")).small(),
                                );
                            }
                            for warn in &mrep.warnings {
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(format!("- Warnung: {warn}")).small(),
                                );
                            }
                        });
                }
            }
        }

        // 6. Safe Non-Mutating Frame Preview Scrubber & Explicit Atomic Apply (fresh report only)
        let frame_count = state
            .motion_report
            .as_ref()
            .map(|r| r.frames.len())
            .unwrap_or(0);
        if frame_count > 0 {
            ui.add_space(4.0);
            let max_idx = frame_count.saturating_sub(1);
            let mut preview_idx = state.motion_preview_frame_idx.unwrap_or(0).min(max_idx);

            Frame::NONE
                .fill(tk.faint_bg)
                .stroke(Stroke::new(1.0_f32, tk.border))
                .corner_radius(CornerRadius::same(4))
                .inner_margin(Margin::symmetric(8, 6))
                .show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new("Frame-Vorschau (nur Ansicht, 0 Undo):")
                                .small()
                                .strong(),
                        );
                        if ui
                            .add_enabled(preview_idx > 0, egui::Button::new("<").small())
                            .clicked()
                        {
                            preview_idx = preview_idx.saturating_sub(1);
                        }
                        ui.add(
                            egui::Slider::new(&mut preview_idx, 0..=max_idx)
                                .prefix("Frame ")
                                .show_value(true),
                        );
                        if ui
                            .add_enabled(preview_idx < max_idx, egui::Button::new(">").small())
                            .clicked()
                        {
                            preview_idx = (preview_idx + 1).min(max_idx);
                        }
                    });
                    state.motion_preview_frame_idx = Some(preview_idx);

                    if let Some(ref mrep) = state.motion_report {
                        if let Some(frame) = mrep.frames.get(preview_idx) {
                            let val_txt = format_motion_value(mrep.kind, frame.value, unit);
                            let clr_txt = format_optional_clearance(frame.min_clearance_mm, unit);
                            let pair_suffix = match &frame.min_clearance_pair {
                                Some((a, b)) => format!(" ({a} <-> {b})"),
                                None => String::new(),
                            };
                            ui.label(
                                RichText::new(format!(
                                    "Frame {}/{}: Wert = {val_txt} | Min. Abstand = {clr_txt}{pair_suffix}",
                                    preview_idx + 1,
                                    frame_count
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Ziel-Pose (Vorschau): Pos [{:.3}, {:.3}, {:.3}] mm | Rot [{:.2}, {:.2}, {:.2}]°",
                                    frame.target_pose_translation_mm[0],
                                    frame.target_pose_translation_mm[1],
                                    frame.target_pose_translation_mm[2],
                                    frame.target_pose_rotation_deg[0],
                                    frame.target_pose_rotation_deg[1],
                                    frame.target_pose_rotation_deg[2]
                                ))
                                .small()
                                .color(tk.text_muted),
                            );
                            if frame.kinematic_lin_residual_mm.is_some()
                                || frame.kinematic_ang_residual_deg.is_some()
                            {
                                ui.label(
                                    RichText::new(format!(
                                        "Kinematik-Restfehler: {:.4} mm / {:.2}°",
                                        frame.kinematic_lin_residual_mm.unwrap_or(0.0),
                                        frame.kinematic_ang_residual_deg.unwrap_or(0.0)
                                    ))
                                    .small()
                                    .color(tk.text_muted),
                                );
                            }
                            if !frame.valid {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!(
                                        "Frame-Status: UNGUELTIG — {}",
                                        frame
                                            .invalid_reason
                                            .as_deref()
                                            .unwrap_or("Kinematisch nicht verifiziert")
                                    ))
                                    .small()
                                    .strong(),
                                );
                            } else if frame.has_collision {
                                let pairs = frame
                                    .colliding_pairs
                                    .iter()
                                    .map(|(a, b)| format!("{a} <-> {b}"))
                                    .collect::<Vec<_>>()
                                    .join(", ");
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!(
                                        "Frame-Status: KOLLISION ({} Paare, Vol. {}): {pairs}",
                                        frame.collision_count,
                                        unit.format_volume_mm3(frame.max_interference_volume_mm3)
                                    ))
                                    .small()
                                    .strong(),
                                );
                            } else {
                                let (frame_lbl, frame_col) =
                                    if mrep.status == MotionStudyStatus::VerifiedRange {
                                        (
                                            "Frame-Status: Kein Durchdringungskontakt (Teil des zertifizierten Bereichs)",
                                            tk.accent_success,
                                        )
                                    } else {
                                        (
                                            "Frame-Status: Einzelstichprobe ohne erkannte Kollision (kein Bereichsnachweis)",
                                            tk.text_primary,
                                        )
                                    };
                                ui.colored_label(frame_col, RichText::new(frame_lbl).small());
                            }
                        }
                    }

                    let apply_gate = state.can_apply_motion_preview_frame(preview_idx);
                    let apply_resp = ui.add_enabled(
                        apply_gate.is_ok(),
                        egui::Button::new(
                            RichText::new("Vorschau-Position uebernehmen (1 Undo)").strong(),
                        ),
                    );
                    let apply_resp = match &apply_gate {
                        Ok(()) => apply_resp.on_hover_text(
                            "Uebernimmt die Ziel-Pose dieses Frames atomar auf die Baugruppe (genau 1 Undo-Schritt)",
                        ),
                        Err(reason) => {
                            apply_resp.on_disabled_hover_text(format!("Gesperrt: {reason}"))
                        }
                    };
                    if apply_resp.clicked() && apply_gate.is_ok() {
                        action = AssemblyUiAction::ApplyMotionPreviewPose {
                            frame_index: preview_idx,
                        };
                        *status_toast = format!(
                            "Uebernahme von Vorschau-Frame #{} angefordert (1 Undo)...",
                            preview_idx + 1
                        );
                    }
                });
        }
    }

    action
}

fn transform_local_mesh_to_world(
    lm: &RenderMesh,
    translation_mm: [f64; 3],
    rotation_deg: [f64; 3],
) -> RenderMesh {
    let rot_d = glam::DMat4::from_rotation_z(rotation_deg[2].to_radians())
        * glam::DMat4::from_rotation_y(rotation_deg[1].to_radians())
        * glam::DMat4::from_rotation_x(rotation_deg[0].to_radians());
    let model_d = glam::DMat4::from_translation(glam::DVec3::from_array(translation_mm)) * rot_d;
    let xform_pt = |p: [f64; 3]| -> [f64; 3] {
        model_d
            .transform_point3(glam::DVec3::from_array(p))
            .to_array()
    };
    let xform_dir = |v: [f32; 3]| -> [f32; 3] {
        let d = rot_d
            .transform_vector3(glam::DVec3::new(
                f64::from(v[0]),
                f64::from(v[1]),
                f64::from(v[2]),
            ))
            .normalize_or_zero();
        [d.x as f32, d.y as f32, d.z as f32]
    };

    let positions: Vec<[f32; 3]> = (0..lm.positions.len())
        .filter_map(|i| lm.world_position_f64(i))
        .map(|p| {
            let w = xform_pt(p);
            [w[0] as f32, w[1] as f32, w[2] as f32]
        })
        .collect();
    let normals: Vec<[f32; 3]> = lm.normals.iter().map(|&n| xform_dir(n)).collect();
    let edge_positions: Vec<[f32; 3]> = (0..lm.edge_positions.len())
        .filter_map(|i| lm.edge_world_position_f64(i))
        .map(|p| {
            let w = xform_pt(p);
            [w[0] as f32, w[1] as f32, w[2] as f32]
        })
        .collect();
    let faces = lm
        .faces
        .iter()
        .map(|f| {
            let mut wf = f.clone();
            let c = xform_pt(f.centroid_world_f64());
            let ao = xform_pt(f.axis_origin_world_f64());
            wf.centroid = [c[0] as f32, c[1] as f32, c[2] as f32];
            wf.centroid_f64 = f.has_exact_centroid_f64().then_some(c);
            wf.axis_origin = [ao[0] as f32, ao[1] as f32, ao[2] as f32];
            wf.axis_origin_f64 = f.axis_origin_f64.map(|_| ao);
            wf.normal = xform_dir(f.normal);
            let fmin = f.bbox_min_world_f64();
            let fmax = f.bbox_max_world_f64();
            let mut bmin = [f64::INFINITY; 3];
            let mut bmax = [f64::NEG_INFINITY; 3];
            for cx in [fmin[0], fmax[0]] {
                for cy in [fmin[1], fmax[1]] {
                    for cz in [fmin[2], fmax[2]] {
                        let wp = xform_pt([cx, cy, cz]);
                        for k in 0..3 {
                            bmin[k] = bmin[k].min(wp[k]);
                            bmax[k] = bmax[k].max(wp[k]);
                        }
                    }
                }
            }
            wf.bbox_min = [bmin[0] as f32, bmin[1] as f32, bmin[2] as f32];
            wf.bbox_max = [bmax[0] as f32, bmax[1] as f32, bmax[2] as f32];
            wf.bbox_min_f64 = f.bbox_min_f64.map(|_| bmin);
            wf.bbox_max_f64 = f.bbox_max_f64.map(|_| bmax);
            wf
        })
        .collect();
    let edges = lm
        .edges
        .iter()
        .map(|e| {
            let mut we = e.clone();
            let m = xform_pt(e.midpoint_world_f64());
            we.midpoint = [m[0] as f32, m[1] as f32, m[2] as f32];
            we.midpoint_f64 = e.has_exact_midpoint_f64().then_some(m);
            we.tangent = xform_dir(e.tangent);
            let emin = e.bbox_min_world_f64();
            let emax = e.bbox_max_world_f64();
            let mut bmin = [f64::INFINITY; 3];
            let mut bmax = [f64::NEG_INFINITY; 3];
            for cx in [emin[0], emax[0]] {
                for cy in [emin[1], emax[1]] {
                    for cz in [emin[2], emax[2]] {
                        let wp = xform_pt([cx, cy, cz]);
                        for k in 0..3 {
                            bmin[k] = bmin[k].min(wp[k]);
                            bmax[k] = bmax[k].max(wp[k]);
                        }
                    }
                }
            }
            we.bbox_min = [bmin[0] as f32, bmin[1] as f32, bmin[2] as f32];
            we.bbox_max = [bmax[0] as f32, bmax[1] as f32, bmax[2] as f32];
            we.bbox_min_f64 = e.bbox_min_f64.map(|_| bmin);
            we.bbox_max_f64 = e.bbox_max_f64.map(|_| bmax);
            we
        })
        .collect();
    let new_origin_offset_mm = xform_pt(lm.origin_offset_mm);
    let local_positions: Vec<[f32; 3]> = if lm.has_floating_origin_local() {
        lm.local_positions
            .iter()
            .map(|&p| {
                let d = rot_d.transform_vector3(glam::DVec3::new(
                    f64::from(p[0]),
                    f64::from(p[1]),
                    f64::from(p[2]),
                ));
                [d.x as f32, d.y as f32, d.z as f32]
            })
            .collect()
    } else {
        Vec::new()
    };
    let local_edge_positions: Vec<[f32; 3]> = if lm.has_floating_origin_local_edges() {
        lm.local_edge_positions
            .iter()
            .map(|&p| {
                let d = rot_d.transform_vector3(glam::DVec3::new(
                    f64::from(p[0]),
                    f64::from(p[1]),
                    f64::from(p[2]),
                ));
                [d.x as f32, d.y as f32, d.z as f32]
            })
            .collect()
    } else {
        Vec::new()
    };
    RenderMesh {
        positions,
        normals,
        vert_face_ids: lm.vert_face_ids.clone(),
        indices: lm.indices.clone(),
        edge_positions,
        edge_segment_ids: lm.edge_segment_ids.clone(),
        faces,
        edges,
        origin_offset_mm: new_origin_offset_mm,
        local_positions,
        local_edge_positions,
    }
}

/// Ensures every component in `out` has a populated world-space `comp.mesh` (transforming from
/// `comp.local_mesh` whenever `comp.mesh` is empty in Lightweight LDR mode) so 3D picking,
/// 3D mate inference (`infer_mate_from_picked_faces`), and wireframe display work identically.
pub fn ensure_component_world_meshes(out: &mut AssemblyBuildOutput) {
    for comp in &mut out.components {
        if comp.mesh.positions.is_empty() {
            if let Some(ref lm) = comp.local_mesh {
                if !lm.positions.is_empty() {
                    comp.mesh =
                        transform_local_mesh_to_world(lm, comp.translation_mm, comp.rotation_deg);
                }
            }
        }
    }
}

fn solve_assembly_with_mode(state: &AssemblyWorkspaceState) -> AssemblyBuildOutput {
    let defl = state.solve_deflection_mm.clamp(0.01, 2.0);
    let mut out = if state.lightweight_ldr_mode {
        state.assembly.solve_and_build_lightweight(defl, None)
    } else {
        state.assembly.solve_and_build(defl)
    };
    ensure_component_world_meshes(&mut out);
    out
}

fn component_color32(rgb: [f32; 3]) -> Color32 {
    let [r, g, b] = rgb;
    let lum = 0.299 * r + 0.587 * g + 0.114 * b;
    let scale = if lum > 0.72 { 0.72 / lum } else { 1.0 };
    Color32::from_rgb(
        (r * scale * 255.0).clamp(0.0, 255.0) as u8,
        (g * scale * 255.0).clamp(0.0, 255.0) as u8,
        (b * scale * 255.0).clamp(0.0, 255.0) as u8,
    )
}

fn assembly_world_bbox(out: &AssemblyBuildOutput) -> Option<([f64; 3], [f64; 3])> {
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    let mut any = false;
    for comp in &out.components {
        if !comp.leaf_instances.is_empty() {
            for leaf in &comp.leaf_instances {
                if leaf.world_bbox_min_f64.iter().all(|v| v.is_finite())
                    && leaf.world_bbox_max_f64.iter().all(|v| v.is_finite())
                {
                    any = true;
                    for k in 0..3 {
                        bmin[k] = bmin[k].min(leaf.world_bbox_min_f64[k]);
                        bmax[k] = bmax[k].max(leaf.world_bbox_max_f64[k]);
                    }
                }
            }
        } else if !comp.mesh.positions.is_empty() {
            for idx in 0..comp.mesh.positions.len() {
                if let Some(v) = comp.mesh.world_position_f64(idx) {
                    any = true;
                    for k in 0..3 {
                        bmin[k] = bmin[k].min(v[k]);
                        bmax[k] = bmax[k].max(v[k]);
                    }
                }
            }
        } else if let Some(ref lm) = comp.local_mesh {
            if !lm.positions.is_empty() {
                any = true;
                let mut lmin = [f64::INFINITY; 3];
                let mut lmax = [f64::NEG_INFINITY; 3];
                for idx in 0..lm.positions.len() {
                    if let Some(p) = lm.world_position_f64(idx) {
                        for k in 0..3 {
                            lmin[k] = lmin[k].min(p[k]);
                            lmax[k] = lmax[k].max(p[k]);
                        }
                    }
                }
                let model =
                    glam::DMat4::from_cols_array_2d(&hainbuch_core::assembly::mat4_from_pose_f64(
                        comp.translation_mm,
                        comp.rotation_deg,
                    ));
                for cx in [lmin[0], lmax[0]] {
                    for cy in [lmin[1], lmax[1]] {
                        for cz in [lmin[2], lmax[2]] {
                            let wp = model.transform_point3(glam::DVec3::new(cx, cy, cz));
                            bmin[0] = bmin[0].min(wp.x);
                            bmin[1] = bmin[1].min(wp.y);
                            bmin[2] = bmin[2].min(wp.z);
                            bmax[0] = bmax[0].max(wp.x);
                            bmax[1] = bmax[1].max(wp.y);
                            bmax[2] = bmax[2].max(wp.z);
                        }
                    }
                }
            }
        }
    }
    if any {
        Some((bmin, bmax))
    } else {
        None
    }
}

fn next_comp_id(asm: &AssemblyDocument) -> u32 {
    asm.components.iter().map(|c| c.id).max().unwrap_or(0) + 1
}

/// Fast warm-cache picking against a pre-synced two-level BLAS/TLAS [`AssemblyBvh`] using exact
/// analytical `f64` camera rays (`OrbitCamera::screen_ray_rel_f64`).
#[cfg(test)]
pub fn pick_assembly_face_ray_bvh(
    bvh: &AssemblyBvh,
    camera: &OrbitCamera,
    u: f32,
    v: f32,
    aspect: f32,
) -> Option<AssemblyFacePick> {
    bvh.raycast_camera_f64(camera, u, v, aspect)
        .map(AssemblyFacePick::from)
}

/// Exact `f64` BLAS/TLAS picking directly from an `OrbitCamera` (perspective or orthographic).
#[cfg(test)]
pub fn pick_assembly_face_ray_camera(
    out: &AssemblyBuildOutput,
    camera: &OrbitCamera,
    u: f32,
    v: f32,
    aspect: f32,
) -> Option<AssemblyFacePick> {
    let mut bvh = AssemblyBvh::new();
    let hidden = HashSet::new();
    bvh.sync(out, &hidden, 0);
    pick_assembly_face_ray_bvh(&bvh, camera, u, v, aspect)
}

/// Exact `f64` BLAS/TLAS ray-picking across all components and nested leaf instances of a solved
/// assembly directly in camera-relative `FloatingOriginFrame` space (reusing shared `MeshBvh` BLASes).
#[cfg(test)]
pub fn pick_assembly_face_ray_floating(
    out: &AssemblyBuildOutput,
    fo: &crate::viewport::camera::FloatingOriginFrame,
    u: f32,
    v: f32,
) -> Option<AssemblyFacePick> {
    let (ray_o_rel, ray_d) = fo.screen_ray_rel_f64(u, v)?;
    let mut bvh = AssemblyBvh::new();
    let hidden = HashSet::new();
    bvh.sync(out, &hidden, 0);
    bvh.raycast_rel_f64(fo.origin_shift_mm, ray_o_rel, ray_d)
        .map(AssemblyFacePick::from)
}

#[cfg(test)]
pub fn pick_assembly_face_ray(
    out: &AssemblyBuildOutput,
    ray_origin: Vec3,
    ray_dir: Vec3,
) -> Option<AssemblyFacePick> {
    let mut bvh = AssemblyBvh::new();
    let hidden = HashSet::new();
    bvh.sync(out, &hidden, 0);
    bvh.raycast_rel_f64(
        [0.0; 3],
        [
            f64::from(ray_origin.x),
            f64::from(ray_origin.y),
            f64::from(ray_origin.z),
        ],
        [
            f64::from(ray_dir.x),
            f64::from(ray_dir.y),
            f64::from(ray_dir.z),
        ],
    )
    .map(AssemblyFacePick::from)
}

/// Hardware-accelerated wgpu 3D shaded multi-color assembly viewport with
/// full PBR lighting, depth buffering, orbit/pan/zoom, live frustum culling & LOD updates,
/// 3D face-picking, and explosion traces.
fn draw_assembly_3d_preview(
    ui: &mut egui::Ui,
    state: &mut AssemblyWorkspaceState,
) -> Option<AssemblyFacePick> {
    let w = (ui.available_width() - 4.0).max(320.0);
    let h = (ui.available_height() * 0.54).clamp(320.0, 560.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click_and_drag());
    if resp.dragged() {
        let d = resp.drag_delta();
        if ui.input(|i| i.modifiers.shift) {
            state.preview_camera.pan(d.x, d.y, rect.height());
        } else {
            state.preview_camera.orbit(d.x, d.y);
        }
    }
    let scroll = ui.input(|i| i.smooth_scroll_delta.y);
    if resp.hovered() && scroll.abs() > 0.1 {
        state.preview_camera.zoom(scroll);
    }

    let aspect = (rect.width() / rect.height().max(1.0)).clamp(0.2, 5.0);
    state.last_viewport_aspect = aspect;
    let fo = state.preview_camera.floating_origin_frame(aspect);
    let vp = fo.view_proj_rel;
    if (state.frustum_culling_enabled || state.lod_distance_mm > 0.0 || fo.active)
        && state.last_cull_view_proj != Some(vp.to_cols_array_2d())
    {
        state.rebuild_gpu_mesh();
    }

    let mut clicked_pick: Option<AssemblyFacePick> = None;
    if resp.clicked() {
        if let Some(pos) = resp.interact_pointer_pos() {
            let u = (pos.x - rect.left()) / rect.width().max(1.0);
            let v = (pos.y - rect.top()) / rect.height().max(1.0);
            clicked_pick = state.pick_assembly_face_at(u, v, aspect);
        }
    }

    let out = state.assembly_out.as_ref()?;

    // Clean Hainbuch CAD studio backdrop gradient behind the wgpu 3D assembly pass (theme-aware)
    let tk_asm = crate::ui::theme::active_theme_tokens();
    let mut bg = egui::Mesh::default();
    let top_col = Color32::from_rgb(
        tk_asm.viewport_bg_top[0],
        tk_asm.viewport_bg_top[1],
        tk_asm.viewport_bg_top[2],
    );
    let bot_col = Color32::from_rgb(
        tk_asm.viewport_bg_bottom[0],
        tk_asm.viewport_bg_bottom[1],
        tk_asm.viewport_bg_bottom[2],
    );
    bg.colored_vertex(rect.left_top(), top_col);
    bg.colored_vertex(rect.right_top(), top_col);
    bg.colored_vertex(rect.right_bottom(), bot_col);
    bg.colored_vertex(rect.left_bottom(), bot_col);
    bg.add_triangle(0, 1, 2);
    bg.add_triangle(0, 2, 3);
    ui.painter().add(egui::Shape::mesh(bg));

    let cb = CadViewportCallback {
        mesh: state.gpu_mesh.clone(),
        revision: state.gpu_revision,
        ghost_mesh: None,
        ghost_revision: 0,
        ghost_color: [0.0; 4],
        view_proj: vp,
        eye_pos: fo.eye_rel.to_array(),
        base_color: [0.65, 0.70, 0.76],
        pbr_metalness: 0.86,
        pbr_roughness: 0.28,
        vertex_colors: None,
        instanced_batches: Some(state.gpu_instanced_batches.clone()),
        instanced_revision: state.gpu_revision,
        cap_color: [0.82, 0.20, 0.22],
        display_mode: state.display_mode,
        show_mesh_wireframe: false,
        show_grid: state.show_grid,
        show_planes: false,
        plane_items: Vec::new(),
        plane_half_size: 100.0,
        hover_face: 0,
        hover_edge: 0,
        selected_faces: Vec::new(),
        selected_edges: Vec::new(),
        cap_faces: Vec::new(),
        body_selected: false,
        fem_vertex_stress: None,
        fem_max_stress_mpa: 0.0,
        fem_overlay_revision: 0,
        cam_overlay_lines: Vec::new(),
        cam_overlay_revision: 0,
        thread_overlay_lines: Vec::new(),
        thread_overlay_revision: 0,
    };
    ui.painter()
        .add(egui_wgpu::Callback::new_paint_callback(rect, cb));

    let painter = ui.painter_at(rect);
    painter.rect_stroke(
        rect,
        4.0_f32,
        Stroke::new(1.0_f32, tk_asm.border),
        egui::StrokeKind::Inside,
    );

    // Project 2D overlays through the active `FloatingOriginFrame` (`fo.project_world_f64`) so
    // explosion lines and 3D mate markers stay pixel-locked even beyond `100,000 mm` world coordinates.
    let project_world_f64 = |p: [f64; 3]| -> Option<Pos2> {
        let c = fo.project_world_f64(p);
        if c.w <= 1e-4 {
            return None;
        }
        let ndc = c.truncate() / c.w;
        Some(Pos2::new(
            rect.left() + (ndc.x * 0.5 + 0.5) * rect.width(),
            rect.top() + (0.5 - ndc.y * 0.5) * rect.height(),
        ))
    };

    // Light 2D overlay: dashed explosion trace lines only when exploded view is active
    if state.assembly.exploded_factor > 0.01 {
        for comp in out.components.iter().skip(1) {
            if let Some(orig) = state.assembly.components.iter().find(|c| c.id == comp.id) {
                if let (Some(p0), Some(p1)) = (
                    project_world_f64(orig.translation_mm),
                    project_world_f64(comp.translation_mm),
                ) {
                    painter.line_segment([p0, p1], Stroke::new(1.3_f32, tk_asm.accent_warning));
                }
            }
        }
    }

    if let Some(ref pick_a) = state.picked_face_a {
        if let Some(sp) = project_world_f64(pick_a.face_anchor_mm_f64) {
            painter.circle_filled(sp, 9.0, tk_asm.selection_fill);
            painter.circle_stroke(sp, 9.0, Stroke::new(1.5_f32, Color32::WHITE));
            painter.text(
                sp,
                egui::Align2::CENTER_CENTER,
                "A",
                FontId::proportional(11.0),
                Color32::WHITE,
            );
        }
    }

    let hint_text = if state.mate_pick_mode {
        "3D-MATE-PICKING AKTIV: Flaeche A + Flaeche B anklicken fuer automatische Verknuepfung | Ziehen = Orbit"
    } else {
        "wgpu 3D Baugruppen-Ansicht (PBR + GPU-Instancing): Klick = Auswaehlen | Ziehen = Orbit | Shift+Ziehen = Pan | Scroll = Zoom"
    };
    let hint_col = if state.mate_pick_mode {
        tk_asm.accent_primary
    } else {
        tk_asm.text_primary
    };
    let hint_galley = painter.layout(
        hint_text.to_string(),
        FontId::proportional(10.0),
        hint_col,
        (rect.width() - 16.0).max(160.0),
    );
    let hint_pos = Pos2::new(
        rect.left() + 8.0,
        (rect.bottom() - 6.0 - hint_galley.size().y).max(rect.top() + 4.0),
    );
    painter.galley(hint_pos, hint_galley, hint_col);
    clicked_pick
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn assembly_ray_pick_and_smart_mate_inference() {
        let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        let out = asm.solve_and_build(0.45);
        assert!(out.components.len() >= 2);
        let c0 = &out.components[0];
        let target = c0
            .mesh
            .faces
            .first()
            .map(|f| Vec3::from_array(f.centroid))
            .unwrap_or(Vec3::ZERO);
        let origin = target + Vec3::new(0.0, 0.0, 300.0);
        let dir = (target - origin).normalize();
        let hit = pick_assembly_face_ray(&out, origin, dir).expect("ray must hit assembly face");
        assert!(hit.face_id > 0);
        assert!(hit.radius_mm >= 0.0);
        let _ = hit.is_cylindrical;
    }

    #[test]
    fn assembly_ldr_picking_mate_flip_delete_by_id_and_cleanup_work() {
        let mut ws = AssemblyWorkspaceState::default();
        ws.load_assembly(AssemblyDocument::sample_hainbuch_chuck_assembly());
        ws.lightweight_ldr_mode = true;

        // 1. Lightweight LDR solve populates local_mesh; ray-picking still hits components cleanly!
        let ldr_out = ws.assembly.solve_and_build_lightweight(0.45, None);
        let c0 = &ldr_out.components[0];
        assert!(c0.local_mesh.is_some());
        let lm = c0.local_mesh.as_ref().unwrap();
        let local_target = lm
            .faces
            .first()
            .map(|f| Vec3::from_array(f.centroid))
            .unwrap_or(Vec3::ZERO);
        let model = Mat4::from_translation(Vec3::new(
            c0.translation_mm[0] as f32,
            c0.translation_mm[1] as f32,
            c0.translation_mm[2] as f32,
        )) * Mat4::from_rotation_z(c0.rotation_deg[2].to_radians() as f32)
            * Mat4::from_rotation_y(c0.rotation_deg[1].to_radians() as f32)
            * Mat4::from_rotation_x(c0.rotation_deg[0].to_radians() as f32);
        let world_target = model.transform_point3(local_target);
        let origin = world_target + Vec3::new(0.0, 0.0, 300.0);
        let dir = (world_target - origin).normalize();
        let ldr_hit =
            pick_assembly_face_ray(&ldr_out, origin, dir).expect("LDR ray pick via local_mesh");
        assert!(ldr_hit.face_id > 0);

        // Also verify ensure_component_world_meshes populates comp.mesh for wireframe & picking
        let mut populated_ldr = ldr_out;
        ensure_component_world_meshes(&mut populated_ldr);
        assert!(!populated_ldr.components[0].mesh.positions.is_empty());

        // 2. Flip mate alignment & delete mate by mate.id (not diagnostic row index)
        if let Some(coinc_id) = ws
            .assembly
            .mates
            .iter()
            .find(|m| {
                matches!(
                    m.kind,
                    MateKind::Coincident { .. } | MateKind::Parallel { .. }
                )
            })
            .map(|m| m.id)
        {
            assert!(ws.assembly.flip_mate_alignment(coinc_id));
            let before_cnt = ws.assembly.mates.len();
            ws.assembly.mates.retain(|m| m.id != coinc_id);
            assert_eq!(ws.assembly.mates.len(), before_cnt - 1);
            assert!(ws.assembly.mates.iter().all(|m| m.id != coinc_id));
        }

        // 3. load_assembly cleans up stale picked_face_a, motion_report, contact_result, nbody_contact_result
        ws.picked_face_a = Some(ldr_hit);
        ws.contact_result = Some(Err("stale".into()));
        ws.nbody_contact_result = Some(Err("stale".into()));
        ws.load_assembly(AssemblyDocument::empty("FrischeBaugruppe"));
        assert!(ws.picked_face_a.is_none());
        assert!(ws.assembly.in_context_links.is_empty());
        assert!(ws.motion_report.is_none());
        assert!(ws.contact_result.is_none());
        assert!(ws.nbody_contact_result.is_none());
    }

    #[test]
    fn floating_origin_overlay_projection_and_picking_work_at_100m_world_offset() {
        use hainbuch_core::assembly::{AssemblyDocument, ComponentId};
        use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        let mut part = PartDocument::empty("FarBlock");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sid = part.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        part.push_feature(
            "Boss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 40.0,
                symmetric: false,
                reverse: false,
            },
        );

        let far_origin = [100_000.0_f64, 0.0, 0.0];
        let mut asm = AssemblyDocument::empty("FarAssembly");
        let cid: ComponentId = asm.add_part_component(
            "FarBlock",
            "HB-FAR-01",
            part,
            far_origin,
            [0.0; 3],
            true,
            [0.7, 0.7, 0.75],
        );
        let out = asm.solve_and_build(0.35);

        let mut cam = crate::viewport::OrbitCamera::default();
        cam.set_target_f64([100_000.0, 20.0, 0.0]);
        cam.distance = 200.0;
        let fo = cam.floating_origin_frame(1.5);
        assert!(fo.active);

        // 1. 2D overlay projection via `fo.project_world_f64` centers target at NDC (0, 0)
        let clip = fo.project_world_f64([100_000.0, 20.0, 0.0]);
        assert!(clip.w > 0.0);
        let ndc = clip.truncate() / clip.w;
        assert!(
            ndc.x.abs() < 1e-4 && ndc.y.abs() < 1e-4,
            "Floating-origin target must project to screen center, got ndc={ndc:?}"
        );

        // 2. Camera-relative picking at viewport center (0.5, 0.5) hits the 100 m far block!
        let hit = pick_assembly_face_ray_floating(&out, &fo, 0.5, 0.5)
            .expect("floating-origin ray pick must hit block at X=100,000 mm");
        assert_eq!(hit.comp_id, cid);
        assert!(hit.face_id > 0);
        assert!(hit.world_point_mm_f64[0] > 99_900.0);
    }

    #[test]
    fn transform_local_mesh_to_world_and_assembly_pick_preserve_1um_f64_at_250m() {
        use hainbuch_kernel::BrepSolid;

        let base = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("base");
        let step = BrepSolid::make_box([5.0, 10.0, 0.001], [0.0, 0.0, 10.0]).expect("1um step");
        let solid = base.fuse(&step).expect("fuse");
        let local_mesh = solid.tessellate(0.05, 0.25);

        let shift = [250_000.0_f64, 250_000.0, -250_000.0];
        let world_mesh = transform_local_mesh_to_world(&local_mesh, shift, [0.0, 0.0, 0.0]);
        assert!(world_mesh.has_floating_origin_local());
        assert!(world_mesh.has_floating_origin_local_edges());

        let f_step = world_mesh
            .faces
            .iter()
            .find(|f| {
                f.is_planar
                    && f.normal[2] > 0.99
                    && (f.centroid_world_f64()[2] - (shift[2] + 10.001)).abs() < 1e-4
            })
            .expect("transformed step face with exact centroid_f64");
        let f_base = world_mesh
            .faces
            .iter()
            .find(|f| {
                f.is_planar
                    && f.normal[2] > 0.99
                    && (f.centroid_world_f64()[2] - (shift[2] + 10.000)).abs() < 1e-4
            })
            .expect("transformed base face with exact centroid_f64");
        assert!(f_step.has_exact_centroid_f64());
        assert!(f_base.has_exact_centroid_f64());
        assert!(
            ((f_step.centroid_world_f64()[2] - f_base.centroid_world_f64()[2]) - 0.001).abs()
                < 1e-6,
            "transform_local_mesh_to_world must preserve exact 1 um centroid_f64 delta at 250 m"
        );

        let e_step = world_mesh
            .edges
            .iter()
            .find(|e| {
                let m = e.midpoint_world_f64();
                (m[0] - shift[0]).abs() < 0.05 && (m[2] - (shift[2] + 10.001)).abs() < 1e-4
            })
            .expect("transformed step edge with exact midpoint_f64");
        let e_base = world_mesh
            .edges
            .iter()
            .find(|e| {
                let m = e.midpoint_world_f64();
                (m[0] - (shift[0] + 10.0)).abs() < 0.05 && (m[2] - (shift[2] + 10.000)).abs() < 1e-4
            })
            .expect("transformed base edge with exact midpoint_f64");
        assert!(e_step.has_exact_midpoint_f64());
        assert!(e_base.has_exact_midpoint_f64());
        assert!(
            ((e_step.midpoint_world_f64()[2] - e_base.midpoint_world_f64()[2]) - 0.001).abs()
                < 1e-6,
            "transform_local_mesh_to_world must preserve exact 1 um midpoint_f64 delta at 250 m"
        );
    }

    #[test]
    fn contact_history_readout_explicitly_distinguishes_monotonic_vs_incremental() {
        use hainbuch_core::fem_physics::{
            ContactAssumptionCaveat, ASM_CONTACT_INCREMENTAL_SPD_SMALL_SLIDING,
            ASM_CONTACT_REGULARIZED_MONOTONIC, CONTACT_HISTORY_MODEL_INCREMENTAL_RETURN_MAPPING,
            CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED,
        };

        let mono_badge =
            format_contact_history_badge(CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED, false);
        assert!(mono_badge.contains("monotonic_single_shot_regularized"));
        assert!(mono_badge.contains("path_history_supported=false"));
        assert!(mono_badge.contains("KEINE Entlastungs-"));
        assert!(mono_badge.contains("SPD-Tangente"));

        let mono_summary = format_contact_caveat_summary(
            &[ContactAssumptionCaveat {
                id: ASM_CONTACT_REGULARIZED_MONOTONIC.into(),
                summary: "monotonic".into(),
            }],
            1.2e-6,
            3,
            false,
        );
        assert!(mono_summary.contains(ASM_CONTACT_REGULARIZED_MONOTONIC));
        assert!(mono_summary.contains("offen=3"));
        assert!(mono_summary.contains("run_incremental_nbody_contact_on_snapshot"));
        assert!(mono_summary.contains("nicht physisch pruefstandsvalidiert"));

        let inc_badge =
            format_contact_history_badge(CONTACT_HISTORY_MODEL_INCREMENTAL_RETURN_MAPPING, true);
        assert!(inc_badge.contains("incremental_coulomb_return_mapping"));
        assert!(inc_badge.contains("path_history_supported=true"));
        assert!(inc_badge.contains("SPD-Tangente"));

        let inc_summary = format_contact_caveat_summary(
            &[ContactAssumptionCaveat {
                id: ASM_CONTACT_INCREMENTAL_SPD_SMALL_SLIDING.into(),
                summary: "incremental".into(),
            }],
            2.5e-7,
            0,
            true,
        );
        assert!(inc_summary.contains(ASM_CONTACT_INCREMENTAL_SPD_SMALL_SLIDING));
        assert!(inc_summary.contains("u_ref vs. echter Reibschlupf u_p_fric"));
    }

    #[test]
    fn probe_4_workspace_48_occt_nested_subasm_72_mutations_undo_redo_bvh_and_rss() {
        use hainbuch_core::cache::cache_stats;
        use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
        use hainbuch_sketch::Sketch2D;
        use std::time::Instant;

        let t0 = Instant::now();
        let rss_mib =
            || -> f64 { cache_stats().process_rss_bytes.unwrap_or(0) as f64 / (1024.0 * 1024.0) };

        let make_box = |name: &str, w: f64, h: f64, d: f64, mat: MaterialKind| -> PartDocument {
            let mut p = PartDocument::empty(name);
            p.material = mat;
            let mut sk = Sketch2D::new();
            sk.add_rectangle(0.0, 0.0, w, h, false);
            let s = p.push_feature(
                "Sk",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk,
                },
            );
            p.push_feature(
                "Boss",
                FeatureKind::ExtrudeBoss {
                    sketch_id: s,
                    depth_mm: d,
                    symmetric: false,
                    reverse: false,
                },
            );
            p
        };

        let make_collar =
            |name: &str, r_out: f64, r_in: f64, d: f64, mat: MaterialKind| -> PartDocument {
                let mut p = PartDocument::empty(name);
                p.material = mat;
                let mut sk1 = Sketch2D::new();
                sk1.add_circle(0.0, 0.0, r_out, false);
                let s1 = p.push_feature(
                    "SkOut",
                    FeatureKind::Sketch {
                        plane: PlaneRef::new(BasePlane::Top, 0.0),
                        plane_feature_id: None,
                        sketch: sk1,
                    },
                );
                p.push_feature(
                    "BossOut",
                    FeatureKind::ExtrudeBoss {
                        sketch_id: s1,
                        depth_mm: d,
                        symmetric: false,
                        reverse: false,
                    },
                );
                let mut sk2 = Sketch2D::new();
                sk2.add_circle(0.0, 0.0, r_in, false);
                let s2 = p.push_feature(
                    "SkIn",
                    FeatureKind::Sketch {
                        plane: PlaneRef::new(BasePlane::Top, 0.0),
                        plane_feature_id: None,
                        sketch: sk2,
                    },
                );
                p.push_feature(
                    "CutIn",
                    FeatureKind::ExtrudeCut {
                        sketch_id: s2,
                        depth_mm: d,
                        through_all: true,
                        symmetric: false,
                        reverse: false,
                    },
                );
                p
            };

        // 4 unique real OCCT parts x 12 instances = 48 real OCCT shared-geometry instances
        // organized across 2 nested SubAssemblies (6 parts each) + 36 top-level components.
        let parts = [
            make_box(
                "PartA_Block",
                18.0,
                18.0,
                18.0,
                MaterialKind::AlloySteel42CrMo4,
            ),
            make_collar("PartB_Collar", 10.0, 4.0, 16.0, MaterialKind::Stainless304),
            make_box("PartC_Jaw", 16.0, 20.0, 14.0, MaterialKind::Aluminum6061),
            make_collar(
                "PartD_Bushing",
                9.0,
                4.5,
                18.0,
                MaterialKind::TitaniumTi6Al4V,
            ),
        ];

        let mut sub_a = AssemblyDocument::empty("NestedSub_A");
        for k in 0..6usize {
            sub_a.add_part_component(
                format!("SubA_Part_{k}"),
                format!("PA-{:02}", k % 4),
                parts[k % 4].clone(),
                [(k as f64) * 90.0, 0.0, 0.0],
                [0.0; 3],
                k == 0,
                [0.45, 0.62, 0.78],
            );
        }

        let mut sub_b = AssemblyDocument::empty("NestedSub_B");
        for k in 0..6usize {
            sub_b.add_part_component(
                format!("SubB_Part_{k}"),
                format!("PB-{:02}", (k + 2) % 4),
                parts[(k + 2) % 4].clone(),
                [(k as f64) * 90.0, 0.0, 0.0],
                [0.0; 3],
                k == 0,
                [0.75, 0.52, 0.44],
            );
        }

        let mut asm = AssemblyDocument::empty("Probe4_Workspace48");
        let mut top_ids: Vec<u32> = Vec::with_capacity(36);
        for i in 0..36usize {
            let col = (i % 6) as f64;
            let row = (i / 6) as f64;
            let cid = asm.add_part_component(
                format!("TopPart_{i:02}"),
                format!("TP-{:02}", i % 4),
                parts[i % 4].clone(),
                [col * 90.0, 0.0, row * 90.0],
                [0.0; 3],
                i == 0,
                [0.55, 0.65, 0.72],
            );
            top_ids.push(cid);
        }
        let sub_a_id = asm.add_subassembly_component(
            "SubContainer_A",
            "SUB-A",
            sub_a,
            [0.0, 200.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.45, 0.62, 0.78],
        );
        let sub_b_id = asm.add_subassembly_component(
            "SubContainer_B",
            "SUB-B",
            sub_b,
            [0.0, -200.0, 0.0],
            [0.0, 30.0, 0.0],
            true,
            [0.75, 0.52, 0.44],
        );

        let mut ws = AssemblyWorkspaceState {
            solve_deflection_mm: 0.55,
            ..Default::default()
        };
        ws.load_assembly(asm);
        let bvh_stats0 = ws.resolve_and_sync().expect("initial resolve_and_sync");
        assert_eq!(bvh_stats0.tlas_leaf_count, 48);

        let sub_child_count = |ws: &AssemblyWorkspaceState, sub_id: u32| -> usize {
            ws.assembly
                .components
                .iter()
                .find(|c| c.id == sub_id)
                .and_then(|c| match &c.source {
                    ComponentSource::SubAssembly(s) => Some(s.components.len()),
                    _ => None,
                })
                .unwrap_or(0)
        };

        type Ray3 = ([f64; 3], [f64; 3]);
        type RayHitSig = Option<(u32, u64, u32, [f64; 3])>;

        // Helper: generate deterministic rays aimed at active visible leaf centers (plus an extra
        // ray targeting a specific world point such as a pre-reparent old position) and verify
        // `< 1 µm` parity between `ws.assembly_bvh()` and a freshly synced `AssemblyBvh`.
        let check_bvh_parity = |ws: &mut AssemblyWorkspaceState,
                                extra_rays: &[Ray3],
                                label: &str|
         -> (Vec<Ray3>, Vec<RayHitSig>, f64) {
            ws.sync_assembly_bvh().expect("sync ws bvh");
            let out = ws.assembly_out_arc().expect("solved output active");
            let mut rays: Vec<([f64; 3], [f64; 3])> = extra_rays.to_vec();
            // Sample rays on first, middle, and last visible leaves (covering both top-level and subassemblies!)
            let mut visible_leaf_centers: Vec<[f64; 3]> = Vec::new();
            for comp in &out.components {
                if ws.is_component_hidden(comp.id) {
                    continue;
                }
                for leaf in &comp.leaf_instances {
                    visible_leaf_centers.push([
                        0.5 * (leaf.world_bbox_min_f64[0] + leaf.world_bbox_max_f64[0]),
                        0.5 * (leaf.world_bbox_min_f64[1] + leaf.world_bbox_max_f64[1]),
                        0.5 * (leaf.world_bbox_min_f64[2] + leaf.world_bbox_max_f64[2]),
                    ]);
                }
            }
            for &idx in &[
                0usize,
                visible_leaf_centers.len() / 2,
                visible_leaf_centers.len().saturating_sub(1),
            ] {
                if let Some(&c) = visible_leaf_centers.get(idx) {
                    // Cast ray from +Y/+Z oblique angle directly through leaf AABB center
                    let orig = [c[0], c[1] + 80.0, c[2] + 40.0];
                    let dir_raw = [c[0] - orig[0], c[1] - orig[1], c[2] - orig[2]];
                    let len = (dir_raw[0] * dir_raw[0]
                        + dir_raw[1] * dir_raw[1]
                        + dir_raw[2] * dir_raw[2])
                        .sqrt();
                    rays.push((orig, [dir_raw[0] / len, dir_raw[1] / len, dir_raw[2] / len]));
                }
            }

            let mut fresh = AssemblyBvh::new();
            fresh.sync(out.as_ref(), ws.hidden_components(), ws.revision);
            let mut hits = Vec::with_capacity(rays.len());
            let mut max_err_mm = 0.0_f64;
            for (ri, &(orig, dir)) in rays.iter().enumerate() {
                let h_ws = ws.assembly_bvh().raycast_rel_f64([0.0; 3], orig, dir);
                let h_fr = fresh.raycast_rel_f64([0.0; 3], orig, dir);
                match (&h_ws, &h_fr) {
                    (None, None) => hits.push(None),
                    (Some(a), Some(b)) => {
                        assert_eq!(
                                (a.comp_id, a.leaf_id, a.face_id, &a.leaf_path),
                                (b.comp_id, b.leaf_id, b.face_id, &b.leaf_path),
                                "[{label}] ray #{ri} BVH stale hit mismatch: ws=({},{},{},{:?}) vs fresh=({},{},{},{:?})",
                                a.comp_id, a.leaf_id, a.face_id, a.leaf_path,
                                b.comp_id, b.leaf_id, b.face_id, b.leaf_path,
                            );
                        let d = ((a.hit_point_mm_f64[0] - b.hit_point_mm_f64[0]).powi(2)
                            + (a.hit_point_mm_f64[1] - b.hit_point_mm_f64[1]).powi(2)
                            + (a.hit_point_mm_f64[2] - b.hit_point_mm_f64[2]).powi(2))
                        .sqrt();
                        assert!(
                            d < 1e-3,
                            "[{label}] ray #{ri} hit point drift {d:.3e} mm >= 1 um"
                        );
                        max_err_mm = max_err_mm.max(d);
                        hits.push(Some((a.comp_id, a.leaf_id, a.face_id, a.hit_point_mm_f64)));
                    }
                    _ => panic!(
                        "[{label}] ray #{ri} BVH hit/miss desync: ws={:?} vs fresh={:?}",
                        h_ws.as_ref().map(|h| (h.comp_id, h.leaf_id)),
                        h_fr.as_ref().map(|h| (h.comp_id, h.leaf_id)),
                    ),
                }
            }
            (rays, hits, max_err_mm)
        };

        #[derive(Clone)]
        struct StepRecord {
            was_visibility_only: bool,
            hidden: HashSet<u32>,
            exploded_factor: f64,
            top_count: usize,
            sub_a_children: usize,
            sub_b_children: usize,
            rays: Vec<Ray3>,
            hits: Vec<RayHitSig>,
        }

        let mut records: Vec<StepRecord> = Vec::with_capacity(73);
        let (rays0, hits0, err0) = check_bvh_parity(&mut ws, &[], "Probe4_init");
        let mut max_pick_err_mm = err0;
        records.push(StepRecord {
            was_visibility_only: false,
            hidden: ws.hidden_components().clone(),
            exploded_factor: ws.assembly.exploded_factor,
            top_count: ws.assembly.components.len(),
            sub_a_children: sub_child_count(&ws, sub_a_id),
            sub_b_children: sub_child_count(&ws, sub_b_id),
            rays: rays0,
            hits: hits0,
        });

        // Dedicated pools so every one of the 72 mutations is guaranteed non-no-op and deterministic:
        // top_ids[1..=12] -> pose edits
        // top_ids[13..=18] -> visibility toggles
        // top_ids[19..=24] -> suppression toggles
        // top_ids[25..=35] -> reparent into SubA / SubB (plus reparented-out IDs back to root)
        let mut reparent_pool_top: Vec<u32> = top_ids[25..=35].to_vec();
        let mut reparent_into_count = 0usize;
        let mut reparent_out_count = 0usize;
        let mut visibility_skip_forward = 0usize;

        let rss_before_72 = rss_mib();
        let t_mut = Instant::now();

        for step in 1..=72usize {
            let prev_solved_gen = ws.solved_generation();
            let mut extra_rays: Vec<([f64; 3], [f64; 3])> = Vec::new();
            let was_visibility_only = match step % 6 {
                1 => {
                    // Pure visibility toggle -> MUST NOT bump solved_generation!
                    let cid = top_ids[13 + ((step / 6) % 6)];
                    let now_vis = ws.is_component_hidden(cid);
                    // Cast ray directly at toggled component center to verify visibility toggle in BVH
                    if let Some(c) = ws
                        .assembly_out()
                        .and_then(|o| o.components.iter().find(|c| c.id == cid))
                    {
                        if let Some(leaf) = c.leaf_instances.first() {
                            let ctr = [
                                0.5 * (leaf.world_bbox_min_f64[0] + leaf.world_bbox_max_f64[0]),
                                0.5 * (leaf.world_bbox_min_f64[1] + leaf.world_bbox_max_f64[1]),
                                0.5 * (leaf.world_bbox_min_f64[2] + leaf.world_bbox_max_f64[2]),
                            ];
                            extra_rays.push(([ctr[0], ctr[1] + 60.0, ctr[2]], [0.0, -1.0, 0.0]));
                        }
                    }
                    ws.set_component_visibility(cid, now_vis);
                    assert_eq!(
                        ws.solved_generation(),
                        prev_solved_gen,
                        "[step {step}] pure visibility toggle MUST NOT trigger redundant solve!"
                    );
                    visibility_skip_forward += 1;
                    true
                }
                2 => {
                    // Pose edit -> MUST bump solved_generation and update BVH
                    let idx = (step / 6) % 12;
                    let cid = top_ids[1 + idx];
                    let old_t = ws
                        .assembly
                        .components
                        .iter()
                        .find(|c| c.id == cid)
                        .expect("pose target exists")
                        .translation_mm;
                    extra_rays.push(([old_t[0], old_t[1] + 60.0, old_t[2]], [0.0, -1.0, 0.0]));
                    let new_t = [old_t[0] + 14.0, old_t[1] + 5.0, old_t[2] - 7.0];
                    let new_r = [0.0, ((step as f64) * 7.5) % 90.0, 0.0];
                    assert!(ws.set_component_pose(cid, new_t, new_r));
                    assert!(ws.solved_generation() > prev_solved_gen);
                    extra_rays.push(([new_t[0], new_t[1] + 60.0, new_t[2]], [0.0, -1.0, 0.0]));
                    false
                }
                3 => {
                    // Component suppression toggle -> MUST bump solved_generation
                    let cid = top_ids[19 + ((step / 6) % 6)];
                    let cur_sup = ws
                        .assembly
                        .components
                        .iter()
                        .find(|c| c.id == cid)
                        .expect("supp target exists")
                        .suppressed;
                    assert!(ws.set_component_suppressed(cid, !cur_sup));
                    assert!(ws.solved_generation() > prev_solved_gen);
                    false
                }
                4 => {
                    // Exploded factor edit -> MUST bump solved_generation
                    let f = ((step / 6) as f64 + 1.0) * 0.08;
                    ws.set_exploded_factor(f);
                    assert!(ws.solved_generation() > prev_solved_gen);
                    false
                }
                5 => {
                    // Reparent top-level component INTO SubA or SubB -> MUST bump solved_generation & compose M_sub * M_child
                    let target_sub = if reparent_into_count.is_multiple_of(2) {
                        sub_a_id
                    } else {
                        sub_b_id
                    };
                    let cid = reparent_pool_top.remove(0);
                    let old_t = ws
                        .assembly
                        .components
                        .iter()
                        .find(|c| c.id == cid)
                        .expect("reparent_in source exists")
                        .translation_mm;
                    // Ray at OLD top-level position (must NOT hit stale BVH leaf after reparent!)
                    extra_rays.push(([old_t[0], old_t[1] + 60.0, old_t[2]], [0.0, -1.0, 0.0]));
                    let new_child_id = ws
                        .reparent_component_into_subassembly(cid, target_sub)
                        .expect("reparent_component_into_subassembly must succeed");
                    assert!(new_child_id > 0);
                    assert!(ws.solved_generation() > prev_solved_gen);
                    reparent_into_count += 1;
                    false
                }
                0 => {
                    // Reparent child component OUT of SubA or SubB back to root -> MUST bump solved_generation & update BVH
                    let src_sub = if reparent_out_count.is_multiple_of(2) {
                        sub_a_id
                    } else {
                        sub_b_id
                    };
                    let child_id = ws
                        .assembly
                        .components
                        .iter()
                        .find(|c| c.id == src_sub)
                        .and_then(|c| match &c.source {
                            ComponentSource::SubAssembly(s) => s.components.last().map(|ch| ch.id),
                            _ => None,
                        })
                        .expect("subassembly has child to reparent out");
                    let new_top_id = ws
                        .reparent_component_out_of_subassembly(src_sub, child_id)
                        .expect("reparent_component_out_of_subassembly must succeed");
                    assert!(ws.solved_generation() > prev_solved_gen);
                    reparent_pool_top.push(new_top_id);
                    reparent_out_count += 1;
                    false
                }
                _ => unreachable!(),
            };

            let (rays, hits, err_mm) =
                check_bvh_parity(&mut ws, &extra_rays, &format!("Probe4_fwd_step{step}"));
            max_pick_err_mm = max_pick_err_mm.max(err_mm);
            records.push(StepRecord {
                was_visibility_only,
                hidden: ws.hidden_components().clone(),
                exploded_factor: ws.assembly.exploded_factor,
                top_count: ws.assembly.components.len(),
                sub_a_children: sub_child_count(&ws, sub_a_id),
                sub_b_children: sub_child_count(&ws, sub_b_id),
                rays,
                hits,
            });
        }
        let dt_mut_s = t_mut.elapsed().as_secs_f64();
        let rss_after_72 = rss_mib();
        let rss_delta_72 = rss_after_72 - rss_before_72;

        // Verify MAX_UNDO = 64 ring eviction (72 pushed -> oldest 8 evicted!)
        assert_eq!(
            ws.undo_stack.len(),
            64,
            "72 mutations must evict oldest 8 snapshots leaving undo_stack.len() == 64"
        );
        assert!(ws.redo_stack.is_empty());
        assert_eq!(visibility_skip_forward, 12);
        assert_eq!(reparent_into_count, 12);
        assert_eq!(reparent_out_count, 12);

        // Undo 64 times (step 72 -> 8) verifying visibility solve-skip, reparent restore, and < 1 um BVH parity
        let t_undo = Instant::now();
        let mut vis_skip_undo = 0usize;
        for step in (9..=72usize).rev() {
            let prev_solved_gen = ws.solved_generation();
            assert!(ws.undo(), "undo step {step} -> {} must succeed", step - 1);
            if records[step].was_visibility_only {
                assert_eq!(
                    ws.solved_generation(),
                    prev_solved_gen,
                    "[Undo {step}->{}] pure visibility undo MUST leave solved_generation unchanged!",
                    step - 1
                );
                vis_skip_undo += 1;
            } else {
                assert!(
                    ws.solved_generation() > prev_solved_gen,
                    "[Undo {step}->{}] document edit undo MUST bump solved_generation!",
                    step - 1
                );
            }
            let target = &records[step - 1];
            assert_eq!(ws.hidden_components(), &target.hidden);
            assert!((ws.assembly.exploded_factor - target.exploded_factor).abs() < 1e-12);
            assert_eq!(ws.assembly.components.len(), target.top_count);
            assert_eq!(sub_child_count(&ws, sub_a_id), target.sub_a_children);
            assert_eq!(sub_child_count(&ws, sub_b_id), target.sub_b_children);

            let (_, undo_hits, err_mm) = check_bvh_parity(
                &mut ws,
                &target.rays,
                &format!("Probe4_undo_to_{}", step - 1),
            );
            max_pick_err_mm = max_pick_err_mm.max(err_mm);
            for (ri, (exp, got)) in target.hits.iter().zip(undo_hits.iter()).enumerate() {
                match (exp, got) {
                    (None, None) => {}
                    (Some((ec, el, ef, ep)), Some((gc, gl, gf, gp))) => {
                        assert_eq!(
                            (ec, el, ef),
                            (gc, gl, gf),
                            "[Undo to {}] ray #{ri} expected hit ({ec},{el},{ef}) got ({gc},{gl},{gf})",
                            step - 1
                        );
                        let d = ((ep[0] - gp[0]).powi(2)
                            + (ep[1] - gp[1]).powi(2)
                            + (ep[2] - gp[2]).powi(2))
                        .sqrt();
                        assert!(
                            d < 1e-3,
                            "[Undo to {}] ray #{ri} hit drift {d:.3e} mm",
                            step - 1
                        );
                        max_pick_err_mm = max_pick_err_mm.max(d);
                    }
                    _ => panic!(
                        "[Undo to {}] ray #{ri} visibility/leaf mismatch: exp={exp:?} got={got:?}",
                        step - 1
                    ),
                }
            }
        }
        assert!(
            !ws.can_undo(),
            "after 64 undos, oldest 8 evicted -> can_undo() must be false"
        );
        assert_eq!(ws.undo_stack.len(), 0);
        assert_eq!(ws.redo_stack.len(), 64);
        let dt_undo_s = t_undo.elapsed().as_secs_f64();

        // Redo 64 times (step 8 -> 72) verifying visibility solve-skip, reparent redo, and < 1 um BVH parity
        let t_redo = Instant::now();
        let mut vis_skip_redo = 0usize;
        for (step, target) in records.iter().enumerate().take(73).skip(9) {
            let prev_solved_gen = ws.solved_generation();
            assert!(ws.redo(), "redo step {} -> {step} must succeed", step - 1);
            if target.was_visibility_only {
                assert_eq!(
                    ws.solved_generation(),
                    prev_solved_gen,
                    "[Redo {}->{step}] pure visibility redo MUST leave solved_generation unchanged!",
                    step - 1
                );
                vis_skip_redo += 1;
            } else {
                assert!(
                    ws.solved_generation() > prev_solved_gen,
                    "[Redo {}->{step}] document edit redo MUST bump solved_generation!",
                    step - 1
                );
            }
            assert_eq!(ws.hidden_components(), &target.hidden);
            assert!((ws.assembly.exploded_factor - target.exploded_factor).abs() < 1e-12);
            assert_eq!(ws.assembly.components.len(), target.top_count);
            assert_eq!(sub_child_count(&ws, sub_a_id), target.sub_a_children);
            assert_eq!(sub_child_count(&ws, sub_b_id), target.sub_b_children);

            let (_, redo_hits, err_mm) =
                check_bvh_parity(&mut ws, &target.rays, &format!("Probe4_redo_to_{step}"));
            max_pick_err_mm = max_pick_err_mm.max(err_mm);
            for (ri, (exp, got)) in target.hits.iter().zip(redo_hits.iter()).enumerate() {
                match (exp, got) {
                    (None, None) => {}
                    (Some((ec, el, ef, ep)), Some((gc, gl, gf, gp))) => {
                        assert_eq!((ec, el, ef), (gc, gl, gf));
                        let d = ((ep[0] - gp[0]).powi(2)
                            + (ep[1] - gp[1]).powi(2)
                            + (ep[2] - gp[2]).powi(2))
                        .sqrt();
                        assert!(d < 1e-3, "[Redo to {step}] ray #{ri} hit drift {d:.3e} mm");
                        max_pick_err_mm = max_pick_err_mm.max(d);
                    }
                    _ => panic!(
                        "[Redo to {step}] ray #{ri} visibility/leaf mismatch: exp={exp:?} got={got:?}"
                    ),
                }
            }
        }
        assert!(!ws.can_redo());
        assert_eq!(ws.undo_stack.len(), 64);
        assert_eq!(ws.redo_stack.len(), 0);
        assert_eq!(vis_skip_undo, vis_skip_redo);
        assert!(
            vis_skip_undo >= 10,
            "expected >= 10 pure visibility undos skipped"
        );

        let dt_redo_s = t_redo.elapsed().as_secs_f64();
        let dt_total_s = t0.elapsed().as_secs_f64();
        let rss_end = rss_mib();
        let single_threaded = std::env::args().any(|a| a == "--test-threads=1")
            || std::env::var("RUST_TEST_THREADS").as_deref() == Ok("1");
        assert!(
            ws.part_intern_pool.live_count() <= 4,
            "4 unique OCCT parts must intern to <= 4 live PartDocuments across 64 snapshots, got {}",
            ws.part_intern_pool.live_count()
        );
        eprintln!(
            "[PROBE 4 Workspace N=48+2Sub] PASS | 72_mut({dt_mut_s:.2}s) + 64_undo({dt_undo_s:.2}s) + 64_redo({dt_redo_s:.2}s) total={dt_total_s:.2}s | evicted=8 undo_cap=64 interned={} | vis_solve_skips=(fwd={visibility_skip_forward}, undo={vis_skip_undo}, redo={vis_skip_redo}) | max_bvh_pick_err={max_pick_err_mm:.2e}mm | rss_72_delta={rss_delta_72:+.1}MiB rss_end={rss_end:.1}MiB",
            ws.part_intern_pool.live_count()
        );
        if single_threaded {
            assert!(
                rss_delta_72 < 128.0,
                "OS RSS delta across 72 snapshot pushes ({rss_delta_72:.1} MiB) exceeded 128 MiB budget"
            );
        }
    }

    #[test]
    fn probe_4b_workspace_n256_snapshot_rss_telemetry() {
        use hainbuch_core::cache::cache_stats;
        use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
        use hainbuch_sketch::Sketch2D;
        use std::time::Instant;

        let rss_mib =
            || -> f64 { cache_stats().process_rss_bytes.unwrap_or(0) as f64 / (1024.0 * 1024.0) };
        let make_box = |name: &str, mat: MaterialKind| -> PartDocument {
            let mut p = PartDocument::empty(name);
            p.material = mat;
            let mut sk = Sketch2D::new();
            sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
            let s = p.push_feature(
                "Sk",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk,
                },
            );
            p.push_feature(
                "Boss",
                FeatureKind::ExtrudeBoss {
                    sketch_id: s,
                    depth_mm: 15.0,
                    symmetric: false,
                    reverse: false,
                },
            );
            p
        };

        let unique_parts = [
            PartDocument::sample_hainbuch_flange(),
            PartDocument::sample_hainbuch_flange(),
            make_box("Spannbacke", MaterialKind::AlloySteel42CrMo4),
            make_box("Distanzring", MaterialKind::Aluminum6061),
        ];

        let mut asm = AssemblyDocument::empty("Probe4B_N256_RSS");
        let mut ids = Vec::with_capacity(256);
        for i in 0..256usize {
            ids.push(asm.add_part_component(
                format!("Comp_{i:03}"),
                format!("P-{:02}", i % 4),
                unique_parts[i % 4].clone(),
                [(i % 16) as f64 * 120.0, (i / 16) as f64 * 120.0, 0.0],
                [0.0; 3],
                i == 0,
                [0.6, 0.65, 0.7],
            ));
        }

        // Case A: 64 pure visibility toggles on N=256 (assembly_out = None to isolate snapshot memory!)
        let mut ws_vis = AssemblyWorkspaceState::default();
        ws_vis.load_assembly(asm.clone());
        let rss_vis_0 = rss_mib();
        let t_vis = Instant::now();
        for step in 0..64usize {
            let cid = ids[1 + (step % 255)];
            let target_vis = ws_vis.is_component_hidden(cid);
            ws_vis.set_component_visibility(cid, target_vis);
        }
        let dt_vis_ms = t_vis.elapsed().as_secs_f64() * 1000.0;
        let rss_vis_1 = rss_mib();
        let vis_delta_mib = rss_vis_1 - rss_vis_0;
        assert_eq!(ws_vis.undo_stack.len(), 64);
        assert!(
            ws_vis.part_intern_pool.live_count() <= 3,
            "expected <= 3 deduplicated PartDocuments in vis_only pool, got {}",
            ws_vis.part_intern_pool.live_count()
        );
        // Verify all 64 visibility snapshots share the exact same Arc<CompactAssemblySnapshot>
        assert!(
            ws_vis
                .undo_stack
                .windows(2)
                .all(|w| Arc::ptr_eq(&w[0].assembly, &w[1].assembly)),
            "pure visibility snapshots MUST share a single Arc<CompactAssemblySnapshot>"
        );

        // Case B: 64 pose mutations on N=256 (assembly_out = None to isolate snapshot memory!)
        let initial_hash = hainbuch_core::evidence::ContentHash::from_json(&asm);
        let mut ws_pose = AssemblyWorkspaceState::default();
        ws_pose.load_assembly(asm);
        let rss_pose_0 = rss_mib();
        let t_pose = Instant::now();
        for step in 0..64usize {
            let cid = ids[1 + (step % 255)];
            assert!(ws_pose.set_component_pose(cid, [(step as f64) * 5.0, 10.0, 20.0], [0.0; 3]));
        }
        let dt_pose_ms = t_pose.elapsed().as_secs_f64() * 1000.0;
        let rss_pose_1 = rss_mib();
        let pose_delta_mib = rss_pose_1 - rss_pose_0;
        let tip_hash = hainbuch_core::evidence::ContentHash::from_json(&ws_pose.assembly);
        assert_eq!(ws_pose.undo_stack.len(), 64);
        assert!(
            ws_pose.part_intern_pool.live_count() <= 3,
            "expected <= 3 deduplicated PartDocuments in pose pool, got {}",
            ws_pose.part_intern_pool.live_count()
        );
        // Full 64-step Undo -> initial_hash and 64-step Redo -> tip_hash prove lossless round-trip!
        for _ in 0..64 {
            assert!(ws_pose.undo());
        }
        assert_eq!(
            hainbuch_core::evidence::ContentHash::from_json(&ws_pose.assembly),
            initial_hash,
            "64-step compact snapshot Undo must restore bit-identical ContentHash"
        );
        for _ in 0..64 {
            assert!(ws_pose.redo());
        }
        assert_eq!(
            hainbuch_core::evidence::ContentHash::from_json(&ws_pose.assembly),
            tip_hash,
            "64-step compact snapshot Redo must restore bit-identical ContentHash"
        );

        let single_threaded = std::env::args().any(|a| a == "--test-threads=1")
            || std::env::var("RUST_TEST_THREADS").as_deref() == Ok("1");
        eprintln!(
            "[PROBE 4B Workspace N=256 x 64 Snapshots] vis_only: delta={vis_delta_mib:+.1}MiB ({dt_vis_ms:.1}ms, interned={}, rss={rss_vis_1:.1}MiB) | pose_edits: delta={pose_delta_mib:+.1}MiB ({dt_pose_ms:.1}ms, interned={}, rss={rss_pose_1:.1}MiB)",
            ws_vis.part_intern_pool.live_count(),
            ws_pose.part_intern_pool.live_count(),
        );
        if single_threaded {
            assert!(
                vis_delta_mib < 8.0,
                "pure visibility 64-snapshot RSS delta ({vis_delta_mib:.1} MiB) must stay < 8 MiB"
            );
            assert!(
                pose_delta_mib < 24.0,
                "compact pose-edit 64-snapshot RSS delta ({pose_delta_mib:.1} MiB) must stay < 24 MiB"
            );
        }
        drop(ws_vis);
        drop(ws_pose);
    }

    fn collect_painted_texts(out: &egui::FullOutput) -> Vec<(String, Option<Color32>, egui::Rect)> {
        fn walk(shape: &egui::epaint::Shape, acc: &mut Vec<(String, Option<Color32>, egui::Rect)>) {
            match shape {
                egui::epaint::Shape::Text(ts) => {
                    let rect = ts.galley.rect.translate(ts.pos.to_vec2());
                    let color = ts
                        .override_text_color
                        .or_else(|| ts.galley.job.sections.first().map(|s| s.format.color));
                    acc.push((ts.galley.text().to_string(), color, rect));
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

    fn test_raw_input() -> egui::RawInput {
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                Pos2::ZERO,
                Vec2::new(1400.0, 2600.0),
            )),
            ..Default::default()
        }
    }

    fn click_raw_input(pos: Pos2) -> egui::RawInput {
        let mut raw = test_raw_input();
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

    fn run_assembly_frame(
        ctx: &egui::Context,
        raw: egui::RawInput,
        state: &mut AssemblyWorkspaceState,
        active_part: &PartDocument,
        status_toast: &mut String,
    ) -> (egui::FullOutput, AssemblyUiAction) {
        let mut action = AssemblyUiAction::None;
        let out = ctx.run(raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    action = ui_assembly(state, ui, active_part, status_toast);
                });
            });
        });
        (out, action)
    }

    fn make_box_part(name: &str, w: f64, h: f64, d: f64) -> PartDocument {
        use hainbuch_core::{BasePlane, FeatureKind, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        let mut p = PartDocument::empty(name);
        let mut sk = Sketch2D::new();
        sk.add_rectangle(-0.5 * w, -0.5 * h, w, h, false);
        let sid = p.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        p.push_feature(
            "Boss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: d,
                symmetric: false,
                reverse: false,
            },
        );
        p
    }

    fn make_synthetic_motion_workspace(
        with_obstacle: bool,
    ) -> (
        AssemblyWorkspaceState,
        PartDocument,
        ComponentId,
        ComponentId,
    ) {
        let box_part = make_box_part("Block", 10.0, 10.0, 10.0);
        let mut asm = AssemblyDocument::empty("MotionUiTestAsm");
        let fixed_id = asm.add_part_component(
            "Basis",
            "HB-BASE",
            box_part.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.45, 0.50, 0.58],
        );
        let mover_id = asm.add_part_component(
            "Backe",
            "HB-JAW-1",
            box_part.clone(),
            [30.0, 0.0, 0.0],
            [0.0; 3],
            false,
            [0.25, 0.55, 0.80],
        );
        if with_obstacle {
            let pin = make_box_part("Pin", 2.0, 10.0, 10.0);
            asm.add_part_component(
                "Anschlag",
                "HB-PIN",
                pin,
                [55.0, 0.0, 0.0],
                [0.0; 3],
                true,
                [0.80, 0.25, 0.25],
            );
        }

        let mut ws = AssemblyWorkspaceState::default();
        ws.load_assembly(asm);
        ws.motion_target_comp_id = Some(mover_id);
        ws.motion_kind = MotionKind::TranslateMm;
        ws.motion_axis = MateAxis::X;
        ws.motion_start = 0.0;
        ws.motion_end = 40.0;
        ws.motion_steps = 5;
        ws.motion_coverage_mode = MotionCoverageMode::ConservativeInterval;
        let _ = ws.resolve_and_sync();
        (ws, box_part, fixed_id, mover_id)
    }

    #[test]
    fn motion_study_ui_config_validation_duplicate_ids_and_custom_axis() {
        let box_part = make_box_part("Jaw", 10.0, 10.0, 10.0);
        let mut asm = AssemblyDocument::empty("DupNamesAsm");
        asm.add_part_component(
            "Basis",
            "HB-01",
            box_part.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.5, 0.5, 0.5],
        );
        let jaw_a = asm.add_part_component(
            "Backe",
            "HB-02",
            box_part.clone(),
            [30.0, 0.0, 0.0],
            [0.0; 3],
            false,
            [0.3, 0.6, 0.8],
        );
        let jaw_b = asm.add_part_component(
            "Backe",
            "HB-03",
            box_part.clone(),
            [60.0, 0.0, 0.0],
            [0.0; 3],
            false,
            [0.3, 0.8, 0.6],
        );

        let mut ws = AssemblyWorkspaceState::default();
        ws.load_assembly(asm);
        let _ = ws.resolve_and_sync();

        // Duplicate-named components are unambiguously addressed by ComponentId (#id name)
        ws.motion_target_comp_id = Some(jaw_a);
        ws.motion_steps = 120; // Expanded beyond old 24 ceiling!
        let cfg_a = ws.build_motion_study_config().expect("valid config A");
        assert_eq!(cfg_a.target_component_id, Some(jaw_a));
        assert_eq!(cfg_a.steps, 120);
        let id_a = ws.compute_live_motion_identity().expect("identity A");

        ws.motion_target_comp_id = Some(jaw_b);
        ws.motion_steps = 360;
        let cfg_b = ws.build_motion_study_config().expect("valid config B");
        assert_eq!(cfg_b.target_component_id, Some(jaw_b));
        assert_eq!(cfg_b.steps, 360);
        let id_b = ws.compute_live_motion_identity().expect("identity B");
        assert_ne!(id_a.combined_sha256, id_b.combined_sha256);

        // UI displays `#{id} {name}` for the selected duplicate component
        let ctx = egui::Context::default();
        let mut toast = String::new();
        let (out, _) = run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
        let texts = collect_painted_texts(&out);
        assert!(
            texts
                .iter()
                .any(|(t, _, _)| t.contains(&format!("#{jaw_b} Backe"))),
            "UI must display unambiguous #id name for duplicate-named components"
        );

        // Custom f64 origin/direction works and normalizes cleanly
        ws.motion_use_custom_axis = true;
        ws.motion_custom_origin_mm = [12.5, -3.25, 7.0];
        ws.motion_custom_axis_dir = [3.0, 4.0, 0.0];
        let cfg_custom = ws
            .build_motion_study_config()
            .expect("valid custom axis config");
        assert_eq!(cfg_custom.axis_origin, [12.5, -3.25, 7.0]);
        assert!((cfg_custom.axis_dir[0] - 0.6).abs() < 1e-12);
        assert!((cfg_custom.axis_dir[1] - 0.8).abs() < 1e-12);

        // Invalid inputs fail closed cleanly and disable Run button
        type InvalidMutFn = Box<dyn FnOnce(&mut AssemblyWorkspaceState)>;
        let invalid_cases: Vec<(&str, InvalidMutFn)> = vec![
            ("nan_start", Box::new(|s| s.motion_start = f64::NAN)),
            ("inf_end", Box::new(|s| s.motion_end = f64::INFINITY)),
            ("steps_1", Box::new(|s| s.motion_steps = 1)),
            ("steps_361", Box::new(|s| s.motion_steps = 361)),
            (
                "zero_custom_dir",
                Box::new(|s| {
                    s.motion_use_custom_axis = true;
                    s.motion_custom_axis_dir = [0.0, 0.0, 0.0];
                }),
            ),
            (
                "nan_custom_origin",
                Box::new(|s| {
                    s.motion_use_custom_axis = true;
                    s.motion_custom_origin_mm = [f64::NAN, 0.0, 0.0];
                }),
            ),
            (
                "missing_target_id",
                Box::new(|s| s.motion_target_comp_id = Some(9999)),
            ),
        ];
        for (label, mutate) in invalid_cases {
            let mut ws_bad = AssemblyWorkspaceState::default();
            ws_bad.load_assembly(ws.assembly.clone());
            ws_bad.motion_target_comp_id = Some(jaw_a);
            let _ = ws_bad.resolve_and_sync();
            mutate(&mut ws_bad);
            assert!(
                ws_bad.build_motion_study_config().is_err(),
                "Case '{label}' must fail closed in build_motion_study_config"
            );
            assert!(
                ws_bad.compute_live_motion_identity().is_none(),
                "Case '{label}' must yield None live identity"
            );
            let ctx_bad = egui::Context::default();
            let mut toast_bad = String::new();
            let (out_bad, act0) = run_assembly_frame(
                &ctx_bad,
                test_raw_input(),
                &mut ws_bad,
                &box_part,
                &mut toast_bad,
            );
            assert_eq!(act0, AssemblyUiAction::None);
            let texts_bad = collect_painted_texts(&out_bad);
            assert!(
                texts_bad
                    .iter()
                    .any(|(t, _, _)| t.contains("Eingabefehler:")),
                "Case '{label}' must render inline validation error"
            );
            let start_rect = texts_bad
                .iter()
                .find(|(t, _, _)| t.contains("Bewegungsstudie starten"))
                .map(|(_, _, r)| *r)
                .expect("start button rect");
            let (_, click_act) = run_assembly_frame(
                &ctx_bad,
                click_raw_input(start_rect.center()),
                &mut ws_bad,
                &box_part,
                &mut toast_bad,
            );
            assert_eq!(
                click_act,
                AssemblyUiAction::None,
                "Disabled start button for invalid case '{label}' must not emit RunMotionStudy"
            );
        }
    }

    #[test]
    fn motion_study_ui_frame0_stale_invalidation_on_every_mutation() {
        use hainbuch_core::assembly::run_motion_study_with_config;

        let (base_ws, box_part, fixed_id, mover_id) = make_synthetic_motion_workspace(false);
        let base_cfg = base_ws
            .build_motion_study_config()
            .expect("valid base config");
        let base_id = base_ws
            .compute_live_motion_identity()
            .expect("valid base identity");
        let base_report = run_motion_study_with_config(&base_ws.assembly, &base_cfg, None);
        assert_eq!(
            base_report.status,
            MotionStudyStatus::VerifiedRange,
            "clear synthetic sweep must certify VerifiedRange, got {:?} ({:?})",
            base_report.status,
            base_report.unverified_reasons
        );

        let build_fresh_ws = || -> AssemblyWorkspaceState {
            let mut ws = AssemblyWorkspaceState::default();
            ws.load_assembly(base_ws.assembly.clone());
            ws.motion_target_comp_id = Some(mover_id);
            ws.motion_kind = MotionKind::TranslateMm;
            ws.motion_axis = MateAxis::X;
            ws.motion_start = 0.0;
            ws.motion_end = 40.0;
            ws.motion_steps = 5;
            ws.motion_coverage_mode = MotionCoverageMode::ConservativeInterval;
            let _ = ws.resolve_and_sync();
            ws.install_motion_study_report(base_report.clone(), base_id.clone());
            ws
        };

        // Sanity: Fresh state paints green VerifiedRange and zero STALE banner
        {
            let mut ws = build_fresh_ws();
            let ctx = egui::Context::default();
            let mut toast = String::new();
            let (out, act) =
                run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
            assert_eq!(act, AssemblyUiAction::None);
            let texts = collect_painted_texts(&out);
            assert!(ws.motion_stale_reasons.is_empty());
            assert!(texts.iter().any(|(t, c, _)| {
                t.contains("BEREICH KONSERVATIV GEPRUEFT (KEINE KOLLISION)")
                    && *c == Some(CAD_GREEN)
            }));
            assert!(!texts.iter().any(|(t, _, _)| t.contains("VERALTET / STALE")));
            assert!(ws.can_apply_motion_preview_frame(0).is_ok());
        }

        let part_extra = box_part.clone();
        type MutFn = Box<dyn Fn(&mut AssemblyWorkspaceState)>;
        let mutations: Vec<(&str, MutFn)> = vec![
            (
                "target_comp_id",
                Box::new(move |s| s.motion_target_comp_id = Some(fixed_id)),
            ),
            (
                "motion_kind",
                Box::new(|s| s.motion_kind = MotionKind::RotateDeg),
            ),
            ("motion_axis", Box::new(|s| s.motion_axis = MateAxis::Z)),
            (
                "custom_axis",
                Box::new(|s| {
                    s.motion_use_custom_axis = true;
                    s.motion_custom_axis_dir = [0.0, 1.0, 0.0];
                }),
            ),
            ("motion_start", Box::new(|s| s.motion_start = 2.0)),
            ("motion_end", Box::new(|s| s.motion_end = 25.0)),
            ("motion_steps", Box::new(|s| s.motion_steps = 10)),
            (
                "coverage_mode",
                Box::new(|s| s.motion_coverage_mode = MotionCoverageMode::DiscreteSamplesOnly),
            ),
            (
                "set_component_pose",
                Box::new(move |s| {
                    assert!(s.set_component_pose(mover_id, [35.0, 0.0, 0.0], [0.0; 3]));
                }),
            ),
            (
                "external_pose_edit",
                Box::new(move |s| {
                    if let Some(c) = s.assembly.components.iter_mut().find(|c| c.id == mover_id) {
                        c.translation_mm[1] += 3.0;
                    }
                }),
            ),
            (
                "fixed_flag_edit",
                Box::new(move |s| {
                    if let Some(c) = s.assembly.components.iter_mut().find(|c| c.id == mover_id) {
                        c.fixed = true;
                    }
                }),
            ),
            (
                "suppress_component",
                Box::new(move |s| {
                    assert!(s.set_component_suppressed(mover_id, true));
                }),
            ),
            (
                "mate_added",
                Box::new(move |s| {
                    s.assembly.mates.push(AssemblyMate {
                        id: 77,
                        name: "LimitTest".into(),
                        comp_a: fixed_id,
                        comp_b: mover_id,
                        kind: MateKind::LimitDistance {
                            axis: MateAxis::X,
                            min_mm: 10.0,
                            max_mm: 80.0,
                        },
                        anchor_a: None,
                        anchor_b: None,
                        suppressed: false,
                    });
                }),
            ),
            (
                "component_added",
                Box::new(move |s| {
                    s.assembly.add_part_component(
                        "Zusatzteil",
                        "HB-ADD",
                        part_extra.clone(),
                        [120.0, 0.0, 0.0],
                        [0.0; 3],
                        true,
                        [0.6, 0.6, 0.6],
                    );
                }),
            ),
            (
                "component_removed",
                Box::new(move |s| {
                    s.assembly.components.retain(|c| c.id != mover_id);
                }),
            ),
            (
                "exploded_factor",
                Box::new(|s| {
                    s.set_exploded_factor(0.5);
                }),
            ),
        ];

        for (label, mutate) in mutations {
            let mut ws = build_fresh_ws();
            mutate(&mut ws);

            // Frame 0: render directly without any manual sync call -> MUST paint STALE immediately!
            let ctx = egui::Context::default();
            let mut toast = String::new();
            let (out, act) =
                run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
            assert_eq!(act, AssemblyUiAction::None);
            let texts = collect_painted_texts(&out);

            assert!(
                !ws.motion_stale_reasons.is_empty(),
                "Mutation '{label}' must populate motion_stale_reasons on Frame 0"
            );
            assert!(
                texts
                    .iter()
                    .any(|(t, _, _)| t.contains("VERALTET / STALE — NEUBERECHNUNG ERFORDERLICH")),
                "Mutation '{label}' must paint STALE banner on Frame 0"
            );
            assert!(
                !texts.iter().any(|(t, _, _)| t.contains("Kollisionsfrei")
                    || t.contains("BEREICH KONSERVATIV GEPRUEFT")),
                "Mutation '{label}' must NEVER paint green verified/Kollisionsfrei text on Frame 0"
            );
            assert!(
                ws.can_apply_motion_preview_frame(0).is_err(),
                "Mutation '{label}' must fail-close Apply gate on Frame 0"
            );

            // Clicking the disabled Apply button on next frame must NOT emit ApplyMotionPreviewPose
            let apply_rect = texts
                .iter()
                .find(|(t, _, _)| t.contains("Vorschau-Position uebernehmen (1 Undo)"))
                .map(|(_, _, r)| *r)
                .expect("disabled Apply button rect");
            let (_, click_act) = run_assembly_frame(
                &ctx,
                click_raw_input(apply_rect.center()),
                &mut ws,
                &box_part,
                &mut toast,
            );
            assert_eq!(
                click_act,
                AssemblyUiAction::None,
                "Clicking disabled Apply after '{label}' must emit None"
            );
        }

        // Undo & Redo Frame-0 invalidation: run study on edited state S1, then Undo to S0 -> STALE!
        let mut ws_undo = build_fresh_ws();
        assert!(ws_undo.set_component_pose(mover_id, [32.0, 0.0, 0.0], [0.0; 3]));
        let cfg_s1 = ws_undo
            .build_motion_study_config()
            .expect("valid S1 config");
        let id_s1 = ws_undo
            .compute_live_motion_identity()
            .expect("valid S1 identity");
        let rep_s1 = run_motion_study_with_config(&ws_undo.assembly, &cfg_s1, None);
        ws_undo.install_motion_study_report(rep_s1, id_s1);
        assert!(ws_undo.motion_stale_reasons.is_empty());

        let gen_before_undo = ws_undo.motion_job_generation;
        assert!(ws_undo.undo(), "undo pose edit to S0");
        assert!(ws_undo.motion_job_generation > gen_before_undo);
        let ctx_u = egui::Context::default();
        let mut toast_u = String::new();
        let (out_u, _) = run_assembly_frame(
            &ctx_u,
            test_raw_input(),
            &mut ws_undo,
            &box_part,
            &mut toast_u,
        );
        let texts_u = collect_painted_texts(&out_u);
        assert!(!ws_undo.motion_stale_reasons.is_empty());
        assert!(
            texts_u
                .iter()
                .any(|(t, _, _)| t.contains("VERALTET / STALE — NEUBERECHNUNG ERFORDERLICH")),
            "Undo to S0 must paint STALE banner on Frame 0"
        );
        assert!(
            !texts_u
                .iter()
                .any(|(t, _, _)| t.contains("BEREICH KONSERVATIV GEPRUEFT")
                    || t.contains("Kollisionsfrei")),
            "Undo to S0 must NEVER paint green verified banner"
        );
    }

    #[test]
    fn motion_study_ui_honest_six_states_zero_false_green() {
        use hainbuch_core::assembly::run_motion_study_with_config;

        // 1. Colliding (real narrow mid-sweep obstacle caught by conservative interval!)
        {
            let (mut ws, box_part, _, _) = make_synthetic_motion_workspace(true);
            ws.motion_steps = 3; // Samples at 0, 20, 40 -> obstacle at x=55 (delta=25) sits between samples!
            let cfg = ws.build_motion_study_config().expect("colliding cfg");
            let id = ws.compute_live_motion_identity().expect("colliding id");
            let rep = run_motion_study_with_config(&ws.assembly, &cfg, None);
            assert_eq!(rep.status, MotionStudyStatus::Colliding);
            ws.install_motion_study_report(rep, id);

            let ctx = egui::Context::default();
            let mut toast = String::new();
            let (out, _) =
                run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
            let texts = collect_painted_texts(&out);
            assert!(
                texts
                    .iter()
                    .any(|(t, c, _)| t.contains("KOLLISION ERKANNT") && *c == Some(HAINBUCH_RED)),
                "Colliding must paint red KOLLISION ERKANNT"
            );
            assert!(texts.iter().any(|(t, _, _)| t.contains("Kollisionspaar:")));
            assert!(texts
                .iter()
                .any(|(t, _, _)| t.contains("Kontakt-/Naeherungspunkte:")));
            assert!(texts
                .iter()
                .any(|(t, _, _)| t.contains("Durchdringungsvolumen:")));
            assert!(!texts.iter().any(|(t, _, _)| t.contains("Kollisionsfrei")
                || t.contains("BEREICH KONSERVATIV GEPRUEFT")));
        }

        // 2. VerifiedRange (real clear conservative sweep)
        {
            let (mut ws, box_part, _, _) = make_synthetic_motion_workspace(false);
            let cfg = ws.build_motion_study_config().expect("verified cfg");
            let id = ws.compute_live_motion_identity().expect("verified id");
            let rep = run_motion_study_with_config(&ws.assembly, &cfg, None);
            assert_eq!(rep.status, MotionStudyStatus::VerifiedRange);
            ws.install_motion_study_report(rep, id);

            let ctx = egui::Context::default();
            let mut toast = String::new();
            let (out, _) =
                run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
            let texts = collect_painted_texts(&out);
            assert!(texts.iter().any(|(t, c, _)| {
                t.contains("BEREICH KONSERVATIV GEPRUEFT (KEINE KOLLISION)")
                    && *c == Some(CAD_GREEN)
            }));
            assert!(texts
                .iter()
                .any(|(t, _, _)| t.contains("Zertifizierte Intervalle:")));
            assert!(texts.iter().any(|(t, _, _)| t.contains("OCCT-Wartezeit")));
            assert!(
                texts
                    .iter()
                    .any(|(t, _, _)| t.contains("KEINE reale Maschinen- oder Betriebsfreigabe")),
                "VerifiedRange must include explicit non-machine-release boundary disclaimer"
            );
        }

        // 3. SampledOnly (discrete samples only -> NEVER green "Kollisionsfrei"!)
        {
            let (mut ws, box_part, _, _) = make_synthetic_motion_workspace(false);
            ws.motion_coverage_mode = MotionCoverageMode::DiscreteSamplesOnly;
            let cfg = ws.build_motion_study_config().expect("sampled cfg");
            let id = ws.compute_live_motion_identity().expect("sampled id");
            let rep = run_motion_study_with_config(&ws.assembly, &cfg, None);
            assert_eq!(rep.status, MotionStudyStatus::SampledOnly);
            ws.install_motion_study_report(rep, id);

            let ctx = egui::Context::default();
            let mut toast = String::new();
            let (out, _) =
                run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
            let texts = collect_painted_texts(&out);
            assert!(texts.iter().any(|(t, c, _)| {
                t.contains("NUR STICHPROBEN GEPRUEFT (ZWISCHENRAEUME UNGEPRUEFT)")
                    && *c != Some(CAD_GREEN)
            }));
            assert!(
                !texts.iter().any(|(t, _, _)| t.contains("Kollisionsfrei")
                    || t.contains("BEREICH KONSERVATIV GEPRUEFT")),
                "SampledOnly must NEVER paint Kollisionsfrei or green VerifiedRange"
            );
            assert!(
                !texts
                    .iter()
                    .any(|(t, c, _)| t.contains("Frame-Status:") && *c == Some(CAD_GREEN)),
                "SampledOnly frame status must NEVER be green"
            );
        }

        // 4. IncompleteUnverified (fixed target violation -> NEVER green!)
        {
            let (mut ws, box_part, fixed_id, _) = make_synthetic_motion_workspace(false);
            ws.motion_target_comp_id = Some(fixed_id);
            let cfg = ws.build_motion_study_config().expect("fixed target cfg");
            let id = ws.compute_live_motion_identity().expect("fixed target id");
            let rep = run_motion_study_with_config(&ws.assembly, &cfg, None);
            assert_eq!(rep.status, MotionStudyStatus::IncompleteUnverified);
            ws.install_motion_study_report(rep, id);

            let ctx = egui::Context::default();
            let mut toast = String::new();
            let (out, _) =
                run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
            let texts = collect_painted_texts(&out);
            assert!(texts.iter().any(|(t, c, _)| {
                t.contains("UNVOLLSTAENDIG / NICHT VERIFIZIERT") && *c != Some(CAD_GREEN)
            }));
            assert!(!texts.iter().any(|(t, _, _)| t.contains("Kollisionsfrei")
                || t.contains("BEREICH KONSERVATIV GEPRUEFT")));
        }

        // 5. Cancelled (amber ABGEBROCHEN, zero green claim, Apply disabled!)
        {
            let (mut ws, box_part, _, _) = make_synthetic_motion_workspace(false);
            let cfg = ws.build_motion_study_config().expect("cancel cfg");
            let id = ws.compute_live_motion_identity().expect("cancel id");
            let token = hainbuch_core::job::CancellationToken::new();
            token.cancel();
            let rep = run_motion_study_with_config(&ws.assembly, &cfg, Some(&token));
            assert_eq!(rep.status, MotionStudyStatus::Cancelled);
            ws.install_motion_study_report(rep, id);

            let ctx = egui::Context::default();
            let mut toast = String::new();
            let (out, _) =
                run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
            let texts = collect_painted_texts(&out);
            assert!(texts
                .iter()
                .any(|(t, c, _)| t.contains("ABGEBROCHEN") && *c == Some(CAD_AMBER)));
            assert!(!texts.iter().any(|(t, _, _)| t.contains("Kollisionsfrei")
                || t.contains("BEREICH KONSERVATIV GEPRUEFT")));
            assert!(ws.can_apply_motion_preview_frame(0).is_err());
        }

        // 6. Failed (red FEHLGESCHLAGEN with exact reason, zero green claim, Apply disabled!)
        {
            let (mut ws, box_part, _, _) = make_synthetic_motion_workspace(false);
            let cfg = ws.build_motion_study_config().expect("failed base cfg");
            let id = ws.compute_live_motion_identity().expect("failed base id");
            let mut rep = run_motion_study_with_config(&ws.assembly, &cfg, None);
            rep.status = MotionStudyStatus::Failed;
            rep.unverified_reasons
                .push("Synthetischer B-Rep Fehler fuer UI-Statuspruefung".to_string());
            ws.install_motion_study_report(rep, id);

            let ctx = egui::Context::default();
            let mut toast = String::new();
            let (out, _) =
                run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
            let texts = collect_painted_texts(&out);
            assert!(texts
                .iter()
                .any(|(t, c, _)| t.contains("FEHLGESCHLAGEN") && *c == Some(HAINBUCH_RED)));
            assert!(texts
                .iter()
                .any(|(t, _, _)| t.contains("Synthetischer B-Rep Fehler")));
            assert!(!texts.iter().any(|(t, _, _)| t.contains("Kollisionsfrei")
                || t.contains("BEREICH KONSERVATIV GEPRUEFT")));
            assert!(ws.can_apply_motion_preview_frame(0).is_err());
        }
    }

    #[test]
    fn motion_study_ui_nonblocking_run_cancel_and_pure_preview_scrubber() {
        use hainbuch_core::assembly::run_motion_study_with_config;
        use hainbuch_core::evidence::ContentHash;

        let (mut ws, box_part, _, mover_id) = make_synthetic_motion_workspace(false);
        let ctx = egui::Context::default();
        let mut toast = String::new();

        // Frame 0: initial layout -> find non-blocking "Bewegungsstudie starten" button
        let (out0, act0) =
            run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
        assert_eq!(act0, AssemblyUiAction::None);
        let texts0 = collect_painted_texts(&out0);
        let start_rect = texts0
            .iter()
            .find(|(t, _, _)| t.contains("Bewegungsstudie starten"))
            .map(|(_, _, r)| *r)
            .expect("Bewegungsstudie starten button");

        // Frame 1: click Start -> emits non-blocking RunMotionStudy (no synchronous sweep!)
        let t_click = std::time::Instant::now();
        let (_, act1) = run_assembly_frame(
            &ctx,
            click_raw_input(start_rect.center()),
            &mut ws,
            &box_part,
            &mut toast,
        );
        let click_ms = t_click.elapsed().as_secs_f64() * 1000.0;
        assert!(
            ws.motion_report.is_none(),
            "UI must NEVER run synchronous motion study inline"
        );
        let (emitted_cfg, emitted_id) = match act1 {
            AssemblyUiAction::RunMotionStudy { config, identity } => (config, identity),
            other => panic!("expected RunMotionStudy action, got {other:?}"),
        };
        assert_eq!(emitted_cfg.target_component_id, Some(mover_id));
        assert_eq!(emitted_cfg.steps, 5);
        assert_eq!(ws.compute_live_motion_identity(), Some(emitted_id.clone()));
        assert!(
            click_ms < 500.0,
            "non-blocking RunMotionStudy click frame took unexpectedly long: {click_ms:.2} ms"
        );

        // Frame 2: job running -> running indicator + Abbrechen visible, Start disabled
        let gen = ws.bump_motion_generation();
        assert!(gen >= 1);
        ws.motion_job_running = true;
        let (out2, act2) =
            run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
        assert_eq!(act2, AssemblyUiAction::None);
        let texts2 = collect_painted_texts(&out2);
        assert!(texts2
            .iter()
            .any(|(t, _, _)| t.contains("Hintergrund-Bewegungsstudie laeuft")));
        let cancel_rect = texts2
            .iter()
            .find(|(t, _, _)| t == "Abbrechen")
            .map(|(_, _, r)| *r)
            .expect("Abbrechen button while running");

        // Frame 3: click Abbrechen -> emits CancelMotionStudy without mutating assembly/Undo
        let asm_hash_before = ContentHash::from_json(&ws.assembly);
        let (_, act3) = run_assembly_frame(
            &ctx,
            click_raw_input(cancel_rect.center()),
            &mut ws,
            &box_part,
            &mut toast,
        );
        assert_eq!(act3, AssemblyUiAction::CancelMotionStudy);
        assert_eq!(ContentHash::from_json(&ws.assembly), asm_hash_before);
        assert!(!ws.can_undo());

        ws.mark_motion_study_cancelled("Manuell durch Benutzer abgebrochen");
        assert!(!ws.motion_job_running);
        assert!(ws.motion_last_discarded_notice.is_some());

        // Frame 4: install fresh multi-frame report & scrub preview WITHOUT mutating assembly/Undo!
        let report = run_motion_study_with_config(&ws.assembly, &emitted_cfg, None);
        assert_eq!(report.status, MotionStudyStatus::VerifiedRange);
        assert_eq!(report.frames.len(), 5);
        ws.install_motion_study_report(report, emitted_id);

        let doc_gen_before = ws.doc_generation();
        let rev_before = ws.revision;
        let (out4, act4) =
            run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
        assert_eq!(act4, AssemblyUiAction::None);
        assert_eq!(ws.motion_preview_frame_idx, Some(0));
        let texts4 = collect_painted_texts(&out4);
        assert!(texts4.iter().any(|(t, _, _)| t.contains("Frame 1/5:")));

        // Click ">" scrubber button twice (Frame 0 -> 1 -> 2)
        for expected_idx in [1usize, 2usize] {
            let (out_pre, _) =
                run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
            let next_rect = collect_painted_texts(&out_pre)
                .iter()
                .find(|(t, _, _)| t == ">")
                .map(|(_, _, r)| *r)
                .expect("preview '>' button");
            let (out_step, act_step) = run_assembly_frame(
                &ctx,
                click_raw_input(next_rect.center()),
                &mut ws,
                &box_part,
                &mut toast,
            );
            assert_eq!(act_step, AssemblyUiAction::None);
            assert_eq!(ws.motion_preview_frame_idx, Some(expected_idx));
            assert_eq!(
                ContentHash::from_json(&ws.assembly),
                asm_hash_before,
                "Pure preview scrubbing must NEVER mutate AssemblyDocument"
            );
            assert!(!ws.can_undo(), "Pure preview scrubbing must push 0 Undo");
            assert_eq!(ws.doc_generation(), doc_gen_before);
            assert_eq!(ws.revision, rev_before);
            assert!(collect_painted_texts(&out_step)
                .iter()
                .any(|(t, _, _)| t.contains(&format!("Frame {}/5:", expected_idx + 1))));
        }

        // Frame 7: click explicit "Vorschau-Position uebernehmen (1 Undo)" -> emits ApplyMotionPreviewPose { frame_index: 2 }
        let (out_apply_pre, _) =
            run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
        let apply_rect = collect_painted_texts(&out_apply_pre)
            .iter()
            .find(|(t, _, _)| t.contains("Vorschau-Position uebernehmen (1 Undo)"))
            .map(|(_, _, r)| *r)
            .expect("Apply button rect");
        let (_, apply_act) = run_assembly_frame(
            &ctx,
            click_raw_input(apply_rect.center()),
            &mut ws,
            &box_part,
            &mut toast,
        );
        assert_eq!(
            apply_act,
            AssemblyUiAction::ApplyMotionPreviewPose { frame_index: 2 }
        );
        // Emitting the action itself does not mutate assembly (app.rs applies atomically via core validated helper!)
        assert_eq!(ContentHash::from_json(&ws.assembly), asm_hash_before);

        // Frame 8: invalid frame disables Apply button fail-closed!
        if let Some(ref mut rep) = ws.motion_report {
            rep.frames[2].valid = false;
            rep.frames[2].invalid_reason = Some("LimitDistance verletzt".to_string());
        }
        assert!(ws.can_apply_motion_preview_frame(2).is_err());
        let (out_inv, _) =
            run_assembly_frame(&ctx, test_raw_input(), &mut ws, &box_part, &mut toast);
        let texts_inv = collect_painted_texts(&out_inv);
        assert!(texts_inv
            .iter()
            .any(|(t, _, _)| t.contains("Frame-Status: UNGUELTIG")));
        let apply_rect_inv = texts_inv
            .iter()
            .find(|(t, _, _)| t.contains("Vorschau-Position uebernehmen (1 Undo)"))
            .map(|(_, _, r)| *r)
            .expect("disabled Apply button for invalid frame");
        let (_, inv_act) = run_assembly_frame(
            &ctx,
            click_raw_input(apply_rect_inv.center()),
            &mut ws,
            &box_part,
            &mut toast,
        );
        assert_eq!(
            inv_act,
            AssemblyUiAction::None,
            "Disabled Apply button for invalid frame must not emit ApplyMotionPreviewPose"
        );
    }

    #[test]
    fn c19c9_bug3_assembly_workspace_zero_text_overlap_at_1280_1024_900() {
        use crate::ui::theme::{
            apply_hainbuch_theme_mode, set_active_theme_mode, wcag_contrast_ratio, ThemeMode,
            ThemeTokens, CAD_NAVY,
        };
        use hainbuch_core::assembly::{AssemblyDocument, AssemblyMate, MateAxis, MateKind};

        fn collect_visible_clipped_texts(
            out: &egui::FullOutput,
        ) -> Vec<(String, Color32, egui::Rect)> {
            fn walk(
                shape: &egui::epaint::Shape,
                clip: egui::Rect,
                acc: &mut Vec<(String, Color32, egui::Rect)>,
            ) {
                match shape {
                    egui::epaint::Shape::Text(ts) => {
                        let txt = ts.galley.text().to_string();
                        if txt.trim().is_empty() {
                            return;
                        }
                        let color = ts
                            .override_text_color
                            .or_else(|| {
                                ts.galley
                                    .job
                                    .sections
                                    .first()
                                    .map(|s| s.format.color)
                                    .filter(|c| *c != Color32::PLACEHOLDER)
                            })
                            .unwrap_or(ts.fallback_color);
                        // Use per-row glyph rects (`row.rect`) instead of `galley.rect` because
                        // `galley.rect.left()` is always 0.0 even when `horizontal_wrapped`
                        // indents row 0 (`first_row_indent`) or wraps across multiple rows.
                        for row in &ts.galley.rows {
                            if row.glyphs.is_empty() {
                                continue;
                            }
                            let row_text: String = row.glyphs.iter().map(|g| g.chr).collect();
                            if row_text.trim().is_empty() {
                                continue;
                            }
                            let raw_rect = row.rect.translate(ts.pos.to_vec2());
                            let vis_rect = raw_rect.intersect(clip);
                            if vis_rect.width() <= 0.5 || vis_rect.height() <= 0.5 {
                                continue;
                            }
                            acc.push((row_text, color, vis_rect));
                        }
                    }
                    egui::epaint::Shape::Vec(v) => {
                        for s in v {
                            walk(s, clip, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, clipped.clip_rect, &mut acc);
            }
            acc
        }

        // Build a rich multi-component Hainbuch chuck assembly with long realistic names,
        // mates, BOM rows, selected component, and diagnostics.
        let mut asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        if let Some(c0) = asm.components.get_mut(0) {
            c0.name = "TOPlus_mini_Spannfutter_Grundkoerper_DN110_Gehaeuse_Rev04".into();
        }
        if let Some(c1) = asm.components.get_mut(1) {
            c1.name = "Spannkopf_Sechskant_D42_Vulkanisiert_Sonderausfuehrung".into();
        }
        if asm.components.len() >= 2 {
            let id_a = asm.components[0].id;
            let id_b = asm.components[1].id;
            asm.mates.push(AssemblyMate {
                id: 901,
                name: "Konzentrizitaet_Hauptachse_Spannkopf_Grundkoerper_ISO".into(),
                comp_a: id_a,
                comp_b: id_b,
                kind: MateKind::Concentric { axis: MateAxis::Z },
                anchor_a: None,
                anchor_b: None,
                suppressed: false,
            });
        }

        let active_part = PartDocument::sample_hainbuch_flange();
        let mut ws = AssemblyWorkspaceState::default();
        ws.load_assembly(asm);
        ws.selected_comp = ws.assembly.components.first().map(|c| c.id);
        let _ = ws.resolve_and_sync();

        // Test exact target desktop viewports (1280x800, 1024x768, 900x700), PLUS full-height
        // tall frames (2400px) so every section below the fold (Mates, BOM, Diagnostics, Motion)
        // is also checked, PLUS 260px sidebar (inner width ~640px < 860px stacked layout)
        // in BOTH Light and Dark themes!
        let cases: &[(&str, f32, f32, f32)] = &[
            ("1280x800_full", 1280.0, 800.0, 0.0),
            ("1024x768_full", 1024.0, 768.0, 0.0),
            ("900x700_full", 900.0, 700.0, 0.0),
            ("900x700_with_260px_sidebar", 900.0, 700.0, 260.0),
            ("1280x2400_all_sections", 1280.0, 2400.0, 0.0),
            ("1024x2400_all_sections", 1024.0, 2400.0, 0.0),
            ("900x2400_all_sections", 900.0, 2400.0, 0.0),
            ("900x2400_stacked_sidebar", 900.0, 2400.0, 260.0),
        ];

        for mode in [ThemeMode::Light, ThemeMode::Dark] {
            let tk = ThemeTokens::for_mode(mode);
            for &(label, w, h, sidebar_w) in cases {
                let ctx = egui::Context::default();
                apply_hainbuch_theme_mode(&ctx, mode);
                let mut toast = String::new();
                let mut out = Default::default();
                // Run 3 frames so egui::Grid & ScrollArea layouts converge fully.
                for frame_idx in 0..3 {
                    let raw = egui::RawInput {
                        screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h))),
                        time: Some(frame_idx as f64 * 0.1),
                        ..Default::default()
                    };
                    out = ctx.run(raw, |ctx| {
                        if sidebar_w > 0.0 {
                            egui::SidePanel::left("c19c9_asm_test_sidebar")
                                .exact_width(sidebar_w)
                                .show(ctx, |ui| {
                                    ui.label("FeatureManager");
                                });
                        }
                        egui::CentralPanel::default().show(ctx, |ui| {
                            egui::ScrollArea::vertical().show(ui, |ui| {
                                let _ = ui_assembly(&mut ws, ui, &active_part, &mut toast);
                            });
                        });
                    });
                }

                let texts = collect_visible_clipped_texts(&out);
                assert!(
                    texts.len() >= 20,
                    "{mode:?}/{label}: expected substantial assembly UI text (>= 20), got {}",
                    texts.len()
                );

                // Pairwise overlap check: ZERO text-rect collisions (> 1.0 px^2)!
                let mut overlaps = Vec::new();
                for (i, (ti, _, ri)) in texts.iter().enumerate() {
                    for (tj, _, rj) in texts.iter().skip(i + 1) {
                        let inter = ri.intersect(*rj);
                        if inter.width() > 0.0 && inter.height() > 0.0 {
                            let area = inter.width() * inter.height();
                            if area > 1.0 {
                                overlaps.push(format!(
                                    "'{ti}' ({ri:?}) overlaps '{tj}' ({rj:?}) by {area:.1}px^2"
                                ));
                            }
                        }
                    }
                }
                assert!(
                    overlaps.is_empty(),
                    "{mode:?}/{label}: found {} overlapping text pairs in ui_assembly:\n{}",
                    overlaps.len(),
                    overlaps.join("\n")
                );

                if mode == ThemeMode::Dark {
                    for (txt, col, _) in &texts {
                        assert_ne!(
                            *col, CAD_NAVY,
                            "Dark/{label}: assembly text '{txt}' rendered in CAD_NAVY!"
                        );
                        assert_ne!(
                            *col,
                            Color32::BLACK,
                            "Dark/{label}: assembly text '{txt}' rendered in Color32::BLACK!"
                        );
                        if col.a() == 255 {
                            let best_cr = wcag_contrast_ratio(*col, tk.panel_bg)
                                .max(wcag_contrast_ratio(*col, tk.surface_bg))
                                .max(wcag_contrast_ratio(*col, tk.faint_bg))
                                .max(wcag_contrast_ratio(*col, tk.active_bg))
                                .max(wcag_contrast_ratio(*col, tk.selection_fill))
                                .max(wcag_contrast_ratio(*col, tk.info_button_fill))
                                .max(wcag_contrast_ratio(*col, tk.info_bg))
                                .max(wcag_contrast_ratio(*col, tk.success_bg))
                                .max(wcag_contrast_ratio(*col, tk.warning_bg))
                                .max(wcag_contrast_ratio(*col, tk.error_bg));
                            assert!(
                                best_cr >= 4.5,
                                "Dark/{label}: assembly text '{txt}' has low contrast {best_cr:.2}:1 (fg={col:?})"
                            );
                        }
                    }
                }
            }
        }

        set_active_theme_mode(ThemeMode::Light);
    }

    #[test]
    fn c19c10_assembly_selected_name_contrast_and_collision_diagnostics() {
        use crate::ui::theme::{
            apply_hainbuch_theme_mode, set_active_theme_mode, wcag_contrast_ratio, ThemeMode,
            ThemeTokens,
        };
        use hainbuch_core::assembly::{AssemblyDocument, MateAxis, MateKind, MotionStudyStatus};

        fn collect_texts_and_colors(out: &egui::FullOutput) -> Vec<(String, Color32)> {
            fn walk(shape: &egui::epaint::Shape, acc: &mut Vec<(String, Color32)>) {
                match shape {
                    egui::epaint::Shape::Text(ts) => {
                        let txt = ts.galley.text().to_string();
                        if txt.trim().is_empty() {
                            return;
                        }
                        let color = ts
                            .override_text_color
                            .or_else(|| {
                                ts.galley
                                    .job
                                    .sections
                                    .first()
                                    .map(|s| s.format.color)
                                    .filter(|c| *c != Color32::PLACEHOLDER)
                            })
                            .unwrap_or(ts.fallback_color);
                        acc.push((txt, color));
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

        // 1. Default AssemblyWorkspaceState: motion_end == +15.0 (clean non-colliding stroke),
        //    selected_comp == Some(2) (#2 Spannkopf SK65 [FREI]), and 0 collisions on baseline!
        let active_part = PartDocument::sample_hainbuch_flange();
        let mut ws = AssemblyWorkspaceState::default();
        assert!(
            (ws.motion_end - 15.0).abs() < 1e-9,
            "Default motion_end must be +15.0 mm (clean axial opening), got {}",
            ws.motion_end
        );
        assert_eq!(ws.selected_comp, Some(2));
        let _ = ws.resolve_and_sync();

        let expected_selected_label = ws
            .assembly
            .components
            .iter()
            .find(|c| c.id == 2)
            .map(|c| {
                format!(
                    "#{} {} {}",
                    c.id,
                    c.name,
                    if c.fixed { "[FIX]" } else { "[FREI]" }
                )
            })
            .expect("component #2 exists");

        // Verify ALL 3 themes (Light, Dark, HighContrast): selected button text is WHITE with
        // WCAG contrast >= 4.5:1 against tk.selection_fill (proving 1.00:1 red-on-red is dead!)
        for mode in [ThemeMode::Light, ThemeMode::Dark, ThemeMode::HighContrast] {
            let tk = ThemeTokens::for_mode(mode);
            let ctx = egui::Context::default();
            apply_hainbuch_theme_mode(&ctx, mode);
            let mut toast = String::new();
            let mut out = Default::default();
            for frame_idx in 0..2 {
                let raw = egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        Pos2::ZERO,
                        Vec2::new(1280.0, 1800.0),
                    )),
                    time: Some(frame_idx as f64 * 0.05),
                    ..Default::default()
                };
                out = ctx.run(raw, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        egui::ScrollArea::vertical().show(ui, |ui| {
                            let _ = ui_assembly(&mut ws, ui, &active_part, &mut toast);
                        });
                    });
                });
            }
            let texts = collect_texts_and_colors(&out);
            let sel_entry = texts
                .iter()
                .find(|(t, _)| t == &expected_selected_label)
                .unwrap_or_else(|| {
                    panic!(
                        "{mode:?}: full selected component name '{expected_selected_label}' must render unclipped! Got: {texts:?}"
                    )
                });
            let cr = wcag_contrast_ratio(sel_entry.1, tk.selection_fill);
            assert!(
                cr >= 4.5,
                "{mode:?}: selected component text '{expected_selected_label}' contrast {cr:.2}:1 < 4.5:1 against selection_fill={:?} (fg={:?})",
                tk.selection_fill,
                sel_entry.1
            );
            assert_eq!(
                sel_entry.1,
                Color32::WHITE,
                "{mode:?}: selected component button text must be Color32::WHITE on selection_fill"
            );
            assert!(
                texts.iter().any(|(t, _)| t.contains("0 Kollisionen (OK)")),
                "{mode:?}: clean sample chuck assembly must render '0 Kollisionen (OK)'"
            );
            assert!(
                !texts.iter().any(|(t, _)| t.contains("Kollisions-Diagnose")),
                "{mode:?}: clean sample chuck assembly must NOT render collision diagnostics card"
            );
        }

        // 2. Default motion study (+15 mm) on axial-sliding Spannkopf -> 0 collisions!
        //    Negative sweep (-15 mm) MUST STILL detect the collision (zero safety weakening)!
        let mut slide_ws = AssemblyWorkspaceState::default();
        assert!((slide_ws.motion_end - 15.0).abs() < 1e-9);
        // Sync shaft to its solved Revolute height (46.5 + 7.5 = 54.0 mm) before releasing
        // the axial Distance mate so baseline t=0 stays at Y=46.5 with 0 residual.
        if let Some(shaft) = slide_ws.assembly.components.iter_mut().find(|c| c.id == 3) {
            shaft.translation_mm[1] = 54.0;
        }
        for mate in &mut slide_ws.assembly.mates {
            if mate.comp_a == 1
                && mate.comp_b == 2
                && matches!(mate.kind, MateKind::Distance { .. })
            {
                mate.suppressed = true; // allow axial Y translation along Concentric guide
            }
        }
        let clean_cfg = slide_ws
            .build_motion_study_config()
            .expect("default +15 mm motion config must build cleanly");
        let clean_rep = hainbuch_core::assembly::run_motion_study_with_config(
            &slide_ws.assembly,
            &clean_cfg,
            None,
        );
        assert_ne!(
            clean_rep.status,
            MotionStudyStatus::Colliding,
            "Default +15 mm motion sweep must NOT self-collide: {:?}",
            clean_rep.status
        );
        assert_eq!(
            clean_rep.first_collision_value, None,
            "Default +15 mm motion sweep must have 0 collisions"
        );

        slide_ws.motion_end = -15.0;
        let colliding_cfg = slide_ws
            .build_motion_study_config()
            .expect("explicit -15 mm motion config must build cleanly");
        let colliding_rep = hainbuch_core::assembly::run_motion_study_with_config(
            &slide_ws.assembly,
            &colliding_cfg,
            None,
        );
        assert_eq!(
            colliding_rep.status,
            MotionStudyStatus::Colliding,
            "Explicit negative -15 mm sweep MUST still detect Spannkopf<->Spannflansch collision!"
        );

        // 3. Colliding assembly renders exact colliding pair names & interference volume in main card!
        let mut col_asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        for mate in &mut col_asm.mates {
            if mate.comp_a == 1 && mate.comp_b == 2 {
                if let MateKind::Distance {
                    axis: MateAxis::Y,
                    ref mut distance_mm,
                } = mate.kind
                {
                    *distance_mm = 30.0; // pushes #2 Spannkopf 16 mm into #1 Spannflansch!
                }
            }
        }
        let mut col_ws = AssemblyWorkspaceState::default();
        col_ws.load_assembly(col_asm);
        let _ = col_ws.resolve_and_sync();
        let col_out = col_ws
            .assembly_out_arc()
            .expect("solved colliding assembly output");
        let col_hits: Vec<_> = col_out
            .collisions
            .iter()
            .filter(|c| c.report.interferes)
            .collect();
        assert!(
            !col_hits.is_empty(),
            "Pushed Distance=30 mm assembly must produce real OCCT interference"
        );

        let ctx_col = egui::Context::default();
        apply_hainbuch_theme_mode(&ctx_col, ThemeMode::Light);
        let mut toast = String::new();
        let out_col = ctx_col.run(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    Pos2::ZERO,
                    Vec2::new(1280.0, 1400.0),
                )),
                ..Default::default()
            },
            |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        let _ = ui_assembly(&mut col_ws, ui, &active_part, &mut toast);
                    });
                });
            },
        );
        let col_texts = collect_texts_and_colors(&out_col);
        assert!(
            col_texts
                .iter()
                .any(|(t, _)| t.contains("Kollisions-Diagnose:")),
            "Colliding assembly must paint collision diagnostics banner: {col_texts:?}"
        );
        let hit0 = col_hits[0];
        assert!(
            col_texts.iter().any(|(t, _)| {
                t.contains(&format!("#{}", hit0.comp_a_id))
                    && t.contains(&hit0.comp_a_name)
                    && t.contains(&format!("#{}", hit0.comp_b_id))
                    && t.contains(&hit0.comp_b_name)
                    && t.contains("Volumen:")
                    && t.contains("mm³")
            }),
            "Collision banner must list exact colliding pair '#{} {} <-> #{} {} (Volumen: ... mm³)'! Rendered: {col_texts:?}",
            hit0.comp_a_id,
            hit0.comp_a_name,
            hit0.comp_b_id,
            hit0.comp_b_name
        );

        set_active_theme_mode(ThemeMode::Light);
    }
}
