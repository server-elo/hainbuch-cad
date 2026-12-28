//! Thin Desktop Application Coordinator for Hainbuch CAD 3.0.
//! Delegates cleanly to modular subsystems: `document`, `viewport`, `commands`, `ui`, and `workspaces`.

use crate::commands::sketch_cmd::toggle_construction_for_entities;
use crate::commands::{HolePickStage, PendingFeatureCmd, PendingFeatureType, SketchTool};
use crate::document::{
    autosave, commit_pdm_revision, extract_pdm_revision_to_temp, init_pdm_repo,
    inspect_pdm_for_file, inspect_pdm_for_optional_file, BackgroundResult, BackgroundWorker,
    DocumentController, LiveSyncBridge,
};
use crate::ui::command_palette::{draw_command_palette, CommandPaletteState};
use crate::ui::command_registry::{CommandTarget, PanelToggleTarget};
use crate::ui::dialogs::{draw_dialogs, DialogAction, MassPropsDialogState, MeasurePick};
use crate::ui::feature_manager::{draw_feature_manager, FeatureManagerState, FeatureTreeAction};
use crate::ui::manager_tabs::{
    draw_left_manager_panel, ConfigManagerAction, ConfigManagerState, DimXpertAction, DimXpertState,
};
use crate::ui::property_manager::{draw_property_manager_panel, PropertyAction, SketchPlaneTarget};
use crate::ui::ribbon::{draw_command_ribbon, RibbonAction, RibbonContext};
use crate::ui::status_bar::draw_status_bar;
use crate::ui::task_pane::{draw_task_pane, TaskPaneAction, TaskPaneState};
use crate::ui::theme::{
    active_theme_tokens, apply_hainbuch_theme, apply_hainbuch_theme_mode, ThemeMode, CAD_AMBER,
    CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED,
};
use crate::ui::{CenterMode, LeftManagerTab, PanelVisibility, RibbonTab, ViewportTool};
use crate::viewport::{
    build_cosmetic_thread_rings, build_selection_breadcrumbs, draw_drag_gizmo,
    draw_heads_up_toolbar, draw_mouse_gesture_wheel, draw_selection_breadcrumbs, draw_triad_gizmo,
    draw_view_cube, draw_viewport_error_callout, effective_viewport_planes,
    intersect_plane_frame_f64, pick_marquee, pick_mesh_bvh, pick_ref_planes_all,
    pick_sketch_plane_target, plane_target_of, project_world_f64_to_viewport,
    project_world_to_viewport, resolve_pbr_params, BreadcrumbAction, CadGpuResources,
    CadViewportCallback, DisplayMode, DragGizmoSpec, GestureCommand, HeadsUpAction, HeadsUpState,
    MarqueeMode, MeshBvh, MouseGestureState, OrbitCamera, PickEntityKind, PickPrecision,
    PlaneRenderItem, PlaneTarget, SectionViewManager, SelectionEngine, SelectionFilter,
    SketchPlaneHover, StandardView, TriadGizmoSpec, ViewportErrorCallout, VisualDiffState,
};
use crate::workspaces::assembly::AssemblyUiAction;
use crate::workspaces::calculix_lab::CalculixLabAction;
use crate::workspaces::drawing::{regenerate_drawing_for_state, DrawingUiAction};
use crate::workspaces::fem::{FemAction, FemWorkspaceIdentity};
use crate::workspaces::metrology::MetrologyAction;
use crate::workspaces::openfoam_lab::OpenFoamLabAction;
use crate::workspaces::optimize::{
    EvidencePolicyChoice, OptimizeAction, OptimizeEvidenceIdentity, WorkholdingRunIdentity,
};
use crate::workspaces::parameters::ParameterAction;
use crate::workspaces::EngineeringWorkspaces;
use egui::{Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use glam::Vec3;
use hainbuch_core::project::{ProjectPackage, ProjectRecoverySource};
use hainbuch_core::{
    BasePlane, FaceSignature, FeatureId, FeatureKind, PartDocument, PlaneRef, RefPlaneDef,
};
use hainbuch_sketch::Sketch2D;

pub struct HainbuchCadApp {
    ctrl: DocumentController,
    camera: OrbitCamera,
    bvh: MeshBvh,
    selection: SelectionEngine,
    section: SectionViewManager,
    display_mode: DisplayMode,
    pub show_mesh_wireframe: bool,
    show_grid: bool,
    show_planes: bool,
    show_plane_labels: bool,
    show_cosmetic_threads: bool,
    appearance_override_rgb: Option<[f32; 3]>,
    appearance_override_pbr: Option<(f32, f32)>,
    hover_plane: Option<PlaneTarget>,
    selected_plane: Option<PlaneTarget>,
    awaiting_sketch_plane: bool,
    editing_sketch_plane_for: Option<FeatureId>,
    pending_sketch_tool: Option<SketchTool>,
    banner_hover_plane: Option<PlaneTarget>,
    plane_cycle_idx: usize,
    new_view_name: String,

    ribbon_tab: RibbonTab,
    center_mode: CenterMode,
    panels: PanelVisibility,
    cursor_world_pos: Option<[f64; 3]>,
    active_sketch_id: Option<FeatureId>,
    active_sketch_is_new: bool,
    tool: ViewportTool,
    tree_state: FeatureManagerState,
    config_state: ConfigManagerState,
    dimxpert: DimXpertState,
    task_pane: TaskPaneState,
    mouse_gesture: MouseGestureState,
    pending_cmd: Option<PendingFeatureCmd>,
    last_pending_active: bool,
    workspaces: EngineeringWorkspaces,

    // Interactive marquee drag state in 3D viewport
    marquee_mode_active: bool,
    marquee_start: Option<Pos2>,
    marquee_current: Option<Pos2>,
    right_drag_accum: f32,

    measure_picks: Vec<MeasurePick>,
    worker: BackgroundWorker,
    fem_job_generation: u64,
    in_flight_fem_job: Option<InFlightFemJob>,
    last_fem_identity_key: Option<FemWorkspaceIdentity>,
    cached_fem_binding: Option<CachedFemBinding>,
    last_fem_sync_watermark: (u64, hainbuch_core::MaterialKind, bool),
    drawing_job_generation: u64,
    in_flight_drawing_job: Option<InFlightDrawingJob>,
    last_drawing_identity_sha256: Option<String>,
    evidence_job_generation: u64,
    in_flight_evidence_job: Option<InFlightEvidenceJob>,
    last_evidence_identity_sha256: Option<String>,
    workholding_job_generation: u64,
    in_flight_workholding_job: Option<InFlightWorkholdingJob>,
    last_workholding_identity_sha256: Option<String>,
    in_flight_motion_job: Option<InFlightMotionJob>,
    last_motion_asm_doc_gen: u64,
    last_motion_asm_revision: u64,
    live_sync: LiveSyncBridge,
    last_published_mesh_rev: u64,
    last_published_asm_rev: u64,
    last_asm_publish_at: Option<std::time::Instant>,
    show_mass_modal: bool,
    mass_dialog_state: MassPropsDialogState,
    show_profiler_modal: bool,
    show_featureworks_modal: bool,
    visual_diff: Option<VisualDiffState>,
    visual_diff_rev_counter: u64,
    visual_diff_mesh_rev: u64,
    triad_dragging_refpoint: bool,
    featureworks_report: Option<hainbuch_core::featureworks::FeatureWorksReport>,
    show_library_modal: bool,
    show_view_popup: bool,
    show_shortcuts_modal: bool,
    command_palette: CommandPaletteState,
    applied_theme_mode: ThemeMode,
    show_about_modal: bool,
    show_recovery_prompt: bool,
    show_unsaved_close_confirm: bool,
    allow_close_without_save: bool,
    active_project_temp_dir: Option<std::path::PathBuf>,
    retired_project_temp_dirs: Vec<std::path::PathBuf>,
    project_open_notice: Option<ProjectOpenNotice>,
    status_toast: String,
    gpu_backend_name: String,
}

#[derive(Debug, Clone)]
struct InFlightFemJob {
    generation: u64,
    identity: FemWorkspaceIdentity,
    cfg: hainbuch_core::fem::FemConfig,
}

fn fem_configs_equivalent(
    a: &hainbuch_core::fem::FemConfig,
    b: &hainbuch_core::fem::FemConfig,
) -> bool {
    if a.grid_resolution != b.grid_resolution
        || a.fixed_side != b.fixed_side
        || a.load_side != b.load_side
        || a.material != b.material
        || a.mesher != b.mesher
    {
        return false;
    }
    let mut a_fixed = a.fixed_face_ids.clone();
    a_fixed.sort_unstable();
    a_fixed.dedup();
    let mut b_fixed = b.fixed_face_ids.clone();
    b_fixed.sort_unstable();
    b_fixed.dedup();
    if a_fixed != b_fixed {
        return false;
    }
    let mut a_load = a.load_face_ids.clone();
    a_load.sort_unstable();
    a_load.dedup();
    let mut b_load = b.load_face_ids.clone();
    b_load.sort_unstable();
    b_load.dedup();
    if a_load != b_load {
        return false;
    }
    if hainbuch_core::evidence::ContentHash::from_json(&a.fixed_refs)
        != hainbuch_core::evidence::ContentHash::from_json(&b.fixed_refs)
        || hainbuch_core::evidence::ContentHash::from_json(&a.load_refs)
            != hainbuch_core::evidence::ContentHash::from_json(&b.load_refs)
    {
        return false;
    }
    for (fa, fb) in a.force_n.iter().zip(b.force_n.iter()) {
        if !fa.is_finite() || !fb.is_finite() {
            return false;
        }
        let na = if *fa == 0.0 { 0.0_f64 } else { *fa };
        let nb = if *fb == 0.0 { 0.0_f64 } else { *fb };
        if na.to_bits() != nb.to_bits() {
            return false;
        }
    }
    true
}

#[derive(Debug, Clone)]
struct InFlightDrawingJob {
    generation: u64,
    identity: hainbuch_core::drawing::DrawingStateIdentity,
}

#[derive(Debug, Clone)]
struct InFlightEvidenceJob {
    generation: u64,
    identity: OptimizeEvidenceIdentity,
}

#[derive(Debug, Clone)]
struct InFlightWorkholdingJob {
    generation: u64,
    doc_name: String,
    identity: WorkholdingRunIdentity,
}

#[derive(Debug, Clone)]
struct InFlightMotionJob {
    generation: u64,
    assembly_name: String,
    doc_generation: u64,
    config: hainbuch_core::assembly::MotionStudyConfig,
    identity: hainbuch_core::assembly::MotionStudyRequestIdentity,
}

#[derive(Debug, Clone)]
struct CachedFemBinding {
    mesh_revision: u64,
    doc_name: String,
    material: hainbuch_core::MaterialKind,
    geometry_stale: bool,
    doc_content_sha256: String,
    binding: hainbuch_core::fem::FemModelBindingContext,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ProjectOpenNoticeKind {
    RecoveredFromBackup,
    IntegrityOrOpenError,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct ProjectOpenNotice {
    kind: ProjectOpenNoticeKind,
    title: String,
    detail: String,
    recovered_from: Option<std::path::PathBuf>,
    cleaned_temp_count: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StartupFileKind {
    Part,
    Project,
    Assembly,
    Drawing,
    ExternalCad,
    Unsupported,
}

impl StartupFileKind {
    fn from_path(path: &std::path::Path) -> Self {
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .map(|e| e.to_ascii_lowercase());
        match ext.as_deref() {
            Some("hcad" | "hcpart" | "json") => Self::Part,
            Some("hcproj") => Self::Project,
            Some("hcasm") => Self::Assembly,
            Some("hcdrw") => Self::Drawing,
            Some("step" | "stp" | "iges" | "igs" | "brep" | "brp" | "stl") => Self::ExternalCad,
            _ => Self::Unsupported,
        }
    }
}

fn create_unique_project_extract_dir() -> std::path::PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(1);
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let seq = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "hainbuch_proj_{}_{}_{}",
        std::process::id(),
        nanos,
        seq
    ));
    let _ = std::fs::create_dir_all(&dir);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = std::fs::set_permissions(&dir, std::fs::Permissions::from_mode(0o700));
    }
    dir
}

fn path_is_inside_dir(path: &std::path::Path, dir: &std::path::Path) -> bool {
    if path.starts_with(dir) {
        return true;
    }
    if let (Ok(canon_path), Ok(canon_dir)) =
        (std::fs::canonicalize(path), std::fs::canonicalize(dir))
    {
        return canon_path.starts_with(&canon_dir);
    }
    false
}

fn part_doc_references_dir(doc: &PartDocument, dir: &std::path::Path) -> bool {
    doc.features.iter().any(|feat| {
        if let FeatureKind::ImportedStep { path } = &feat.kind {
            path_is_inside_dir(path, dir)
        } else {
            false
        }
    })
}

fn assembly_doc_references_dir(
    asm: &hainbuch_core::assembly::AssemblyDocument,
    dir: &std::path::Path,
) -> bool {
    use hainbuch_core::assembly::ComponentSource;
    asm.components.iter().any(|comp| match &comp.source {
        ComponentSource::StepFile { path } => path_is_inside_dir(path, dir),
        ComponentSource::EmbeddedPart(part) => part_doc_references_dir(part, dir),
        ComponentSource::SubAssembly(sub) => assembly_doc_references_dir(sub, dir),
    })
}

fn fresh_drawing_doc_for_part(doc: &PartDocument) -> hainbuch_core::drawing::DrawingDocument {
    hainbuch_core::drawing::DrawingDocument {
        title: doc.name.clone(),
        datum_tags: doc.pmi_datums.clone(),
        gdt_callouts: doc.pmi_gdt.clone(),
        ..hainbuch_core::drawing::DrawingDocument::default()
    }
}

impl Drop for HainbuchCadApp {
    fn drop(&mut self) {
        self.force_cleanup_all_project_temp_dirs();
    }
}

impl HainbuchCadApp {
    /// Creates the default clean empty part document for startup (3 visible standard planes: Vorne/Oben/Rechts).
    fn default_startup_document() -> PartDocument {
        let mut doc = PartDocument::empty("Neues_Bauteil");
        doc.standard_plane_visibility = [true, false, true, false, true, false];
        doc
    }

    /// Frames the 3D camera cleanly on the active solid or on the empty 3-plane triad.
    fn frame_camera_for_doc(camera: &mut OrbitCamera, ctrl: &DocumentController) {
        if ctrl.solid.is_none() {
            camera.set_standard_view(StandardView::Isometric);
            camera.fit_bbox([-75.0, -75.0, -75.0], [75.0, 75.0, 75.0]);
        } else {
            camera.fit_bbox(ctrl.mass_props.bbox_min, ctrl.mass_props.bbox_max);
        }
    }

    pub fn new_with_file(
        cc: &eframe::CreationContext<'_>,
        initial_file: Option<std::path::PathBuf>,
    ) -> Self {
        let mut gpu_backend_name = "wgpu".to_string();
        if let Some(wgpu_state) = cc.wgpu_render_state.as_ref() {
            gpu_backend_name = format!("{:?}", wgpu_state.adapter.get_info().backend);
            let target_fmt = wgpu_state.target_format;
            let depth_fmt = wgpu::TextureFormat::Depth32Float;
            let resources = CadGpuResources::new(&wgpu_state.device, target_fmt, depth_fmt);
            wgpu_state
                .renderer
                .write()
                .callback_resources
                .insert(resources);
        }

        apply_hainbuch_theme(&cc.egui_ctx);

        let sync_path = hainbuch_core::live_sync::live_sync_path();
        let default_toast = format!(
            "Hainbuch CAD {} bereit - Bitte zuerst eine Ebene im 3D-Fenster waehlen (Vorne / Oben / Rechts)",
            env!("CARGO_PKG_VERSION")
        );
        let (initial_doc, initial_assembly, initial_seq, initial_toast, initial_from_mcp) =
            if let Some(env) = hainbuch_core::live_sync::read_from(&sync_path) {
                let age_ms =
                    hainbuch_core::live_sync::now_unix_ms().saturating_sub(env.timestamp_ms);
                if env.source == hainbuch_core::live_sync::LiveSyncSource::Mcp
                    && age_ms < 10 * 60 * 1000
                {
                    let toast = if let Some(ref asm) = env.assembly {
                        format!(
                            "Hainbuch CAD {} bereit - MCP Baugruppe geladen: {} ({} Komp.) [{}]",
                            env!("CARGO_PKG_VERSION"),
                            asm.name,
                            asm.components.len(),
                            env.event
                        )
                    } else {
                        format!(
                            "Hainbuch CAD {} bereit - MCP Live-Sync geladen: {} [{}]",
                            env!("CARGO_PKG_VERSION"),
                            env.doc.name,
                            env.event
                        )
                    };
                    (env.doc, env.assembly, env.seq, toast, true)
                } else {
                    (
                        Self::default_startup_document(),
                        None,
                        env.seq,
                        default_toast,
                        false,
                    )
                }
            } else {
                (
                    Self::default_startup_document(),
                    None,
                    0,
                    default_toast,
                    false,
                )
            };

        let ctrl = DocumentController::new(initial_doc);
        let bvh = MeshBvh::build(&ctrl.mesh, ctrl.mesh_revision);
        let mut camera = OrbitCamera::default();
        Self::frame_camera_for_doc(&mut camera, &ctrl);
        let last_published_mesh_rev = ctrl.mesh_revision;
        let mut workspaces = EngineeringWorkspaces::default();
        let start_plane_pick =
            initial_assembly.is_none() && initial_file.is_none() && ctrl.doc.features.is_empty();
        let (initial_ribbon_tab, initial_center_mode) = if let Some(asm) = initial_assembly {
            workspaces.assembly.load_assembly(asm);
            (RibbonTab::Assembly, CenterMode::Assembly)
        } else if start_plane_pick {
            (RibbonTab::Sketch, CenterMode::Viewport3D)
        } else {
            (RibbonTab::Features, CenterMode::Viewport3D)
        };
        let last_published_asm_rev = workspaces.assembly.revision;
        let last_motion_asm_doc_gen = workspaces.assembly.doc_generation();
        let live_sync = LiveSyncBridge::start(sync_path, cc.egui_ctx.clone(), initial_seq);
        if !initial_from_mcp {
            live_sync.publish_gui("gui_init", &ctrl.doc);
        }

        let mut app = Self {
            ctrl,
            camera,
            bvh,
            selection: SelectionEngine::default(),
            section: SectionViewManager::default(),
            display_mode: DisplayMode::ShadedWithEdges,
            show_mesh_wireframe: false,
            show_grid: true,
            show_planes: true,
            show_plane_labels: true,
            show_cosmetic_threads: true,
            appearance_override_rgb: None,
            appearance_override_pbr: None,
            hover_plane: None,
            selected_plane: None,
            awaiting_sketch_plane: start_plane_pick,
            editing_sketch_plane_for: None,
            pending_sketch_tool: None,
            banner_hover_plane: None,
            plane_cycle_idx: 0,
            new_view_name: String::new(),
            ribbon_tab: initial_ribbon_tab,
            center_mode: initial_center_mode,
            panels: PanelVisibility::default(),
            cursor_world_pos: None,
            active_sketch_id: None,
            active_sketch_is_new: false,
            tool: ViewportTool::Select,
            tree_state: FeatureManagerState::default(),
            config_state: ConfigManagerState::default(),
            dimxpert: DimXpertState::default(),
            task_pane: TaskPaneState::default(),
            mouse_gesture: MouseGestureState::default(),
            pending_cmd: None,
            last_pending_active: false,
            workspaces,
            marquee_mode_active: false,
            marquee_start: None,
            marquee_current: None,
            right_drag_accum: 0.0,
            measure_picks: Vec::new(),
            worker: BackgroundWorker::default(),
            fem_job_generation: 0,
            in_flight_fem_job: None,
            last_fem_identity_key: None,
            cached_fem_binding: None,
            last_fem_sync_watermark: (
                last_published_mesh_rev,
                hainbuch_core::MaterialKind::AlloySteel42CrMo4,
                false,
            ),
            drawing_job_generation: 0,
            in_flight_drawing_job: None,
            last_drawing_identity_sha256: None,
            evidence_job_generation: 0,
            in_flight_evidence_job: None,
            last_evidence_identity_sha256: None,
            workholding_job_generation: 0,
            in_flight_workholding_job: None,
            last_workholding_identity_sha256: None,
            in_flight_motion_job: None,
            last_motion_asm_doc_gen,
            last_motion_asm_revision: last_published_asm_rev,
            live_sync,
            last_published_mesh_rev,
            last_published_asm_rev,
            last_asm_publish_at: None,
            show_mass_modal: false,
            mass_dialog_state: MassPropsDialogState::default(),
            show_profiler_modal: false,
            show_featureworks_modal: false,
            visual_diff: None,
            visual_diff_rev_counter: 1_000_000,
            visual_diff_mesh_rev: 0,
            triad_dragging_refpoint: false,
            featureworks_report: None,
            show_library_modal: false,
            show_view_popup: false,
            show_shortcuts_modal: false,
            command_palette: CommandPaletteState::default(),
            applied_theme_mode: ThemeMode::Light,
            show_about_modal: false,
            show_recovery_prompt: autosave::has_recovery_autosave(),
            show_unsaved_close_confirm: false,
            allow_close_without_save: false,
            active_project_temp_dir: None,
            retired_project_temp_dirs: Vec::new(),
            project_open_notice: None,
            status_toast: initial_toast,
            gpu_backend_name,
        };
        if let Some(path) = initial_file {
            app.open_part_or_project_path(&path);
        } else {
            app.workspaces.drawing.drawing_cfg = fresh_drawing_doc_for_part(&app.ctrl.doc);
            app.sync_pmi_from_part_to_drawing();
        }
        app
    }

    #[cfg(test)]
    fn new_headless_for_test(doc: PartDocument) -> Self {
        let ctrl = DocumentController::new(doc);
        let bvh = MeshBvh::build(&ctrl.mesh, ctrl.mesh_revision);
        let mut camera = OrbitCamera::default();
        Self::frame_camera_for_doc(&mut camera, &ctrl);
        let last_published_mesh_rev = ctrl.mesh_revision;
        let mut workspaces = EngineeringWorkspaces::default();
        workspaces.drawing.drawing_cfg = fresh_drawing_doc_for_part(&ctrl.doc);
        let mut dimxpert = DimXpertState::default();
        dimxpert.sync_from_part_doc(&ctrl.doc);
        let last_published_asm_rev = workspaces.assembly.revision;
        let last_motion_asm_doc_gen = workspaces.assembly.doc_generation();
        let start_plane_pick = ctrl.doc.features.is_empty();
        Self {
            ctrl,
            camera,
            bvh,
            selection: SelectionEngine::default(),
            section: SectionViewManager::default(),
            display_mode: DisplayMode::ShadedWithEdges,
            show_mesh_wireframe: false,
            show_grid: true,
            show_planes: true,
            show_plane_labels: true,
            show_cosmetic_threads: true,
            appearance_override_rgb: None,
            appearance_override_pbr: None,
            hover_plane: None,
            selected_plane: None,
            awaiting_sketch_plane: start_plane_pick,
            editing_sketch_plane_for: None,
            pending_sketch_tool: None,
            banner_hover_plane: None,
            plane_cycle_idx: 0,
            new_view_name: String::new(),
            ribbon_tab: if start_plane_pick {
                RibbonTab::Sketch
            } else {
                RibbonTab::Features
            },
            center_mode: CenterMode::Viewport3D,
            panels: PanelVisibility::default(),
            cursor_world_pos: None,
            active_sketch_id: None,
            active_sketch_is_new: false,
            tool: ViewportTool::Select,
            tree_state: FeatureManagerState::default(),
            config_state: ConfigManagerState::default(),
            dimxpert,
            task_pane: TaskPaneState::default(),
            mouse_gesture: MouseGestureState::default(),
            pending_cmd: None,
            last_pending_active: false,
            workspaces,
            marquee_mode_active: false,
            marquee_start: None,
            marquee_current: None,
            right_drag_accum: 0.0,
            measure_picks: Vec::new(),
            worker: BackgroundWorker::default(),
            fem_job_generation: 0,
            in_flight_fem_job: None,
            last_fem_identity_key: None,
            cached_fem_binding: None,
            last_fem_sync_watermark: (
                last_published_mesh_rev,
                hainbuch_core::MaterialKind::AlloySteel42CrMo4,
                false,
            ),
            drawing_job_generation: 0,
            in_flight_drawing_job: None,
            last_drawing_identity_sha256: None,
            evidence_job_generation: 0,
            in_flight_evidence_job: None,
            last_evidence_identity_sha256: None,
            workholding_job_generation: 0,
            in_flight_workholding_job: None,
            last_workholding_identity_sha256: None,
            in_flight_motion_job: None,
            last_motion_asm_doc_gen,
            last_motion_asm_revision: last_published_asm_rev,
            live_sync: LiveSyncBridge::noop_for_test(),
            last_published_mesh_rev,
            last_published_asm_rev,
            last_asm_publish_at: None,
            show_mass_modal: false,
            mass_dialog_state: MassPropsDialogState::default(),
            show_profiler_modal: false,
            show_featureworks_modal: false,
            visual_diff: None,
            visual_diff_rev_counter: 1_000_000,
            visual_diff_mesh_rev: 0,
            triad_dragging_refpoint: false,
            featureworks_report: None,
            show_library_modal: false,
            show_view_popup: false,
            show_shortcuts_modal: false,
            command_palette: CommandPaletteState::default(),
            applied_theme_mode: ThemeMode::Light,
            show_about_modal: false,
            show_recovery_prompt: false,
            show_unsaved_close_confirm: false,
            allow_close_without_save: false,
            active_project_temp_dir: None,
            retired_project_temp_dirs: Vec::new(),
            project_open_notice: None,
            status_toast: String::new(),
            gpu_backend_name: "headless-test".to_string(),
        }
    }

    fn temp_dir_is_referenced(&self, dir: &std::path::Path) -> bool {
        part_doc_references_dir(&self.ctrl.doc, dir)
            || assembly_doc_references_dir(&self.workspaces.assembly.assembly, dir)
    }

    fn cleanup_project_temp_dir(&mut self) {
        if let Some(dir) = self.active_project_temp_dir.as_ref() {
            if !self.temp_dir_is_referenced(dir) {
                if let Some(removed) = self.active_project_temp_dir.take() {
                    let _ = std::fs::remove_dir_all(removed);
                }
            }
        }
        let part_doc = &self.ctrl.doc;
        let asm_doc = &self.workspaces.assembly.assembly;
        self.retired_project_temp_dirs.retain(|dir| {
            if part_doc_references_dir(part_doc, dir) || assembly_doc_references_dir(asm_doc, dir) {
                true
            } else {
                let _ = std::fs::remove_dir_all(dir);
                false
            }
        });
    }

    fn force_cleanup_all_project_temp_dirs(&mut self) {
        if let Some(dir) = self.active_project_temp_dir.take() {
            let _ = std::fs::remove_dir_all(dir);
        }
        for dir in self.retired_project_temp_dirs.drain(..) {
            let _ = std::fs::remove_dir_all(dir);
        }
    }

    fn set_project_temp_dir(&mut self, dir: std::path::PathBuf) {
        if let Some(prev) = self.active_project_temp_dir.take() {
            if self.temp_dir_is_referenced(&prev) {
                self.retired_project_temp_dirs.push(prev);
            } else {
                let _ = std::fs::remove_dir_all(prev);
            }
        }
        let part_doc = &self.ctrl.doc;
        let asm_doc = &self.workspaces.assembly.assembly;
        self.retired_project_temp_dirs.retain(|d| {
            if part_doc_references_dir(part_doc, d) || assembly_doc_references_dir(asm_doc, d) {
                true
            } else {
                let _ = std::fs::remove_dir_all(d);
                false
            }
        });
        self.active_project_temp_dir = Some(dir);
    }

    fn clear_analysis_overlays_keep_temp_dir(&mut self) {
        self.fem_job_generation = self.fem_job_generation.wrapping_add(1).max(1);
        self.in_flight_fem_job = None;
        self.last_fem_identity_key = None;
        self.cached_fem_binding = None;
        self.drawing_job_generation = self.drawing_job_generation.wrapping_add(1).max(1);
        self.in_flight_drawing_job = None;
        self.last_drawing_identity_sha256 = None;
        self.evidence_job_generation = self.evidence_job_generation.wrapping_add(1).max(1);
        self.in_flight_evidence_job = None;
        self.last_evidence_identity_sha256 = None;
        self.workholding_job_generation = self.workholding_job_generation.wrapping_add(1).max(1);
        self.in_flight_workholding_job = None;
        self.last_workholding_identity_sha256 = None;
        let _ = self.workspaces.assembly.bump_motion_generation();
        self.in_flight_motion_job = None;
        self.workspaces.assembly.motion_job_running = false;
        self.worker.cancel_current();
        self.workspaces.fem.clear_results();
        self.workspaces.fem.fem_cfg.fixed_face_ids.clear();
        self.workspaces.fem.fem_cfg.load_face_ids.clear();
        self.workspaces.fem.fem_cfg.fixed_refs.clear();
        self.workspaces.fem.fem_cfg.load_refs.clear();
        self.workspaces.parameters.clear_session_state();
        self.workspaces.metrology.clear_results();
        self.workspaces.calculix_lab.reset_for_new_document();
        self.workspaces.openfoam_lab.reset_for_new_document();
        self.workspaces.optimize.clear_results();
        self.workspaces.cam.clear_results();
        self.workspaces.cam.cam_cfg.fixtures.clear();
        self.workspaces.drawing.drawing_out = None;
        self.workspaces.drawing.last_freshness = None;
        self.workspaces.drawing.last_live_identity = None;
        self.workspaces.drawing.last_export_error = None;
        self.workspaces.drawing.last_export_receipt = None;
        self.workspaces.drawing.last_discarded_stale_job_notice = None;
        self.workspaces.sketch = crate::commands::SketchEditorState::default();
        self.tree_state = FeatureManagerState::default();
        self.dimxpert = DimXpertState::default();
        self.featureworks_report = None;
        self.show_featureworks_modal = false;
        self.visual_diff = None;
        self.task_pane.reset_pdm_state();
        self.section.clear();
        self.cancel_pending_cmd_headless();
        self.measure_picks.clear();
        self.awaiting_sketch_plane = false;
        self.editing_sketch_plane_for = None;
        self.pending_sketch_tool = None;
        self.banner_hover_plane = None;
        self.active_sketch_id = None;
        self.active_sketch_is_new = false;
    }

    fn reset_workspaces_for_standalone_part(&mut self) {
        self.workspaces.drawing = crate::workspaces::drawing::DrawingWorkspaceState::default();
        self.workspaces.drawing.drawing_cfg = fresh_drawing_doc_for_part(&self.ctrl.doc);
        self.workspaces
            .assembly
            .load_assembly(hainbuch_core::assembly::AssemblyDocument::empty(
                "Baugruppe",
            ));
        self.bump_motion_job_generation_and_cancel_if_active(
            "Bewegungsstudie beim Dokumentwechsel zurueckgesetzt.",
        );
        let _ = self.workspaces.assembly.sync_motion_freshness();
        self.last_published_asm_rev = self.workspaces.assembly.revision;
        self.dimxpert = DimXpertState::default();
        self.dimxpert.sync_from_part_doc(&self.ctrl.doc);
        self.sync_drawing_freshness();
    }

    pub(crate) fn sync_pmi_from_part_to_drawing(&mut self) {
        self.workspaces.drawing.drawing_cfg.datum_tags = self.ctrl.doc.pmi_datums.clone();
        self.workspaces.drawing.drawing_cfg.gdt_callouts = self.ctrl.doc.pmi_gdt.clone();
        self.bump_drawing_job_generation_and_cancel_if_active();
        self.sync_drawing_freshness();
        self.dimxpert.sync_from_part_doc(&self.ctrl.doc);
    }

    fn refresh_optimize_snapshot(&mut self) {
        let cfg = &self.workspaces.optimize.balance_cfg;
        match hainbuch_core::optimizer::capture_engineering_snapshot(
            &self.ctrl.doc,
            cfg.rpm,
            cfg.axis,
            cfg.target_grade,
        ) {
            Ok(snap) => {
                self.workspaces.optimize.current_snapshot = Some(snap);
                self.workspaces.optimize.snapshot_mesh_rev = self.ctrl.mesh_revision;
                self.workspaces.optimize.last_error = None;
                self.status_toast = "Bauteil-Optimierer: Engineering-Snapshot aktualisiert".into();
            }
            Err(e) => {
                self.workspaces.optimize.last_error = Some(e.to_string());
                self.status_toast = format!("Snapshot fehlgeschlagen: {e}");
            }
        }
    }

    /// Returns a human-readable summary of all active invalid-sketch diagnostics
    /// (`SketchInconsistent`, `SketchNotConverged`, or `Severity::Error` on an active
    /// `Sketch`/`SketchOnFace` feature) so downstream FEM, Evidence, 2D Drawing, and production
    /// exports fail closed until the sketch is repaired.
    pub(crate) fn active_invalid_sketch_gate_reason(&self) -> Option<String> {
        let mut reasons: Vec<String> = Vec::new();
        for d in &self.ctrl.diagnostics {
            if d.severity != hainbuch_core::eval::Severity::Error {
                continue;
            }
            let is_sketch_error = matches!(
                d.code,
                hainbuch_core::eval::DiagCode::SketchInconsistent
                    | hainbuch_core::eval::DiagCode::SketchNotConverged
            ) || self.ctrl.doc.feature(d.feature_id).is_some_and(|f| {
                matches!(
                    f.kind,
                    FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                )
            });
            if is_sketch_error {
                reasons.push(format!("Skizze #{}: {}", d.feature_id, d.message));
            }
        }
        if reasons.is_empty() {
            None
        } else {
            Some(reasons.join(" | "))
        }
    }

    /// Returns an error summary for a specific sketch feature `sid` when it has any active
    /// `Severity::Error` diagnostic (including solver conflict constraint IDs and residual details).
    fn sketch_error_summary(&self, sid: FeatureId) -> Option<String> {
        let msgs: Vec<String> = self
            .ctrl
            .diagnostics
            .iter()
            .filter(|d| d.feature_id == sid && d.severity == hainbuch_core::eval::Severity::Error)
            .map(|d| d.message.clone())
            .collect();
        if msgs.is_empty() {
            None
        } else {
            Some(msgs.join(" | "))
        }
    }

    /// Unified fail-closed gate for production CAD exports (STEP, STL, IGES, BREP, OBJ, glTF,
    /// 3MF, STEP AP242). Refuses export whenever no valid solid exists, geometry is stale, or any
    /// active sketch is invalid (`Inconsistent`, `NotConverged`, or conflicting `OverDefined`).
    pub(crate) fn export_production_cad_gate(&mut self, format_label: &str) -> Result<(), String> {
        if let Some(reason) = self.active_invalid_sketch_gate_reason() {
            let msg = format!(
                "{format_label}-Export blockiert (fehlerhafte Skizze — keine Datei geschrieben): {reason}"
            );
            self.status_toast = msg.clone();
            return Err(msg);
        }
        if self.ctrl.geometry_stale {
            let msg = format!(
                "{format_label}-Export blockiert (Geometrie veraltet/blockiert — keine Datei geschrieben)"
            );
            self.status_toast = msg.clone();
            return Err(msg);
        }
        if self.ctrl.solid.is_none() {
            let msg =
                format!("{format_label}-Export blockiert: Kein gueltiger 3D-Koerper vorhanden");
            self.status_toast = msg.clone();
            return Err(msg);
        }
        Ok(())
    }

    fn live_fem_binding(&mut self) -> Option<hainbuch_core::fem::FemModelBindingContext> {
        if self.ctrl.solid.is_none()
            || self.ctrl.geometry_stale
            || self.active_invalid_sketch_gate_reason().is_some()
        {
            self.cached_fem_binding = None;
            return None;
        }
        let doc_hash = hainbuch_core::evidence::ContentHash::from_json(&self.ctrl.doc).0;
        if let Some(ref cached) = self.cached_fem_binding {
            if cached.mesh_revision == self.ctrl.mesh_revision
                && cached.doc_name == self.ctrl.doc.name
                && cached.material == self.ctrl.doc.material
                && cached.geometry_stale == self.ctrl.geometry_stale
                && cached.doc_content_sha256 == doc_hash
            {
                return Some(cached.binding.clone());
            }
        }
        let binding = self.ctrl.capture_fem_binding();
        self.cached_fem_binding = binding.as_ref().map(|b| CachedFemBinding {
            mesh_revision: self.ctrl.mesh_revision,
            doc_name: self.ctrl.doc.name.clone(),
            material: self.ctrl.doc.material,
            geometry_stale: self.ctrl.geometry_stale,
            doc_content_sha256: doc_hash,
            binding: b.clone(),
        });
        binding
    }

    fn live_fem_identity(
        &mut self,
    ) -> Option<(
        hainbuch_core::fem::FemModelBindingContext,
        FemWorkspaceIdentity,
    )> {
        self.workspaces.fem.fem_cfg.material = self.ctrl.doc.material;
        let binding = self.live_fem_binding()?;
        let identity = FemWorkspaceIdentity::compute(
            &self.ctrl.doc,
            &binding,
            &self.workspaces.fem.fem_cfg,
            &self.ctrl.mesh,
            &self.ctrl.tnp_registry,
        )
        .ok()?;
        Some((binding, identity))
    }

    fn build_evidence_scenario(
        &self,
    ) -> Result<hainbuch_core::engineering::EngineeringScenario, String> {
        self.workspaces.optimize.build_engineering_scenario()
    }

    fn build_fallback_evidence_scenario_without_oem(
        &self,
    ) -> hainbuch_core::engineering::EngineeringScenario {
        let req = &self.workspaces.optimize.workholding_req;
        hainbuch_core::engineering::EngineeringScenario {
            operating_rpm: req.operating_rpm,
            manufacturer_max_rpm: Some(req.manufacturer_max_rpm),
            manufacturer_spec: None,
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
            ..Default::default()
        }
    }

    fn active_verified_fem_cert_sha256(&self) -> Option<String> {
        if !self.workspaces.fem.freshness.is_current_verified() {
            return None;
        }
        self.workspaces
            .fem
            .fem_out
            .as_ref()
            .and_then(|r| r.integrity.as_ref())
            .map(|c| c.certificate_sha256.clone())
    }

    fn bump_evidence_job_generation_and_cancel_if_active(&mut self) {
        self.evidence_job_generation = self.evidence_job_generation.wrapping_add(1).max(1);
        if self.in_flight_evidence_job.take().is_some() {
            self.worker.cancel_current();
            self.workspaces.optimize.mark_evidence_job_cancelled(
                "Hintergrund-Evidence-Pruefung wegen Aenderung abgebrochen.",
            );
        } else if self.workspaces.optimize.evidence_job_running {
            self.workspaces.optimize.evidence_job_running = false;
        }
    }

    fn bump_workholding_job_generation_and_cancel_if_active(&mut self) {
        self.workholding_job_generation = self.workholding_job_generation.wrapping_add(1).max(1);
        if self.in_flight_workholding_job.take().is_some() {
            self.worker.cancel_current();
            self.workspaces.optimize.mark_workholding_job_cancelled(
                "Hintergrund-Spannmittel-Optimierung wegen Aenderung abgebrochen.",
            );
        } else if self.workspaces.optimize.workholding_job_running {
            self.workspaces.optimize.workholding_job_running = false;
        }
    }

    fn bump_motion_job_generation_and_cancel_if_active(&mut self, notice: &str) {
        let _ = self.workspaces.assembly.bump_motion_generation();
        if self.in_flight_motion_job.take().is_some() {
            self.worker.cancel_current();
            self.workspaces.assembly.mark_motion_study_cancelled(notice);
        } else if self.workspaces.assembly.motion_job_running {
            self.workspaces.assembly.motion_job_running = false;
        }
        self.last_motion_asm_doc_gen = self.workspaces.assembly.doc_generation();
        self.last_motion_asm_revision = self.workspaces.assembly.revision;
    }

    /// Evaluates Frame-0 motion-study freshness against the live assembly & study inputs and
    /// immediately bumps generation + cancels any superseded in-flight motion job on drift.
    pub(crate) fn sync_motion_study_freshness(&mut self) -> bool {
        let drifted = self.workspaces.assembly.sync_motion_freshness();
        let live_identity = self.workspaces.assembly.compute_live_motion_identity();
        let cur_doc_gen = self.workspaces.assembly.doc_generation();
        let cur_rev = self.workspaces.assembly.revision;
        let in_flight_drifted = self.in_flight_motion_job.as_ref().is_some_and(|job| {
            live_identity.as_ref() != Some(&job.identity)
                || job.assembly_name != self.workspaces.assembly.assembly.name
                || job.doc_generation != cur_doc_gen
        });
        let asm_mutated_while_running = self.in_flight_motion_job.is_some()
            && (cur_doc_gen != self.last_motion_asm_doc_gen
                || cur_rev != self.last_motion_asm_revision);
        if in_flight_drifted || asm_mutated_while_running {
            self.bump_motion_job_generation_and_cancel_if_active(
                "Hintergrund-Bewegungsstudie wegen Aenderung an Baugruppe oder Parametern abgebrochen.",
            );
        } else {
            self.last_motion_asm_doc_gen = cur_doc_gen;
            self.last_motion_asm_revision = cur_rev;
        }
        drifted || in_flight_drifted || asm_mutated_while_running
    }

    /// Evaluates live Frame-0 freshness for BOTH the active document's Evidence Graph and the
    /// separate Workholding Optimization report, selectively invalidating ONLY scenario-dependent
    /// graph nodes (preserving `NODE_STRUCTURAL_FEM` `Valid`!) when only scenario/OEM inputs
    /// changed, and immediately bumping generations + cancelling superseded async jobs.
    pub(crate) fn sync_optimize_freshness(
        &mut self,
    ) -> crate::workspaces::optimize::OptimizeFreshnessSummary {
        let fem_cert = self.active_verified_fem_cert_sha256();
        let mut summary = self
            .workspaces
            .optimize
            .evaluate_live_freshness(&self.ctrl, fem_cert.as_deref());

        let ev_sha = summary.live_evidence_identity.combined_sha256.clone();
        let ev_drifted_from_watermark = self
            .last_evidence_identity_sha256
            .as_deref()
            .is_some_and(|prev| prev != ev_sha);
        let ev_drifted_from_in_flight = self
            .in_flight_evidence_job
            .as_ref()
            .is_some_and(|job| job.identity.combined_sha256 != ev_sha);
        if ev_drifted_from_watermark || ev_drifted_from_in_flight {
            self.bump_evidence_job_generation_and_cancel_if_active();
        }
        self.last_evidence_identity_sha256 = Some(ev_sha);

        if summary.evidence_scenario_only_drifted && !summary.evidence_is_fresh {
            let reason = if self.workspaces.optimize.evidence_stale_reasons.is_empty() {
                "Betriebsszenario oder OEM-Spezifikation geaendert".to_string()
            } else {
                self.workspaces.optimize.evidence_stale_reasons.join(" | ")
            };
            if let Some(ref mut graph) = self.workspaces.optimize.evidence_graph {
                let needs_scenario_invalidation = graph.scenario_sha256
                    != summary.live_evidence_identity.scenario_sha256
                    || graph.release_allowed
                    || graph
                        .nodes
                        .get(hainbuch_core::evidence::NODE_CLAMPING)
                        .is_some_and(|n| {
                            n.status != hainbuch_core::evidence::EvidenceStatus::Stale
                        });
                if needs_scenario_invalidation {
                    let _ = graph.invalidate_scenario_dependent_nodes(&reason);
                    self.workspaces.optimize.last_refresh_summary = Some(format!(
                        "STALE (Szenario/OEM geaendert, NODE_STRUCTURAL_FEM erhalten): {reason}"
                    ));
                }
            }
            summary = self
                .workspaces
                .optimize
                .evaluate_live_freshness(&self.ctrl, fem_cert.as_deref());
        }

        let wh_sha = summary.live_workholding_identity.combined_sha256.clone();
        let wh_drifted_from_watermark = self
            .last_workholding_identity_sha256
            .as_deref()
            .is_some_and(|prev| prev != wh_sha);
        let wh_drifted_from_in_flight = self
            .in_flight_workholding_job
            .as_ref()
            .is_some_and(|job| job.identity.combined_sha256 != wh_sha);
        if wh_drifted_from_watermark || wh_drifted_from_in_flight {
            self.bump_workholding_job_generation_and_cancel_if_active();
        }
        self.last_workholding_identity_sha256 = Some(wh_sha);
        summary
    }

    fn build_live_rebuild_output(&mut self) -> hainbuch_core::eval::RebuildOutput {
        let deflection = self.ctrl.mesh_quality_preset.deflection_mm();
        self.ctrl
            .doc
            .rebuild_incremental(&mut self.ctrl.rebuild_cache, deflection)
    }

    fn attach_active_fem_to_evidence_graph(&mut self) {
        let (Some(fem_res), Some(mut fem_cfg)) = (
            self.workspaces.fem.fem_out.clone(),
            self.workspaces
                .fem
                .solved_cfg
                .clone()
                .or_else(|| Some(self.workspaces.fem.fem_cfg.clone())),
        ) else {
            return;
        };
        if fem_res.status != hainbuch_core::fem::FemStatus::Valid
            || !self.workspaces.fem.freshness.is_current_verified()
        {
            return;
        }
        fem_cfg.material = self.ctrl.doc.material;
        let build = self.build_live_rebuild_output();
        if build.solid.is_none()
            || build.geometry_stale
            || self.active_invalid_sketch_gate_reason().is_some()
        {
            return;
        }
        let (scenario, scenario_err) = match self.build_evidence_scenario() {
            Ok(sc) => (sc, None),
            Err(err) => (
                self.build_fallback_evidence_scenario_without_oem(),
                Some(err),
            ),
        };
        let policy = self.workspaces.optimize.selected_validation_policy();
        let graph = match self.workspaces.optimize.evidence_graph.as_mut() {
            Some(existing) if existing.part_name == self.ctrl.doc.name => {
                // Synchronize root hashes & expected load case before attaching the new revision
                // so prior revisions stay safely archived in `structural_fem_ledger`.
                let _ = existing.sync_fem_evidence_for_live_model(
                    &self.ctrl.doc,
                    &build,
                    Some(&fem_cfg),
                    &scenario,
                    &policy,
                );
                existing
            }
            _ => {
                let fresh = hainbuch_core::evidence::EngineeringEvidenceGraph::build(
                    &self.ctrl.doc,
                    &build,
                    &scenario,
                );
                self.workspaces.optimize.evidence_graph = Some(fresh);
                match self.workspaces.optimize.evidence_graph.as_mut() {
                    Some(g) => g,
                    None => return,
                }
            }
        };
        let attach_ok = match graph.attach_fem_evidence_to_ledger(
            &self.ctrl.doc,
            &build,
            &fem_res,
            &fem_cfg,
            1.5,
        ) {
            Ok(rev_key) => {
                if let Some(ref err) = scenario_err {
                    let _ = graph.invalidate_scenario_dependent_nodes(&format!(
                        "OEM/Szenario unvollstaendig: {err}"
                    ));
                }
                let decision = graph.evaluate_release(&policy);
                self.workspaces.optimize.release_decision = Some(decision);
                let short_rev = &rev_key.model_hash.0[..rev_key.model_hash.0.len().min(12)];
                self.workspaces.optimize.last_refresh_summary = Some(
                    if let Some(ref err) = scenario_err {
                        format!(
                        "FEM-Nachweis fuer Revision {short_rev} verankert (Szenario/OEM STALE: {err})"
                    )
                    } else {
                        format!(
                            "FEM-Nachweis fuer Revision {short_rev} im Evidence Graph verankert"
                        )
                    },
                );
                true
            }
            Err(err) => {
                let decision = graph.evaluate_release(&policy);
                self.workspaces.optimize.release_decision = Some(decision);
                self.workspaces.optimize.last_refresh_summary =
                    Some(format!("FEM-Attach blockiert: {err}"));
                false
            }
        };
        if attach_ok && scenario_err.is_none() {
            let any_stale = self
                .workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .is_some_and(|g| {
                    g.nodes
                        .values()
                        .any(|n| n.status == hainbuch_core::evidence::EvidenceStatus::Stale)
                });
            if !any_stale {
                let fem_cert = self.active_verified_fem_cert_sha256();
                let live_id = self
                    .workspaces
                    .optimize
                    .compute_live_evidence_identity(&self.ctrl, fem_cert.as_deref());
                self.last_evidence_identity_sha256 = Some(live_id.combined_sha256.clone());
                self.workspaces.optimize.evidence_captured_identity = Some(live_id);
            }
        }
        self.sync_optimize_freshness();
    }

    /// Re-evaluates FEM freshness, cancels any superseded in-flight FEM job, hides stale 3D
    /// stress overlays immediately, and synchronizes `evidence_graph` (including automatic
    /// revision-keyed ledger restoration on Undo/Redo and fail-closed `Stale` marking on every
    /// parameter/feature/material/load/BC/mesh-config/cancel mutation).
    fn sync_fem_and_evidence_freshness(&mut self) {
        self.workspaces.fem.fem_cfg.material = self.ctrl.doc.material;
        let invalid_sketch_reason = self.active_invalid_sketch_gate_reason();
        self.last_fem_sync_watermark = (
            self.ctrl.mesh_revision,
            self.ctrl.doc.material,
            self.ctrl.geometry_stale || invalid_sketch_reason.is_some(),
        );
        let live_pair = self.live_fem_identity();
        let live_binding = live_pair.as_ref().map(|(b, _)| b.clone());
        let live_identity = live_pair.as_ref().map(|(_, id)| id.clone());

        // Supersede & cancel any in-flight static FEM job whenever live composite identity drifted!
        let drifted_from_watermark = self
            .last_fem_identity_key
            .as_ref()
            .is_some_and(|prev| live_identity.as_ref() != Some(prev));
        let drifted_from_in_flight = self
            .in_flight_fem_job
            .as_ref()
            .is_some_and(|job| live_identity.as_ref() != Some(&job.identity));
        if drifted_from_watermark || drifted_from_in_flight {
            self.fem_job_generation = self.fem_job_generation.wrapping_add(1).max(1);
            if self.in_flight_fem_job.take().is_some() {
                self.worker.cancel_current();
            }
        }
        self.last_fem_identity_key = live_identity.clone();

        self.workspaces.fem.evaluate_freshness(
            live_identity.as_ref(),
            live_binding.as_ref(),
            &self.ctrl.mesh,
            &self.ctrl.tnp_registry,
            self.ctrl.mesh_revision,
        );
        self.sync_drawing_freshness();

        let has_graph = self.workspaces.optimize.evidence_graph.is_some();
        if !has_graph {
            self.sync_optimize_freshness();
            return;
        }

        let policy = self.workspaces.optimize.selected_validation_policy();
        if self.workspaces.fem.last_job_cancelled {
            if let Some(ref mut graph) = self.workspaces.optimize.evidence_graph {
                graph.invalidate_nodes(&[hainbuch_core::evidence::NODE_STRUCTURAL_FEM]);
                let decision = graph.evaluate_release(&policy);
                self.workspaces.optimize.release_decision = Some(decision);
                self.workspaces.optimize.last_refresh_summary =
                    Some("FEM-Auftrag abgebrochen -> NODE_STRUCTURAL_FEM Stale".into());
            }
            self.workspaces.fem.clear_stress_overlay();
            self.sync_optimize_freshness();
            return;
        }

        if self.ctrl.solid.is_none() || self.ctrl.geometry_stale || invalid_sketch_reason.is_some()
        {
            if let Some(ref mut graph) = self.workspaces.optimize.evidence_graph {
                graph.invalidate_nodes(&[hainbuch_core::evidence::NODE_GEOMETRY]);
                let decision = graph.evaluate_release(&policy);
                self.workspaces.optimize.release_decision = Some(decision);
                self.workspaces.optimize.last_refresh_summary =
                    Some(if let Some(ref reason) = invalid_sketch_reason {
                        format!("Fehlerhafte Skizze ({reason}) -> Evidence Graph Stale")
                    } else {
                        "Geometrie fehlt/veraltet -> Evidence Graph Stale".into()
                    });
            }
            self.workspaces.fem.clear_stress_overlay();
            self.sync_optimize_freshness();
            return;
        }

        let build = self.build_live_rebuild_output();
        let (scenario, scenario_err) = match self.build_evidence_scenario() {
            Ok(sc) => (sc, None),
            Err(err) => (
                self.build_fallback_evidence_scenario_without_oem(),
                Some(err),
            ),
        };
        let mut expected_cfg = self.workspaces.fem.fem_cfg.clone();
        expected_cfg.material = self.ctrl.doc.material;
        let outcome = if let Some(ref mut graph) = self.workspaces.optimize.evidence_graph {
            if graph.part_name == self.ctrl.doc.name {
                let out = graph.sync_fem_evidence_for_live_model(
                    &self.ctrl.doc,
                    &build,
                    Some(&expected_cfg),
                    &scenario,
                    &policy,
                );
                if let Some(ref err) = scenario_err {
                    let _ = graph.invalidate_scenario_dependent_nodes(&format!(
                        "OEM/Szenario unvollstaendig: {err}"
                    ));
                }
                Some(out)
            } else {
                graph.invalidate_nodes(&[hainbuch_core::evidence::NODE_GEOMETRY]);
                let decision = graph.evaluate_release(&policy);
                self.workspaces.optimize.release_decision = Some(decision);
                None
            }
        } else {
            None
        };

        if let Some(outcome) = outcome {
            self.workspaces.optimize.release_decision = Some(outcome.release_decision.clone());
            match outcome.status {
                hainbuch_core::evidence::FemSyncStatus::RestoredFromLedger => {
                    if let (Some(restored_fem), Some(restored_cfg), Some(live_id)) = (
                        outcome.restored_fem_result,
                        outcome.restored_fem_config,
                        live_identity,
                    ) {
                        self.workspaces.fem.apply_verified_result(
                            restored_fem,
                            live_id,
                            restored_cfg,
                        );
                    }
                    let short_rev =
                        &outcome.live_model_hash.0[..outcome.live_model_hash.0.len().min(12)];
                    self.workspaces.optimize.last_refresh_summary = Some(format!(
                        "Revision {short_rev} aus FEM-Revisions-Ledger verifiziert wiederhergestellt"
                    ));
                }
                hainbuch_core::evidence::FemSyncStatus::CurrentVerified => {
                    if let (Some(restored_fem), Some(restored_cfg), Some(live_id)) = (
                        outcome.restored_fem_result,
                        outcome.restored_fem_config,
                        live_identity,
                    ) {
                        if !self.workspaces.fem.freshness.is_current_verified() {
                            self.workspaces.fem.apply_verified_result(
                                restored_fem,
                                live_id,
                                restored_cfg,
                            );
                        }
                    }
                }
                hainbuch_core::evidence::FemSyncStatus::Stale => {
                    self.workspaces.fem.clear_stress_overlay();
                    let reasons: Vec<String> =
                        outcome.stale_reasons.iter().map(|r| r.label_de()).collect();
                    let reason_txt = if reasons.is_empty() {
                        "Modell oder Lastfall geaendert".to_string()
                    } else {
                        reasons.join(" | ")
                    };
                    self.workspaces.optimize.last_refresh_summary =
                        Some(format!("STALE / VERALTET: {reason_txt}"));
                }
                hainbuch_core::evidence::FemSyncStatus::NoFemEvidence => {}
            }
            if scenario_err.is_none()
                && !matches!(
                    outcome.status,
                    hainbuch_core::evidence::FemSyncStatus::Stale
                )
            {
                let graph_clean =
                    self.workspaces
                        .optimize
                        .evidence_graph
                        .as_ref()
                        .is_some_and(|g| {
                            g.part_name == self.ctrl.doc.name
                                && g.verify_certificate_integrity()
                                && !g.nodes.values().any(|n| {
                                    n.status == hainbuch_core::evidence::EvidenceStatus::Stale
                                })
                        });
                if graph_clean {
                    let fem_cert = self.active_verified_fem_cert_sha256();
                    let live_ev_id = self
                        .workspaces
                        .optimize
                        .compute_live_evidence_identity(&self.ctrl, fem_cert.as_deref());
                    self.last_evidence_identity_sha256 = Some(live_ev_id.combined_sha256.clone());
                    self.workspaces.optimize.evidence_captured_identity = Some(live_ev_id);
                }
            }
        }
        self.sync_optimize_freshness();
    }

    /// Submits a background static 3D FEM job stamped with a monotonic `fem_job_generation`,
    /// immutable composite [`FemWorkspaceIdentity`], and captured [`FemConfig`]. Fails closed
    /// without spawning a worker if no valid current 3D solid or live identity exists.
    fn submit_async_fem_analysis(&mut self) -> Result<u64, String> {
        if let Some(reason) = self.active_invalid_sketch_gate_reason() {
            let msg = format!("3D-FEM blockiert (fehlerhafte Skizze): {reason}");
            self.status_toast = format!("FEM-Startfehler: {msg}");
            return Err(msg);
        }
        if self.ctrl.solid.is_none() || self.ctrl.geometry_stale {
            let msg = "Kein gueltiger aktueller 3D-Koerper fuer 3D-FEM vorhanden".to_string();
            self.status_toast = format!("FEM-Startfehler: {msg}");
            return Err(msg);
        }
        self.workspaces.fem.fem_cfg.material = self.ctrl.doc.material;
        let Some((_, captured_id)) = self.live_fem_identity() else {
            let msg = "Live-FEM-Identitaet konnte nicht berechnet werden".to_string();
            self.status_toast = format!("FEM-Startfehler: {msg}");
            return Err(msg);
        };
        let bound_snapshot = self.ctrl.capture_fem_snapshot();
        let job_cfg = self.workspaces.fem.fem_cfg.clone();
        let Some(ref solid) = self.ctrl.solid else {
            let msg = "Kein gueltiger 3D-Koerper fuer 3D-FEM vorhanden".to_string();
            self.status_toast = format!("FEM-Startfehler: {msg}");
            return Err(msg);
        };
        let next_gen = self.fem_job_generation.wrapping_add(1).max(1);
        match self.worker.submit_fem_analysis(
            self.ctrl.doc.name.clone(),
            self.ctrl.mesh_revision,
            next_gen,
            captured_id.clone(),
            solid,
            std::sync::Arc::clone(&self.ctrl.mesh),
            self.ctrl.mass_props,
            job_cfg.clone(),
            Some(self.ctrl.tnp_registry.clone()),
            bound_snapshot,
        ) {
            Ok(()) => {
                self.workspaces.fem.last_job_cancelled = false;
                self.fem_job_generation = next_gen;
                self.last_fem_identity_key = Some(captured_id.clone());
                self.in_flight_fem_job = Some(InFlightFemJob {
                    generation: next_gen,
                    identity: captured_id,
                    cfg: job_cfg,
                });
                self.status_toast =
                    format!("3D-FEM-Analyse (Gen #{next_gen}) im Hintergrund gestartet...");
                Ok(next_gen)
            }
            Err(e) => {
                self.status_toast = format!("FEM-Startfehler: {e}");
                Err(e)
            }
        }
    }

    /// Gate 3 independent verifier: validates that `job_cfg` matches the LIVE workspace
    /// `self.workspaces.fem.fem_cfg` (with live material), `res.verify_integrity()` passes, AND
    /// `res.verify_model_binding(...)` binds cleanly against the LIVE `live_bind` + LIVE config
    /// (never trusting a stale `job_cfg`!).
    fn verify_fem_result_against_live_config(
        &self,
        live_bind: &hainbuch_core::fem::FemModelBindingContext,
        job_cfg: &hainbuch_core::fem::FemConfig,
        res: &hainbuch_core::fem::FemResult,
    ) -> bool {
        let mut live_effective_cfg = self.workspaces.fem.fem_cfg.clone();
        live_effective_cfg.material = self.ctrl.doc.material;
        if !fem_configs_equivalent(job_cfg, &live_effective_cfg) {
            return false;
        }
        if !res.verify_integrity() {
            return false;
        }
        res.verify_model_binding(
            live_bind,
            &live_effective_cfg,
            &self.ctrl.mesh,
            Some(&self.ctrl.tnp_registry),
        )
        .is_ok()
    }

    /// Polled-result entry point for stamped [`BackgroundResult::FemAnalysis`] messages.
    /// Protects any active newer `in_flight_fem_job`: ONLY clears `self.in_flight_fem_job` when
    /// the arriving `job_generation` matches the tracked in-flight job's generation!
    fn handle_polled_fem_analysis_result(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity: FemWorkspaceIdentity,
        job_cfg: hainbuch_core::fem::FemConfig,
        res: hainbuch_core::fem::FemResult,
    ) -> bool {
        if self
            .in_flight_fem_job
            .as_ref()
            .is_some_and(|job| job.generation == job_generation)
        {
            if let Some(tracked) = self.in_flight_fem_job.take() {
                if tracked.identity != captured_identity
                    || !fem_configs_equivalent(&tracked.cfg, &job_cfg)
                {
                    let notice =
                        "Veraltetes FEM-Ergebnis verworfen (In-Flight-Job-Identitaet/Lastfall-Mismatch)."
                            .to_string();
                    self.workspaces.fem.last_discarded_stale_job_notice = Some(notice.clone());
                    self.status_toast = notice;
                    return false;
                }
            }
        }
        if doc_name != self.ctrl.doc.name || mesh_revision != self.ctrl.mesh_revision {
            let notice = format!(
                "Veraltetes FEM-Ergebnis (Job-Gen #{job_generation}, '{doc_name}' rev {mesh_revision} != '{}' rev {}) verworfen (Bauteil zwischenzeitlich geaendert).",
                self.ctrl.doc.name, self.ctrl.mesh_revision
            );
            self.workspaces.fem.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        self.deliver_fem_analysis_result(job_generation, Some(captured_identity), job_cfg, res)
    }

    /// Fail-closed delivery gate for completed static FEM jobs (3 independent fail-closed gates:
    /// 1. monotonic job generation,
    /// 2. mandatory non-`None` live composite `FemWorkspaceIdentity` match,
    /// 3. full Schema v3 cryptographic integrity + LIVE `fem_cfg` / model / BC binding).
    ///
    /// Returns `true` ONLY if accepted and installed as current.
    fn deliver_fem_analysis_result(
        &mut self,
        job_generation: u64,
        job_identity: Option<FemWorkspaceIdentity>,
        job_cfg: hainbuch_core::fem::FemConfig,
        res: hainbuch_core::fem::FemResult,
    ) -> bool {
        // Gate 1: Monotonic job generation (fail-closed)
        if job_generation != self.fem_job_generation {
            let notice = format!(
                "Veraltetes FEM-Ergebnis (Job-Gen #{job_generation} != #{}) verworfen (ueberholt).",
                self.fem_job_generation
            );
            self.workspaces.fem.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        let Some((live_bind, live_id)) = self.live_fem_identity() else {
            let notice =
                "FEM-Ergebnis verworfen (kein gueltiger aktueller 3D-Solid / Modellbindung)."
                    .to_string();
            self.workspaces.fem.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        };
        // Gate 2: Mandatory captured composite identity match (NO `None` fail-open!)
        let Some(jid) = job_identity else {
            let notice =
                "Veraltetes FEM-Ergebnis verworfen (fehlende Job-Identitaet / Fail-Closed)."
                    .to_string();
            self.workspaces.fem.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        };
        if jid != live_id {
            let notice =
                "Veraltetes FEM-Ergebnis verworfen (Modell, Werkstoff, Lastfall oder Netzkonfiguration zwischenzeitlich geaendert)."
                    .to_string();
            self.workspaces.fem.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        // Gate 3: Independent LIVE config + Schema v3 cryptographic integrity & model/BC binding
        if !self.verify_fem_result_against_live_config(&live_bind, &job_cfg, &res) {
            let notice =
                "FEM-Ergebnis verworfen (Integritaets- oder Live-Modell-/Lastfall-Bindungs-Mismatch)."
                    .to_string();
            self.workspaces.fem.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        let mut live_effective_cfg = self.workspaces.fem.fem_cfg.clone();
        live_effective_cfg.material = self.ctrl.doc.material;
        let ok = res.status == hainbuch_core::fem::FemStatus::Valid;
        self.last_fem_identity_key = Some(live_id.clone());
        self.workspaces
            .fem
            .apply_verified_result(res, live_id, live_effective_cfg);
        if ok {
            self.attach_active_fem_to_evidence_graph();
        }
        self.status_toast = if ok {
            "3D-FEM-Analyse abgeschlossen (Schema v3 modellgebunden, 3D-Heatmap & Evidence Graph aktiv)"
                .into()
        } else {
            "3D-FEM-Analyse mit Fehler/Warnung beendet".into()
        };
        ok
    }

    fn effective_drawing_cfg_for_identity(&self) -> hainbuch_core::drawing::DrawingDocument {
        let mut cfg = self.workspaces.drawing.drawing_cfg.clone();
        if cfg.title.trim().is_empty() {
            cfg.title = self.ctrl.doc.name.clone();
        }
        cfg.datum_tags = self.ctrl.doc.pmi_datums.clone();
        cfg.gdt_callouts = self.ctrl.doc.pmi_gdt.clone();
        cfg
    }

    /// Computes the authoritative live composite [`DrawingStateIdentity`] for the active Desktop
    /// part document, B-Rep solid, mesh, mass properties, PMI, BOM, and drawing configuration.
    /// Returns `None` when no valid current 3D solid is available.
    pub(crate) fn live_drawing_identity(
        &self,
    ) -> Option<hainbuch_core::drawing::DrawingStateIdentity> {
        if self.ctrl.solid.is_none()
            || self.ctrl.geometry_stale
            || self.active_invalid_sketch_gate_reason().is_some()
        {
            return None;
        }
        let cfg = self.effective_drawing_cfg_for_identity();
        Some(hainbuch_core::drawing::compute_drawing_state_identity(
            &self.ctrl.doc,
            self.ctrl.solid.as_ref(),
            &self.ctrl.mesh,
            &self.ctrl.mass_props,
            self.ctrl.mass_grams,
            &cfg,
        ))
    }

    fn bump_drawing_job_generation_and_cancel_if_active(&mut self) {
        self.drawing_job_generation = self.drawing_job_generation.wrapping_add(1).max(1);
        if self.in_flight_drawing_job.take().is_some() {
            self.worker.cancel_current();
        }
    }

    /// Re-evaluates cached 2D drawing freshness against the live composite `DrawingStateIdentity`
    /// WITHOUT wiping `drawing_out` (preserving deferred stale preview when `auto_update_3d == false`),
    /// and bumps `drawing_job_generation` + cancels any superseded in-flight async HLR job whenever
    /// any identity component (geometry, B-Rep, material, title/rev/sheet/config, PMI, BOM, approval) drifts.
    pub(crate) fn sync_drawing_freshness(&mut self) {
        self.workspaces.drawing.drawing_cfg.datum_tags = self.ctrl.doc.pmi_datums.clone();
        self.workspaces.drawing.drawing_cfg.gdt_callouts = self.ctrl.doc.pmi_gdt.clone();
        let live_id = self.live_drawing_identity();
        let live_sha = live_id
            .as_ref()
            .map(|id| id.combined_identity_sha256.clone());
        let drifted_from_watermark = live_sha != self.last_drawing_identity_sha256;
        let drifted_from_in_flight = self
            .in_flight_drawing_job
            .as_ref()
            .is_some_and(|job| live_id.as_ref() != Some(&job.identity));
        if drifted_from_watermark || drifted_from_in_flight {
            self.last_drawing_identity_sha256 = live_sha;
            self.bump_drawing_job_generation_and_cancel_if_active();
        }
        self.workspaces.drawing.last_live_identity = live_id.clone();
        self.workspaces.drawing.last_freshness =
            match (&self.workspaces.drawing.drawing_out, &live_id) {
                (Some(drw), Some(id)) => {
                    Some(hainbuch_core::drawing::evaluate_drawing_freshness(drw, id))
                }
                _ => None,
            };
    }

    /// Submits a background OCCT HLR drawing generation job stamped with a monotonic
    /// `drawing_job_generation` token and the exact captured composite `DrawingStateIdentity`.
    pub(crate) fn submit_async_drawing_hlr(&mut self) -> Result<u64, String> {
        if let Some(reason) = self.active_invalid_sketch_gate_reason() {
            let msg = format!("2D-Zeichnung (HLR) blockiert (fehlerhafte Skizze): {reason}");
            self.status_toast = format!("Async-HLR Fehler: {msg}");
            return Err(msg);
        }
        if self.ctrl.solid.is_none() || self.ctrl.geometry_stale {
            let msg = "Kein gueltiger aktueller 3D-Koerper fuer Async-HLR vorhanden".to_string();
            self.status_toast = format!("Async-HLR Fehler: {msg}");
            return Err(msg);
        }
        if self.workspaces.drawing.drawing_cfg.title.trim().is_empty() {
            self.workspaces.drawing.drawing_cfg.title = self.ctrl.doc.name.clone();
        }
        self.workspaces.drawing.drawing_cfg.datum_tags = self.ctrl.doc.pmi_datums.clone();
        self.workspaces.drawing.drawing_cfg.gdt_callouts = self.ctrl.doc.pmi_gdt.clone();
        let Some(captured_id) = self.live_drawing_identity() else {
            let msg = "Live-Zeichnungsidentitaet konnte nicht berechnet werden".to_string();
            self.status_toast = format!("Async-HLR Fehler: {msg}");
            return Err(msg);
        };
        let Some(ref solid) = self.ctrl.solid else {
            let msg = "Kein gueltiger 3D-Koerper fuer Async-HLR vorhanden".to_string();
            self.status_toast = format!("Async-HLR Fehler: {msg}");
            return Err(msg);
        };
        let next_gen = self.drawing_job_generation.wrapping_add(1).max(1);
        let cfg = self.workspaces.drawing.drawing_cfg.clone();
        match self.worker.submit_drawing_generation(
            self.ctrl.doc.clone(),
            self.ctrl.mesh_revision,
            next_gen,
            captured_id.clone(),
            solid,
            std::sync::Arc::clone(&self.ctrl.mesh),
            self.ctrl.mass_props,
            self.ctrl.mass_grams,
            cfg,
            Some(self.ctrl.tnp_registry.clone()),
        ) {
            Ok(()) => {
                self.drawing_job_generation = next_gen;
                self.last_drawing_identity_sha256 =
                    Some(captured_id.combined_identity_sha256.clone());
                self.in_flight_drawing_job = Some(InFlightDrawingJob {
                    generation: next_gen,
                    identity: captured_id,
                });
                self.status_toast =
                    format!("2D-Zeichnung (OCCT HLR, Gen #{next_gen}) im Hintergrund gestartet...");
                Ok(next_gen)
            }
            Err(e) => {
                self.status_toast = format!("Async-HLR Fehler: {e}");
                Err(e)
            }
        }
    }

    /// Fail-closed delivery gate for completed async HLR drawing jobs.
    /// Accepts and installs `output` ONLY when:
    /// 1. `job_generation == self.drawing_job_generation`,
    /// 2. `doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision`,
    /// 3. `captured_identity == live_drawing_identity`, AND
    /// 4. `evaluate_drawing_freshness(&output, &live_id).is_current`.
    ///
    /// Late or superseded results are rejected with an explicit notice and NEVER overwrite newer state.
    pub(crate) fn deliver_drawing_generation_result(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity: hainbuch_core::drawing::DrawingStateIdentity,
        output: hainbuch_core::drawing::DrawingOutput,
    ) -> bool {
        if self
            .in_flight_drawing_job
            .as_ref()
            .is_some_and(|job| job.generation == job_generation)
        {
            self.in_flight_drawing_job = None;
        }
        if job_generation != self.drawing_job_generation {
            let notice = format!(
                "Veraltetes HLR-Zeichnungsergebnis (Job-Gen #{job_generation} != #{}) verworfen (ueberholt).",
                self.drawing_job_generation
            );
            self.workspaces.drawing.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        if doc_name != self.ctrl.doc.name || mesh_revision != self.ctrl.mesh_revision {
            let notice = format!(
                "Veraltetes HLR-Zeichnungsergebnis ('{doc_name}' rev {mesh_revision} != '{}' rev {}) verworfen.",
                self.ctrl.doc.name, self.ctrl.mesh_revision
            );
            self.workspaces.drawing.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        let Some(live_id) = self.live_drawing_identity() else {
            let notice = "HLR-Zeichnungsergebnis verworfen (kein gueltiger aktueller 3D-Koerper)."
                .to_string();
            self.workspaces.drawing.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        };
        if captured_identity != live_id {
            let notice = format!(
                "Veraltetes HLR-Zeichnungsergebnis verworfen (Identitaet {} != live {}: Modell, Konfiguration, PMI oder Dokument geaendert).",
                captured_identity.short_id(),
                live_id.short_id()
            );
            self.workspaces.drawing.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        let freshness = hainbuch_core::drawing::evaluate_drawing_freshness(&output, &live_id);
        if !freshness.is_current {
            let notice = format!(
                "HLR-Zeichnungsergebnis verworfen (Aktualitaetspruefung fehlgeschlagen: {}).",
                freshness.summary_de
            );
            self.workspaces.drawing.last_discarded_stale_job_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        self.workspaces.drawing.drawing_out = Some(output);
        self.workspaces.drawing.last_mesh_revision = mesh_revision;
        self.workspaces.drawing.last_live_identity = Some(live_id.clone());
        self.workspaces.drawing.last_freshness = Some(freshness);
        self.workspaces.drawing.last_discarded_stale_job_notice = None;
        self.workspaces.drawing.last_export_error = None;
        self.status_toast = format!(
            "2D-Zeichnung (OCCT HLR) im Hintergrund aktualisiert (ID: {})",
            live_id.short_id()
        );
        true
    }

    /// Unified testable atomic drawing export path used by BOTH Desktop UI file-dialog handlers
    /// and headless multi-frame egui tests.
    ///
    /// - `DrawingExportPolicy::CurrentOnly` + `auto_regen_if_stale == false`: refuses stale or
    ///   missing drawings fail-closed BEFORE touching `path`.
    /// - `DrawingExportPolicy::CurrentOnly` + `auto_regen_if_stale == true`: synchronously
    ///   regenerates against the live 3D solid, verifies `is_exportable_regular == true`, and
    ///   atomically writes the current file via [`hainbuch_core::drawing::export_drawing_file_atomic`].
    /// - `DrawingExportPolicy::ExplicitStaleDraft`: explicit non-production opt-in writing the
    ///   cached preview with an unmistakable stale-draft watermark banner.
    pub(crate) fn export_drawing_to_path(
        &mut self,
        format: hainbuch_core::drawing::DrawingExportFormat,
        policy: hainbuch_core::drawing::DrawingExportPolicy,
        auto_regen_if_stale: bool,
        path: &std::path::Path,
    ) -> Result<hainbuch_core::drawing::DrawingExportReceipt, String> {
        use hainbuch_core::drawing::{
            evaluate_drawing_freshness, export_drawing_file_atomic, DrawingExportPolicy,
        };

        if self.workspaces.drawing.drawing_cfg.title.trim().is_empty() {
            self.workspaces.drawing.drawing_cfg.title = self.ctrl.doc.name.clone();
        }
        self.workspaces.drawing.drawing_cfg.datum_tags = self.ctrl.doc.pmi_datums.clone();
        self.workspaces.drawing.drawing_cfg.gdt_callouts = self.ctrl.doc.pmi_gdt.clone();

        if let Some(reason) = self.active_invalid_sketch_gate_reason() {
            let msg = format!(
                "{}-Export blockiert (fehlerhafte Skizze — keine Datei geschrieben): {reason}",
                format.label()
            );
            self.workspaces.drawing.last_export_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }

        let Some(mut live_id) = self.live_drawing_identity() else {
            let msg = format!(
                "{}-Export blockiert: Kein gueltiger aktueller 3D-Koerper vorhanden",
                format.label()
            );
            self.workspaces.drawing.last_export_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        };

        if policy == DrawingExportPolicy::CurrentOnly {
            let currently_exportable = self
                .workspaces
                .drawing
                .drawing_out
                .as_ref()
                .is_some_and(|drw| evaluate_drawing_freshness(drw, &live_id).is_exportable_regular);
            if !currently_exportable && auto_regen_if_stale {
                let rep = regenerate_drawing_for_state(
                    &mut self.workspaces.drawing,
                    &self.ctrl.doc,
                    self.ctrl.solid.as_ref(),
                    &self.ctrl.mesh,
                    self.ctrl.mesh_revision,
                    &self.ctrl.mass_props,
                    self.ctrl.mass_grams,
                    Some(&self.ctrl.tnp_registry),
                )
                .map_err(|e| {
                    let msg = format!(
                        "Aktualisieren vor {}-Export fehlgeschlagen: {e}",
                        format.label()
                    );
                    self.workspaces.drawing.last_export_error = Some(msg.clone());
                    self.status_toast = msg.clone();
                    msg
                })?;
                self.bump_drawing_job_generation_and_cancel_if_active();
                if let Some(updated_id) = self.live_drawing_identity() {
                    self.last_drawing_identity_sha256 =
                        Some(updated_id.combined_identity_sha256.clone());
                    live_id = updated_id;
                }
                if !rep.is_exportable_regular {
                    let msg = format!(
                        "{}-Export nach Aktualisierung blockiert: {}",
                        format.label(),
                        rep.summary_de
                    );
                    self.workspaces.drawing.last_export_error = Some(msg.clone());
                    self.status_toast = msg.clone();
                    return Err(msg);
                }
            }
        }

        let Some(ref drw) = self.workspaces.drawing.drawing_out else {
            let msg = format!(
                "{}-Export blockiert: Keine abgeleitete 2D-Zeichnung vorhanden",
                format.label()
            );
            self.workspaces.drawing.last_export_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        };

        let freshness = evaluate_drawing_freshness(drw, &live_id);
        self.workspaces.drawing.last_live_identity = Some(live_id.clone());
        self.workspaces.drawing.last_freshness = Some(freshness.clone());

        if policy == DrawingExportPolicy::CurrentOnly && !freshness.is_exportable_regular {
            let msg = format!(
                "{}-Export blockiert (VERALTET / STALE — keine Datei geschrieben): {}",
                format.label(),
                freshness.summary_de
            );
            self.workspaces.drawing.last_export_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }

        match export_drawing_file_atomic(drw, &live_id, format, policy, path) {
            Ok(receipt) => {
                self.workspaces.drawing.last_export_error = None;
                self.workspaces.drawing.last_export_receipt = Some(receipt.clone());
                let short_sha = &receipt.sha256[..receipt.sha256.len().min(12)];
                self.status_toast = if receipt.is_stale_draft {
                    format!(
                        "{} (VERALTETER ENTWURF mit Wasserzeichen, {} Bytes, SHA:{}) exportiert: {}",
                        format.label(),
                        receipt.bytes_written,
                        short_sha,
                        path.display()
                    )
                } else {
                    format!(
                        "{} atomar exportiert ({} Bytes, SHA:{}): {}",
                        format.label(),
                        receipt.bytes_written,
                        short_sha,
                        path.display()
                    )
                };
                Ok(receipt)
            }
            Err(err) => {
                let msg = format!("{}-Export fehlgeschlagen: {err}", format.label());
                self.workspaces.drawing.last_export_error = Some(msg.clone());
                self.status_toast = msg.clone();
                Err(msg)
            }
        }
    }

    fn show_drawing_panel(&mut self, ctx: &egui::Context) {
        let pre_pmi_snap = self.ctrl.doc.clone();
        self.workspaces.drawing.drawing_cfg.datum_tags = self.ctrl.doc.pmi_datums.clone();
        self.workspaces.drawing.drawing_cfg.gdt_callouts = self.ctrl.doc.pmi_gdt.clone();
        let mut outcome = crate::workspaces::drawing::DrawingUiOutcome::default();
        let effective_geom_stale =
            self.ctrl.geometry_stale || self.active_invalid_sketch_gate_reason().is_some();
        egui::CentralPanel::default().show(ctx, |ui| {
            outcome = crate::workspaces::drawing::ui_drawing(
                &mut self.workspaces.drawing,
                ui,
                &self.ctrl.doc,
                self.ctrl.solid.as_ref(),
                effective_geom_stale,
                &self.ctrl.mesh,
                self.ctrl.mesh_revision,
                &self.ctrl.mass_props,
                self.ctrl.mass_grams,
                Some(&self.ctrl.tnp_registry),
                self.worker.is_busy(),
                self.worker.active_label(),
                &mut self.status_toast,
            );
        });
        if outcome.pmi_mutated {
            self.ctrl.doc.pmi_datums = self.workspaces.drawing.drawing_cfg.datum_tags.clone();
            self.ctrl.doc.pmi_gdt = self.workspaces.drawing.drawing_cfg.gdt_callouts.clone();
            self.ctrl
                .push_undo_snapshot_labeled(pre_pmi_snap, "2D-Zeichnung PMI/GD&T");
            self.dimxpert.sync_from_part_doc(&self.ctrl.doc);
        }
        if outcome.regenerated {
            self.bump_drawing_job_generation_and_cancel_if_active();
        }
        if outcome.cfg_mutated || outcome.pmi_mutated || outcome.regenerated {
            self.sync_drawing_freshness();
        }
        match outcome.action {
            DrawingUiAction::None => {}
            DrawingUiAction::TriggerAsyncHlr => {
                let _ = self.submit_async_drawing_hlr();
            }
            DrawingUiAction::CancelAsyncWorker => {
                self.bump_drawing_job_generation_and_cancel_if_active();
                self.worker.cancel_current();
            }
            DrawingUiAction::Export {
                format,
                policy,
                auto_regen_if_stale,
            } => {
                let suffix =
                    if policy == hainbuch_core::drawing::DrawingExportPolicy::ExplicitStaleDraft {
                        "_STALE_ENTWURF"
                    } else {
                        ""
                    };
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name(format!(
                        "{}{suffix}.{}",
                        self.ctrl.doc.name,
                        format.extension()
                    ))
                    .add_filter(format.label(), &[format.extension()])
                    .save_file()
                {
                    let _ = self.export_drawing_to_path(format, policy, auto_regen_if_stale, &p);
                }
            }
        }
    }

    fn apply_parameter_action(&mut self, action: ParameterAction) -> bool {
        if action == ParameterAction::None {
            return false;
        }
        let err_param = match &action {
            ParameterAction::CommitExpr { name, .. } => Some(name.clone()),
            _ => None,
        };
        let deflection = self.ctrl.mesh_quality_preset.deflection_mm();
        match crate::workspaces::parameters::validate_and_stage_parameter_action(
            &self.ctrl.doc,
            &self.ctrl.diagnostics,
            self.ctrl.geometry_stale,
            deflection,
            &action,
        ) {
            Ok(None) => {
                self.workspaces.parameters.clear_error();
                false
            }
            Ok(Some(commit)) => {
                let pre_snapshot = self.ctrl.doc.clone();
                self.ctrl
                    .push_undo_snapshot_labeled(pre_snapshot, commit.undo_label);
                self.ctrl.doc = commit.staged_doc;
                if let Some(ref mut cmd) = self.pending_cmd {
                    cmd.invalidate_for_external_change();
                }
                self.ctrl.rebuild();
                self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
                self.sync_pmi_from_part_to_drawing();
                self.workspaces.optimize.force_resync();
                self.workspaces.parameters.clear_error();
                if commit.clear_new_param_comment {
                    self.workspaces.parameters.new_param_comment.clear();
                }
                self.workspaces.parameters.sync_from_doc(&self.ctrl.doc);
                self.sync_fem_and_evidence_freshness();
                self.status_toast = commit.toast_de;
                true
            }
            Err(err_msg) => {
                self.workspaces
                    .parameters
                    .record_validation_error(err_param, err_msg.clone());
                self.status_toast = format!("Parameter-Fehler: {err_msg}");
                false
            }
        }
    }

    fn active_evidence_envelope(
        &self,
    ) -> Option<hainbuch_core::evidence::PersistedEvidenceEnvelope> {
        self.workspaces
            .optimize
            .evidence_graph
            .as_ref()
            .filter(|g| g.part_name == self.ctrl.doc.name)
            .map(|g| g.to_persisted_envelope())
    }

    fn save_hcad_to_path(&mut self, path: &std::path::Path) -> Result<(), String> {
        let envelope = self.active_evidence_envelope();
        match self
            .ctrl
            .doc
            .save_to_file_with_evidence(path, envelope.as_ref())
        {
            Ok(()) => {
                self.ctrl.commit_transaction();
                self.ctrl.current_file = Some(path.to_path_buf());
                self.ctrl.dirty = false;
                autosave::clear_autosave();
                self.project_open_notice = None;
                self.status_toast = format!("Gespeichert: {}", path.display());
                Ok(())
            }
            Err(e) => {
                let msg = format!("Speicherfehler: {e}");
                self.project_open_notice = Some(ProjectOpenNotice {
                    kind: ProjectOpenNoticeKind::IntegrityOrOpenError,
                    title: "Speichern fehlgeschlagen (.hcad)".into(),
                    detail: format!(
                        "'{}' konnte nicht sicher gespeichert werden (aktuelles Dokument bleibt unveraendert): {e}",
                        path.display()
                    ),
                    recovered_from: None,
                    cleaned_temp_count: 0,
                });
                self.status_toast = msg.clone();
                Err(msg)
            }
        }
    }

    fn save_hcproj_to_path(
        &mut self,
        path: &std::path::Path,
    ) -> Result<hainbuch_core::project::ProjectManifest, String> {
        let mut drawing_cfg = self.workspaces.drawing.drawing_cfg.clone();
        drawing_cfg.datum_tags = self.ctrl.doc.pmi_datums.clone();
        drawing_cfg.gdt_callouts = self.ctrl.doc.pmi_gdt.clone();
        let pkg = ProjectPackage::from_part_with_evidence(
            self.ctrl.doc.clone(),
            Some(drawing_cfg.clone()),
            Some(self.workspaces.assembly.assembly.clone()),
            self.active_evidence_envelope(),
        );
        match pkg.save_hcproj(path) {
            Ok(manifest) => {
                self.workspaces.drawing.drawing_cfg.datum_tags = drawing_cfg.datum_tags;
                self.workspaces.drawing.drawing_cfg.gdt_callouts = drawing_cfg.gdt_callouts;
                self.ctrl.commit_transaction();
                self.ctrl.current_project_file = Some(path.to_path_buf());
                self.ctrl.dirty = false;
                autosave::clear_autosave();
                self.project_open_notice = None;
                self.status_toast = format!(
                    "Projektpaket gespeichert ({} SHA-256 Eintraege): {}",
                    manifest.sha256_inventory.len(),
                    path.display()
                );
                Ok(manifest)
            }
            Err(e) => {
                let msg = format!("Projektpaket-Fehler: {e}");
                self.project_open_notice = Some(ProjectOpenNotice {
                    kind: ProjectOpenNoticeKind::IntegrityOrOpenError,
                    title: "Projektpaket speichern fehlgeschlagen (.hcproj)".into(),
                    detail: format!(
                        "'{}' konnte nicht sicher gespeichert werden (aktuelles Dokument bleibt unveraendert): {e}",
                        path.display()
                    ),
                    recovered_from: None,
                    cleaned_temp_count: 0,
                });
                self.status_toast = msg.clone();
                Err(msg)
            }
        }
    }

    fn restore_persisted_evidence_envelope(
        &mut self,
        envelope: hainbuch_core::evidence::PersistedEvidenceEnvelope,
    ) {
        match envelope.into_verified_graph() {
            Ok(graph) => {
                if let Some(ref saved_cfg) = graph.expected_fem_config {
                    self.workspaces.fem.fem_cfg = saved_cfg.clone();
                    self.workspaces.fem.fem_cfg.material = self.ctrl.doc.material;
                }
                self.workspaces.optimize.evidence_graph = Some(graph);
                self.sync_fem_and_evidence_freshness();
            }
            Err(err) => {
                self.workspaces.optimize.evidence_graph = None;
                self.workspaces.optimize.release_decision = None;
                self.workspaces.optimize.last_error = Some(format!(
                    "Gespeicherter Evidence-Nachweis abgelehnt (Integritaetsfehler): {err}"
                ));
                self.status_toast = format!("Evidence-Integritaetsfehler beim Oeffnen: {err}");
            }
        }
    }

    fn show_parameters_panel(&mut self, ctx: &egui::Context) {
        let mut param_act = ParameterAction::None;
        egui::CentralPanel::default().show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                param_act = crate::workspaces::parameters::ui_parameters(
                    &mut self.workspaces.parameters,
                    ui,
                    &self.ctrl.doc,
                    &self.ctrl.resolved_parameters,
                    self.tree_state.selected_feature,
                );
            });
        });
        if param_act != ParameterAction::None {
            self.apply_parameter_action(param_act);
        }
    }

    fn show_fem_panel(&mut self, ctx: &egui::Context) {
        let live_binding = self.live_fem_binding();
        let bc_before = hainbuch_core::fem::compute_fem_bc_provenance_fingerprint_v2(
            &self.workspaces.fem.fem_cfg,
            &self.ctrl.mesh,
            Some(&self.ctrl.tnp_registry),
        )
        .ok();
        let mut fem_act = FemAction::None;
        egui::CentralPanel::default().show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                fem_act = crate::workspaces::fem::ui_fem(
                    &mut self.workspaces.fem,
                    ui,
                    &self.ctrl.doc,
                    self.ctrl.solid.is_some(),
                    self.ctrl.mass_grams,
                    &self.ctrl.mesh,
                    self.ctrl.mesh_revision,
                    &self.ctrl.tnp_registry,
                    live_binding.as_ref(),
                    self.workspaces.optimize.evidence_graph.as_ref(),
                    self.workspaces.optimize.release_decision.as_ref(),
                    &self.selection,
                    self.worker.is_busy(),
                    self.worker.active_label(),
                    self.worker.progress_fraction(),
                    &mut self.status_toast,
                );
            });
        });
        let bc_after = hainbuch_core::fem::compute_fem_bc_provenance_fingerprint_v2(
            &self.workspaces.fem.fem_cfg,
            &self.ctrl.mesh,
            Some(&self.ctrl.tnp_registry),
        )
        .ok();
        if bc_before != bc_after {
            self.sync_fem_and_evidence_freshness();
        }
        match fem_act {
            FemAction::None => {}
            FemAction::RunAnalysis => {
                let _ = self.submit_async_fem_analysis();
            }
            FemAction::RunConvergence => {
                if let Some(reason) = self.active_invalid_sketch_gate_reason() {
                    self.status_toast =
                        format!("FEM-Netzkonvergenz blockiert (fehlerhafte Skizze): {reason}");
                } else if let Some(ref solid) = self.ctrl.solid {
                    match self.worker.submit_fem_convergence(
                        self.ctrl.doc.name.clone(),
                        self.ctrl.mesh_revision,
                        solid,
                        self.ctrl.mesh.clone(),
                        self.ctrl.mass_props,
                        self.workspaces.fem.fem_cfg.clone(),
                        vec![6, 9, 12],
                        Some(self.ctrl.tnp_registry.clone()),
                    ) {
                        Ok(()) => {
                            self.status_toast =
                                "Netzkonvergenz (6/9/12) im Hintergrund gestartet...".into();
                        }
                        Err(e) => self.status_toast = format!("FEM-Startfehler: {e}"),
                    }
                }
            }
            FemAction::RunAdaptiveConvergence => {
                if let Some(reason) = self.active_invalid_sketch_gate_reason() {
                    self.status_toast =
                        format!("Adaptive FEM blockiert (fehlerhafte Skizze): {reason}");
                } else if let Some(ref solid) = self.ctrl.solid {
                    match self.worker.submit_fem_adaptive_convergence(
                        self.ctrl.doc.name.clone(),
                        self.ctrl.mesh_revision,
                        solid,
                        self.ctrl.mesh.clone(),
                        self.ctrl.mass_props,
                        self.workspaces.fem.fem_cfg.clone(),
                        hainbuch_core::fem::AdaptiveConvergenceConfig::default(),
                        Some(self.ctrl.tnp_registry.clone()),
                    ) {
                        Ok(()) => {
                            self.status_toast = "Adaptive FEM-Netzkonvergenz gestartet...".into();
                        }
                        Err(e) => self.status_toast = format!("FEM-Startfehler: {e}"),
                    }
                }
            }
            FemAction::RunModal => {
                if let Some(reason) = self.active_invalid_sketch_gate_reason() {
                    self.status_toast =
                        format!("Modalanalyse blockiert (fehlerhafte Skizze): {reason}");
                } else if let Some(ref solid) = self.ctrl.solid {
                    match self.worker.submit_fem_modal(
                        self.ctrl.doc.name.clone(),
                        self.ctrl.mesh_revision,
                        solid,
                        self.ctrl.mesh.clone(),
                        self.ctrl.mass_props,
                        self.workspaces.fem.fem_cfg.clone(),
                        4,
                        Some(self.ctrl.tnp_registry.clone()),
                    ) {
                        Ok(()) => {
                            self.status_toast =
                                "Modalanalyse (4 Eigenmoden) im Hintergrund gestartet...".into();
                        }
                        Err(e) => self.status_toast = format!("Modal-Startfehler: {e}"),
                    }
                }
            }
            FemAction::RunThermal => {
                if let Some(reason) = self.active_invalid_sketch_gate_reason() {
                    self.status_toast =
                        format!("Thermik-FEM blockiert (fehlerhafte Skizze): {reason}");
                } else if let Some(ref solid) = self.ctrl.solid {
                    let k = self.ctrl.doc.material.thermal_conductivity_w_mk();
                    match self.worker.submit_fem_thermal(
                        self.ctrl.doc.name.clone(),
                        self.ctrl.mesh_revision,
                        solid,
                        self.ctrl.mesh.clone(),
                        self.ctrl.mass_props,
                        self.workspaces.fem.fem_cfg.clone(),
                        self.workspaces.fem.hot_temp_c,
                        self.workspaces.fem.cold_temp_c,
                        k,
                        Some(self.ctrl.tnp_registry.clone()),
                    ) {
                        Ok(()) => {
                            self.status_toast = "3D-Thermik-FEM im Hintergrund gestartet...".into();
                        }
                        Err(e) => self.status_toast = format!("Thermik-Startfehler: {e}"),
                    }
                }
            }
            FemAction::RunThermoMechanical => {
                if let Some(reason) = self.active_invalid_sketch_gate_reason() {
                    self.status_toast =
                        format!("Thermo-Mechanik blockiert (fehlerhafte Skizze): {reason}");
                } else if let Some(ref solid) = self.ctrl.solid {
                    let k = self.ctrl.doc.material.thermal_conductivity_w_mk();
                    let alpha = self.ctrl.doc.material.thermal_expansion_per_k();
                    match self.worker.submit_fem_thermomechanical(
                        self.ctrl.doc.name.clone(),
                        self.ctrl.mesh_revision,
                        solid,
                        self.ctrl.mesh.clone(),
                        self.ctrl.mass_props,
                        self.workspaces.fem.fem_cfg.clone(),
                        self.workspaces.fem.hot_temp_c,
                        self.workspaces.fem.cold_temp_c,
                        self.workspaces.fem.ref_temp_c,
                        k,
                        alpha,
                        Some(self.ctrl.tnp_registry.clone()),
                    ) {
                        Ok(()) => {
                            self.status_toast =
                                "Thermo-Mechanik-FEM im Hintergrund gestartet...".into();
                        }
                        Err(e) => self.status_toast = format!("Thermo-Mechanik-Startfehler: {e}"),
                    }
                }
            }
            FemAction::RunElastoplastic => {
                if let Some(reason) = self.active_invalid_sketch_gate_reason() {
                    self.status_toast =
                        format!("Elastoplastizitaet blockiert (fehlerhafte Skizze): {reason}");
                } else if let Some(ref solid) = self.ctrl.solid {
                    let et_mpa = self.ctrl.doc.material.youngs_modulus_mpa()
                        * self.workspaces.fem.tangent_modulus_ratio;
                    match self.worker.submit_fem_elastoplastic(
                        self.ctrl.doc.name.clone(),
                        self.ctrl.mesh_revision,
                        solid,
                        self.ctrl.mesh.clone(),
                        self.ctrl.mass_props,
                        self.workspaces.fem.fem_cfg.clone(),
                        et_mpa,
                        self.workspaces.fem.num_load_steps,
                        Some(self.ctrl.tnp_registry.clone()),
                    ) {
                        Ok(()) => {
                            self.status_toast =
                                "J2-Elastoplastizitaet-FEM im Hintergrund gestartet...".into();
                        }
                        Err(e) => {
                            self.status_toast = format!("Elastoplastizitaet-Startfehler: {e}")
                        }
                    }
                }
            }
            FemAction::RunNlgeom => {
                if let Some(reason) = self.active_invalid_sketch_gate_reason() {
                    self.status_toast = format!("NLGEOM blockiert (fehlerhafte Skizze): {reason}");
                } else if let Some(ref solid) = self.ctrl.solid {
                    match self.worker.submit_fem_nlgeom(
                        self.ctrl.doc.name.clone(),
                        self.ctrl.mesh_revision,
                        solid,
                        self.ctrl.mesh.clone(),
                        self.ctrl.mass_props,
                        self.workspaces.fem.fem_cfg.clone(),
                        self.workspaces.fem.num_load_steps,
                        Some(self.ctrl.tnp_registry.clone()),
                    ) {
                        Ok(()) => {
                            self.status_toast =
                                "NLGEOM (Grosse Verformung) im Hintergrund gestartet...".into();
                        }
                        Err(e) => self.status_toast = format!("NLGEOM-Startfehler: {e}"),
                    }
                }
            }
            FemAction::RunBuckling => {
                if let Some(reason) = self.active_invalid_sketch_gate_reason() {
                    self.status_toast =
                        format!("Beulanalyse blockiert (fehlerhafte Skizze): {reason}");
                } else if let Some(ref solid) = self.ctrl.solid {
                    match self.worker.submit_fem_buckling(
                        self.ctrl.doc.name.clone(),
                        self.ctrl.mesh_revision,
                        solid,
                        self.ctrl.mesh.clone(),
                        self.ctrl.mass_props,
                        self.workspaces.fem.fem_cfg.clone(),
                        self.workspaces.fem.buckling_modes,
                        Some(self.ctrl.tnp_registry.clone()),
                    ) {
                        Ok(()) => {
                            self.status_toast =
                                "Eigenwert-Beulanalyse im Hintergrund gestartet...".into();
                        }
                        Err(e) => self.status_toast = format!("Beulen-Startfehler: {e}"),
                    }
                }
            }
            FemAction::CancelWorker => {
                self.fem_job_generation = self.fem_job_generation.wrapping_add(1).max(1);
                self.in_flight_fem_job = None;
                self.worker.cancel_current();
                self.workspaces.fem.mark_cancelled();
                self.sync_fem_and_evidence_freshness();
                self.status_toast =
                    "Hintergrund-FEM-Auftrag abgebrochen (Ergebnis als veraltet markiert)".into();
            }
            FemAction::OpenHeatmapIn3D => {
                if self
                    .workspaces
                    .fem
                    .is_overlay_fresh_for_viewport(self.ctrl.mesh_revision)
                {
                    self.section.enabled = false;
                    self.center_mode = CenterMode::Viewport3D;
                    self.ribbon_tab = RibbonTab::Features;
                    self.status_toast = if self.workspaces.fem.show_modal_in_3d {
                        format!(
                            "3D Modal-Amplitude (Mode {}) im Viewport aktiviert",
                            self.workspaces.fem.selected_modal_mode + 1
                        )
                    } else {
                        "3D FEM Von-Mises Heatmap im Viewport aktiviert".into()
                    };
                } else {
                    self.workspaces.fem.clear_stress_overlay();
                    self.status_toast =
                        "Veraltete 3D-Heatmap blockiert — bitte FEM neu berechnen.".into();
                }
            }
            FemAction::OpenCalculixLab => {
                self.center_mode = CenterMode::CalculixLab;
                self.ribbon_tab = RibbonTab::Engineering;
                self.status_toast = "CalculiX & 360-Grad Toleranz-Lab geoeffnet".into();
            }
        }
    }

    /// Verifies and binds a real local manufacturer datasheet file via SHA-256 without touching
    /// the open CAD document or Undo/Redo stacks. Immediately resynchronizes Optimize freshness.
    pub(crate) fn bind_oem_datasheet_file_path(
        &mut self,
        path: &std::path::Path,
    ) -> Result<hainbuch_core::engineering::ManufacturerSpecBinding, String> {
        let res = self
            .workspaces
            .optimize
            .bind_verified_oem_datasheet_file(path);
        self.sync_optimize_freshness();
        match res {
            Ok(binding) => {
                let sha_short = match &binding.provenance {
                    hainbuch_core::engineering::ManufacturerSpecProvenance::VerifiedSourceDocument(
                        doc,
                    ) => doc
                        .source_document_sha256
                        .get(..12)
                        .unwrap_or(doc.source_document_sha256.as_str()),
                    _ => "-",
                };
                self.status_toast = format!(
                    "Hersteller-Datenblatt verifiziert gebunden ({} {} Rev. {}, SHA:{sha_short}...)",
                    binding.manufacturer, binding.product_code, binding.product_revision
                );
                Ok(binding)
            }
            Err(err) => {
                self.status_toast = format!("Datenblatt-Bindung abgelehnt: {err}");
                Err(err)
            }
        }
    }

    /// Submits an off-UI-thread incremental Engineering Evidence Graph refresh stamped with a
    /// monotonic `evidence_job_generation` and exact live `OptimizeEvidenceIdentity`.
    pub(crate) fn submit_async_evidence_graph_refresh(&mut self) -> Result<u64, String> {
        if let Some(reason) = self.active_invalid_sketch_gate_reason() {
            let msg = format!("Evidence-Graph-Pruefung blockiert (fehlerhafte Skizze): {reason}");
            self.workspaces.optimize.last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }
        if self.ctrl.solid.is_none() || self.ctrl.geometry_stale {
            let msg =
                "Evidence-Graph-Pruefung blockiert: Kein gueltiger aktueller 3D-Koerper vorhanden"
                    .to_string();
            self.workspaces.optimize.last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }
        let scenario = match self.build_evidence_scenario() {
            Ok(sc) => sc,
            Err(err) => {
                let msg = format!("Evidence-Graph-Pruefung blockiert (OEM/Szenario): {err}");
                self.workspaces.optimize.last_error = Some(msg.clone());
                self.status_toast = msg.clone();
                return Err(msg);
            }
        };
        let fem_cert = self.active_verified_fem_cert_sha256();
        let captured_id = self
            .workspaces
            .optimize
            .compute_live_evidence_identity(&self.ctrl, fem_cert.as_deref());
        let mut expected_fem_cfg = self.workspaces.fem.fem_cfg.clone();
        expected_fem_cfg.material = self.ctrl.doc.material;
        let active_verified_fem = if self.workspaces.fem.freshness.is_current_verified() {
            self.workspaces.fem.fem_out.clone().map(|res| {
                let mut cfg = self
                    .workspaces
                    .fem
                    .solved_cfg
                    .clone()
                    .unwrap_or_else(|| expected_fem_cfg.clone());
                cfg.material = self.ctrl.doc.material;
                (res, cfg)
            })
        } else {
            None
        };
        let existing_graph = self
            .workspaces
            .optimize
            .evidence_graph
            .as_ref()
            .filter(|g| g.part_name == self.ctrl.doc.name)
            .cloned();
        let next_gen = self.evidence_job_generation.wrapping_add(1).max(1);
        match self.worker.submit_evidence_graph_refresh(
            self.ctrl.doc.clone(),
            self.ctrl.mesh_quality_preset.deflection_mm(),
            self.ctrl.mesh_revision,
            next_gen,
            captured_id.combined_sha256.clone(),
            scenario,
            self.workspaces.optimize.policy_choice,
            existing_graph,
            Some(expected_fem_cfg),
            active_verified_fem,
        ) {
            Ok(()) => {
                self.evidence_job_generation = next_gen;
                self.last_evidence_identity_sha256 = Some(captured_id.combined_sha256.clone());
                self.in_flight_evidence_job = Some(InFlightEvidenceJob {
                    generation: next_gen,
                    identity: captured_id,
                });
                self.workspaces.optimize.evidence_job_running = true;
                self.workspaces.optimize.last_error = None;
                self.status_toast =
                    format!("Evidence Graph (Gen #{next_gen}) im Hintergrund gestartet...");
                Ok(next_gen)
            }
            Err(e) => {
                self.workspaces.optimize.evidence_job_running = false;
                self.status_toast = format!("Evidence-Startfehler: {e}");
                Err(e)
            }
        }
    }

    /// Fail-closed harvest gate for completed background Evidence Graph refreshes.
    /// Rejects stale, cancelled, superseded, cross-document, same-name-different-model,
    /// scenario-drifted, or policy-drifted results WITHOUT overwriting newer state or consuming
    /// a newer in-flight job.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn deliver_evidence_graph_result(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity_sha256: String,
        scenario_sha256: String,
        policy_choice: EvidencePolicyChoice,
        graph: hainbuch_core::evidence::EngineeringEvidenceGraph,
        decision: hainbuch_core::evidence::ReleaseDecision,
        refresh_note: String,
    ) -> bool {
        if self
            .in_flight_evidence_job
            .as_ref()
            .is_some_and(|job| job.generation == job_generation)
        {
            let tracked = self.in_flight_evidence_job.take();
            self.workspaces.optimize.evidence_job_running = false;
            if let Some(tracked) = tracked {
                if tracked.identity.combined_sha256 != captured_identity_sha256 {
                    let notice =
                        "Veraltetes Evidence-Ergebnis verworfen (In-Flight-Job-Identitaet weicht ab)."
                            .to_string();
                    self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
                    self.status_toast = notice;
                    return false;
                }
            }
        }
        if job_generation != self.evidence_job_generation {
            let notice = format!(
                "Veraltetes Evidence-Ergebnis (Job-Gen #{job_generation} != #{}) verworfen (ueberholt).",
                self.evidence_job_generation
            );
            self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        if doc_name != self.ctrl.doc.name || mesh_revision != self.ctrl.mesh_revision {
            let notice = format!(
                "Veraltetes Evidence-Ergebnis ('{doc_name}' rev {mesh_revision} != '{}' rev {}) verworfen.",
                self.ctrl.doc.name, self.ctrl.mesh_revision
            );
            self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        if self.ctrl.solid.is_none()
            || self.ctrl.geometry_stale
            || self.active_invalid_sketch_gate_reason().is_some()
        {
            let notice =
                "Evidence-Ergebnis verworfen (kein gueltiger aktueller 3D-Koerper / fehlerhafte Skizze)."
                    .to_string();
            self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        if self.build_evidence_scenario().is_err() {
            let notice =
                "Evidence-Ergebnis verworfen (aktuelles Szenario/OEM-Formular ist ungueltig)."
                    .to_string();
            self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        let fem_cert = self.active_verified_fem_cert_sha256();
        let live_id = self
            .workspaces
            .optimize
            .compute_live_evidence_identity(&self.ctrl, fem_cert.as_deref());
        if captured_identity_sha256 != live_id.combined_sha256
            || scenario_sha256 != live_id.scenario_sha256
            || policy_choice != self.workspaces.optimize.policy_choice
            || graph.part_name != self.ctrl.doc.name
            || graph.fem_brep_solid_sha256 != live_id.brep_solid_sha256
            || graph.scenario_sha256 != live_id.scenario_sha256
            || !graph.verify_certificate_integrity()
        {
            let notice =
                "Veraltetes Evidence-Ergebnis verworfen (Modell, B-Rep, FEM, Szenario, OEM oder Policy zwischenzeitlich geaendert)."
                    .to_string();
            self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        let live_policy = policy_choice.to_policy();
        let verified_decision = if decision.policy_report.policy_name == live_policy.name {
            decision
        } else {
            graph.evaluate_release(&live_policy)
        };
        let verdict = graph.overall_verdict;
        let allowed = verified_decision.release_allowed;
        self.workspaces.optimize.install_evidence_graph(
            graph,
            verified_decision,
            live_id.clone(),
            refresh_note.clone(),
        );
        self.last_evidence_identity_sha256 = Some(live_id.combined_sha256);
        let status_label = if !allowed {
            "BLOCKIERT"
        } else if policy_choice == EvidencePolicyChoice::ConceptDesign {
            "KONZEPT / ENTWURF (keine Fertigungsfreigabe)"
        } else {
            "POLICY ERFUELLT"
        };
        self.status_toast = format!(
            "Evidence Graph: {:?} | Policy '{}': {status_label} ({refresh_note})",
            verdict, live_policy.name
        );
        true
    }

    /// Submits an off-UI-thread 3-stage multi-fidelity workholding optimization run built from
    /// the unified validated `effective_workholding_requirements()` (including OEM binding) and
    /// stamped with a monotonic `workholding_job_generation` + `WorkholdingRunIdentity`.
    pub(crate) fn submit_async_workholding_optimization(&mut self) -> Result<u64, String> {
        let req = match self
            .workspaces
            .optimize
            .effective_workholding_requirements()
        {
            Ok(r) => r,
            Err(err) => {
                let msg = format!("Spannmittel-Optimierung blockiert: {err}");
                self.workspaces
                    .optimize
                    .clear_workholding_report_on_error(msg.clone());
                self.status_toast = msg.clone();
                return Err(msg);
            }
        };
        let policy = self.workspaces.optimize.selected_validation_policy();
        let captured_id = self.workspaces.optimize.compute_live_workholding_identity();
        if captured_id.requirements_sha256 != req.compute_digest_sha256() {
            let msg = "Spannmittel-Anforderungs-Digest inkonsistent (Start fail-closed blockiert)."
                .to_string();
            self.workspaces
                .optimize
                .clear_workholding_report_on_error(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }
        let next_gen = self.workholding_job_generation.wrapping_add(1).max(1);
        let doc_name = self.ctrl.doc.name.clone();
        match self.worker.submit_workholding_optimization(
            doc_name.clone(),
            next_gen,
            captured_id.combined_sha256.clone(),
            req,
            policy,
        ) {
            Ok(()) => {
                self.workholding_job_generation = next_gen;
                self.last_workholding_identity_sha256 = Some(captured_id.combined_sha256.clone());
                self.in_flight_workholding_job = Some(InFlightWorkholdingJob {
                    generation: next_gen,
                    doc_name,
                    identity: captured_id,
                });
                self.workspaces.optimize.workholding_job_running = true;
                self.workspaces.optimize.last_error = None;
                self.status_toast = format!(
                    "Multi-Fidelity Spannmittel-Optimierung (Gen #{next_gen}) im Hintergrund gestartet..."
                );
                Ok(next_gen)
            }
            Err(e) => {
                self.workspaces.optimize.workholding_job_running = false;
                self.status_toast = format!("Spannmittel-Startfehler: {e}");
                Err(e)
            }
        }
    }

    /// Fail-closed harvest gate for completed background Multi-Fidelity Workholding runs.
    /// NEVER overwrites the active document's `self.workspaces.optimize.evidence_graph`!
    /// On `Err(e)`, clears any stale prior report/winner so outdated finalists can never be loaded.
    pub(crate) fn deliver_workholding_report_result(
        &mut self,
        doc_name: String,
        job_generation: u64,
        captured_identity_sha256: String,
        result: Result<hainbuch_core::workholding::WorkholdingOptimizationReport, String>,
    ) -> bool {
        if self
            .in_flight_workholding_job
            .as_ref()
            .is_some_and(|job| job.generation == job_generation)
        {
            let tracked = self.in_flight_workholding_job.take();
            self.workspaces.optimize.workholding_job_running = false;
            if let Some(tracked) = tracked {
                if tracked.identity.combined_sha256 != captured_identity_sha256
                    || tracked.doc_name != doc_name
                {
                    let notice =
                        "Veralteter Spannmittel-Bericht verworfen (In-Flight-Job-Identitaet weicht ab)."
                            .to_string();
                    self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
                    self.status_toast = notice;
                    return false;
                }
            }
        }
        if job_generation != self.workholding_job_generation {
            let notice = format!(
                "Veralteter Spannmittel-Bericht (Job-Gen #{job_generation} != #{}) verworfen (ueberholt).",
                self.workholding_job_generation
            );
            self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        if doc_name != self.ctrl.doc.name {
            let notice = format!(
                "Veralteter Spannmittel-Bericht fuer Dokument '{doc_name}' (aktiv: '{}') verworfen.",
                self.ctrl.doc.name
            );
            self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        let live_id = self.workspaces.optimize.compute_live_workholding_identity();
        if captured_identity_sha256 != live_id.combined_sha256 {
            let notice =
                "Veralteter Spannmittel-Bericht verworfen (Anforderungen, OEM-Bindung oder Policy zwischenzeitlich geaendert)."
                    .to_string();
            self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        match result {
            Ok(report) => {
                let live_policy_digest = self
                    .workspaces
                    .optimize
                    .selected_validation_policy()
                    .policy_digest_sha256();
                if report.requirements_sha256 != live_id.requirements_sha256
                    || (!report.policy_digest_sha256.is_empty()
                        && report.policy_digest_sha256 != live_policy_digest)
                {
                    let notice =
                        "Spannmittel-Bericht verworfen (Anforderungs- oder Policy-Digest stimmt nicht mit aktuellem Stand ueberein)."
                            .to_string();
                    self.workspaces.optimize.last_discarded_stale_notice = Some(notice.clone());
                    self.status_toast = notice;
                    return false;
                }
                let summary = report.summary_de.clone();
                // CRITICAL: candidate graphs stay strictly inside `workholding_report.finalists`;
                // NEVER overwrite the active document's `self.workspaces.optimize.evidence_graph`!
                self.workspaces
                    .optimize
                    .install_workholding_report(report, live_id.clone());
                self.last_workholding_identity_sha256 = Some(live_id.combined_sha256);
                self.status_toast = summary;
                true
            }
            Err(err) => {
                self.workspaces
                    .optimize
                    .clear_workholding_report_on_error(err.clone());
                self.status_toast = format!("Spannmittel-Optimierung fehlgeschlagen: {err}");
                false
            }
        }
    }

    /// Adopts a specific validated candidate ID from the current fresh Workholding Optimization
    /// report via off-live OCCT B-Rep staging (`stage_workholding_candidate_off_live`) BEFORE
    /// mutating `self.ctrl.doc` or pushing Undo:
    /// - Rejects fail-closed on missing/stale report, active background job, inconsistent ID,
    ///   changed requirements/OEM/policy, or failed off-live B-Rep geometry/mass verification
    ///   with ZERO mutations to `self.ctrl.doc`, Undo/Redo, active `evidence_graph`, or FEM/Drawing.
    /// - Explicitly allows loading a valid concept/draft candidate even without industrial
    ///   manufacturing release, clearly labeling it as concept/draft in the toast.
    /// - No-op when the identical `ContentHash` is already active (`0` Undo pushed).
    /// - Atomic **EXACTLY ONE** Undo snapshot on success + full rebuild/BVH/PMI/freshness resync.
    pub(crate) fn load_workholding_candidate(&mut self, candidate_id: &str) -> Result<(), String> {
        let summary = self.sync_optimize_freshness();
        if self.workspaces.optimize.workholding_job_running {
            let msg = "Uebernahme blockiert: Spannmittel-Optimierung laeuft noch im Hintergrund."
                .to_string();
            self.workspaces.optimize.last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }
        if !summary.workholding_is_fresh
            || !self
                .workspaces
                .optimize
                .workholding_stale_reasons
                .is_empty()
        {
            let reason = if self
                .workspaces
                .optimize
                .workholding_stale_reasons
                .is_empty()
            {
                "Kein aktueller Spannmittel-Bericht vorhanden".to_string()
            } else {
                self.workspaces
                    .optimize
                    .workholding_stale_reasons
                    .join(" | ")
            };
            let msg = format!("Uebernahme fail-closed blockiert (Bericht veraltet): {reason}");
            self.workspaces.optimize.last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }
        let live_req = self
            .workspaces
            .optimize
            .effective_workholding_requirements()
            .map_err(|e| {
                let msg = format!("Uebernahme blockiert (Anforderungen/OEM ungueltig): {e}");
                self.workspaces.optimize.last_error = Some(msg.clone());
                self.status_toast = msg.clone();
                msg
            })?;
        let live_wh_id = self.workspaces.optimize.compute_live_workholding_identity();
        if self
            .workspaces
            .optimize
            .workholding_captured_identity
            .as_ref()
            != Some(&live_wh_id)
        {
            let msg =
                "Uebernahme fail-closed blockiert: Spannmittel-Bericht stimmt nicht mit der aktuellen Lauf-Identitaet ueberein."
                    .to_string();
            self.workspaces.optimize.last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }
        let Some(report) = self.workspaces.optimize.workholding_report.as_ref() else {
            let msg =
                "Uebernahme blockiert: Kein aktueller Spannmittel-Bericht vorhanden.".to_string();
            self.workspaces.optimize.last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        };
        let target_id = if candidate_id.trim().is_empty() {
            match report.best_candidate_id.as_deref() {
                Some(best_id) => best_id.to_string(),
                None => {
                    let msg =
                        "Uebernahme blockiert: Kein gueltiger Best-Kandidat im Bericht vorhanden."
                            .to_string();
                    self.workspaces.optimize.last_error = Some(msg.clone());
                    self.status_toast = msg.clone();
                    return Err(msg);
                }
            }
        } else {
            candidate_id.trim().to_string()
        };
        let Some(finalist) = report.find_finalist(&target_id) else {
            let msg = format!(
                "Uebernahme fail-closed blockiert: Kandidat '{target_id}' existiert nicht im aktuellen Bericht."
            );
            self.workspaces.optimize.last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        };
        let finalist_release_allowed = finalist.release_allowed;
        let finalist_fem_verified = finalist.fem_verified;

        // Off-live OCCT B-Rep staging BEFORE touching live document or Undo stack!
        let deflection = self.ctrl.mesh_quality_preset.deflection_mm();
        let staged = hainbuch_core::workholding::stage_workholding_candidate_off_live(
            report, &target_id, &live_req, deflection,
        )
        .map_err(|err| {
            let msg = format!("Off-Live-Staging fuer Kandidat '{target_id}' fehlgeschlagen: {err}");
            self.workspaces.optimize.last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            msg
        })?;

        // No-op check: identical ContentHash already active -> 0 Undo pushed, untouched state!
        let current_hash = hainbuch_core::evidence::ContentHash::from_json(&self.ctrl.doc);
        let staged_hash = hainbuch_core::evidence::ContentHash::from_json(&staged.doc);
        if current_hash == staged_hash && self.ctrl.solid.is_some() && !self.ctrl.geometry_stale {
            self.workspaces.optimize.last_error = None;
            self.status_toast = format!(
                "Konzept-Kandidat {} ist bereits aktiv (keine Aenderung, 0 Undo).",
                staged.candidate_id
            );
            return Ok(());
        }

        // Atomic 1-Undo adoption of verified off-live staged candidate
        self.cancel_pending_cmd_headless();
        let pre_snap = self.ctrl.doc.clone();
        self.ctrl.push_undo_snapshot_labeled(
            pre_snap,
            format!("Spannmittel Konzept-Kandidat {}", staged.candidate_id),
        );
        self.ctrl.doc = staged.doc;
        self.ctrl.rebuild();
        self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
        self.sync_pmi_from_part_to_drawing();
        self.workspaces.optimize.force_resync();
        self.refresh_optimize_snapshot();
        self.sync_fem_and_evidence_freshness();
        self.workspaces.optimize.last_error = None;
        self.status_toast = if finalist_release_allowed && finalist_fem_verified {
            format!(
                "Spannfutter-Kandidat {} ({:.3} kg) atomar als 3D-Modell uebernommen (1 Undo-Schritt)",
                staged.candidate_id, staged.exact_mass_kg
            )
        } else {
            format!(
                "Konzept-/Entwurfs-Kandidat {} ({:.3} kg, ohne Fertigungsfreigabe / FEM nicht verifiziert) atomar als 3D-Modell uebernommen (1 Undo-Schritt)",
                staged.candidate_id, staged.exact_mass_kg
            )
        };
        Ok(())
    }

    /// Submits a non-blocking background kinematic motion study stamped with a monotonic
    /// `motion_job_generation` and exact [`MotionStudyRequestIdentity`].
    pub(crate) fn submit_async_motion_study(
        &mut self,
        config: hainbuch_core::assembly::MotionStudyConfig,
        identity: hainbuch_core::assembly::MotionStudyRequestIdentity,
    ) -> Result<u64, String> {
        let _ = self.workspaces.assembly.sync_motion_freshness();
        let live_id = self.workspaces.assembly.compute_live_motion_identity();
        if live_id.as_ref() != Some(&identity) {
            let msg =
                "Bewegungsstudie-Start blockiert: Eingaben oder Baugruppe weichen vom Live-Zustand ab."
                    .to_string();
            self.workspaces.assembly.motion_last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }
        let next_gen = self.workspaces.assembly.bump_motion_generation();
        let assembly_snapshot = self.workspaces.assembly.assembly.clone();
        match self.worker.submit_motion_study(
            assembly_snapshot,
            next_gen,
            identity.clone(),
            config.clone(),
        ) {
            Ok(()) => {
                let cur_doc_gen = self.workspaces.assembly.doc_generation();
                self.last_motion_asm_doc_gen = cur_doc_gen;
                self.last_motion_asm_revision = self.workspaces.assembly.revision;
                self.in_flight_motion_job = Some(InFlightMotionJob {
                    generation: next_gen,
                    assembly_name: self.workspaces.assembly.assembly.name.clone(),
                    doc_generation: cur_doc_gen,
                    config,
                    identity,
                });
                self.workspaces.assembly.motion_job_running = true;
                self.workspaces.assembly.motion_last_error = None;
                self.workspaces.assembly.motion_last_discarded_notice = None;
                self.status_toast = format!(
                    "Kinematik-Bewegungsstudie (Gen #{next_gen}) im Hintergrund gestartet..."
                );
                Ok(next_gen)
            }
            Err(e) => {
                self.workspaces.assembly.motion_job_running = false;
                self.workspaces.assembly.motion_last_error = Some(e.clone());
                self.status_toast = format!("Bewegungsstudie-Startfehler: {e}");
                Err(e)
            }
        }
    }

    #[cfg(test)]
    pub(crate) fn submit_async_motion_study_with_test_gate(
        &mut self,
        config: hainbuch_core::assembly::MotionStudyConfig,
        identity: hainbuch_core::assembly::MotionStudyRequestIdentity,
        gate: crate::document::worker::MotionJobTestGate,
    ) -> Result<u64, String> {
        let _ = self.workspaces.assembly.sync_motion_freshness();
        let live_id = self.workspaces.assembly.compute_live_motion_identity();
        if live_id.as_ref() != Some(&identity) {
            let msg =
                "Bewegungsstudie-Start blockiert: Eingaben oder Baugruppe weichen vom Live-Zustand ab."
                    .to_string();
            self.workspaces.assembly.motion_last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }
        let next_gen = self.workspaces.assembly.bump_motion_generation();
        let assembly_snapshot = self.workspaces.assembly.assembly.clone();
        match self.worker.submit_motion_study_with_test_gate(
            assembly_snapshot,
            next_gen,
            identity.clone(),
            config.clone(),
            gate,
        ) {
            Ok(()) => {
                let cur_doc_gen = self.workspaces.assembly.doc_generation();
                self.last_motion_asm_doc_gen = cur_doc_gen;
                self.last_motion_asm_revision = self.workspaces.assembly.revision;
                self.in_flight_motion_job = Some(InFlightMotionJob {
                    generation: next_gen,
                    assembly_name: self.workspaces.assembly.assembly.name.clone(),
                    doc_generation: cur_doc_gen,
                    config,
                    identity,
                });
                self.workspaces.assembly.motion_job_running = true;
                self.workspaces.assembly.motion_last_error = None;
                self.workspaces.assembly.motion_last_discarded_notice = None;
                self.status_toast = format!(
                    "Kinematik-Bewegungsstudie (Gen #{next_gen}) im Hintergrund gestartet..."
                );
                Ok(next_gen)
            }
            Err(e) => {
                self.workspaces.assembly.motion_job_running = false;
                self.workspaces.assembly.motion_last_error = Some(e.clone());
                self.status_toast = format!("Bewegungsstudie-Startfehler: {e}");
                Err(e)
            }
        }
    }

    /// Cancels an active background motion study immediately without blocking the UI thread or
    /// modifying assembly geometry / Undo history, recording an honest `Cancelled` state.
    pub(crate) fn cancel_async_motion_study(&mut self) {
        let _ = self.workspaces.assembly.bump_motion_generation();
        let cancelled_job = self.in_flight_motion_job.take();
        if cancelled_job.is_some() || self.workspaces.assembly.motion_job_running {
            self.worker.cancel_current();
        }
        if let Some(job) = cancelled_job {
            let comp_name = job
                .config
                .target_component_id
                .and_then(|cid| {
                    self.workspaces
                        .assembly
                        .assembly
                        .components
                        .iter()
                        .find(|c| c.id == cid)
                        .map(|c| c.name.clone())
                })
                .unwrap_or_else(|| job.config.target_component_selector.clone());
            let cancelled_report = hainbuch_core::assembly::MotionStudyReport {
                component_id: job
                    .config
                    .target_component_id
                    .map(|id| id.to_string())
                    .unwrap_or_else(|| job.config.target_component_selector.clone()),
                component_name: comp_name,
                kind: job.config.kind,
                start_val: job.config.start_val,
                end_val: job.config.end_val,
                steps: job.config.steps,
                frames: Vec::new(),
                any_collision: false,
                first_collision_value: None,
                overall_min_clearance_mm: None,
                elapsed_ms: 0.0,
                warnings: Vec::new(),
                status: hainbuch_core::assembly::MotionStudyStatus::Cancelled,
                coverage_mode: job.config.coverage_mode,
                resolved_component_id: job.config.target_component_id,
                target_leaf_path: job.identity.target_leaf_path.clone(),
                request_identity: Some(job.identity.clone()),
                valid_frame_count: 0,
                invalid_frame_count: 0,
                adaptive_eval_count: 0,
                certified_interval_count: 0,
                uncertified_interval_count: 0,
                first_collision_detail: None,
                coverage_summary_de: "Bewegungsstudie durch Benutzer abgebrochen.".to_string(),
                unverified_reasons: vec![
                    "Bewegungsstudie durch Benutzer abgebrochen (keine Verifikation abgeschlossen)."
                        .to_string(),
                ],
                timing: hainbuch_core::assembly::MotionTimingBreakdown::default(),
            };
            self.workspaces
                .assembly
                .install_motion_study_report(cancelled_report, job.identity);
        }
        self.workspaces
            .assembly
            .mark_motion_study_cancelled("Bewegungsstudie durch Benutzer abgebrochen.");
        self.last_motion_asm_doc_gen = self.workspaces.assembly.doc_generation();
        self.last_motion_asm_revision = self.workspaces.assembly.revision;
        self.status_toast = "Bewegungsstudie abgebrochen".into();
    }

    /// Fail-closed harvest gate for completed background kinematic motion studies.
    /// Rejects stale generations or drifted request identities WITHOUT consuming or clearing an
    /// active newer `in_flight_motion_job`.
    pub(crate) fn deliver_motion_study_result(
        &mut self,
        assembly_name: String,
        job_generation: u64,
        captured_identity: hainbuch_core::assembly::MotionStudyRequestIdentity,
        report: hainbuch_core::assembly::MotionStudyReport,
    ) -> bool {
        if self
            .in_flight_motion_job
            .as_ref()
            .is_some_and(|job| job.generation == job_generation)
        {
            let tracked = self.in_flight_motion_job.take();
            self.workspaces.assembly.motion_job_running = false;
            if let Some(tracked) = tracked {
                if tracked.identity != captured_identity || tracked.assembly_name != assembly_name {
                    let notice =
                        "Veraltetes Bewegungsstudien-Ergebnis verworfen (In-Flight-Job-Identitaet weicht ab)."
                            .to_string();
                    self.workspaces.assembly.motion_last_discarded_notice = Some(notice.clone());
                    self.status_toast = notice;
                    return false;
                }
            }
        }
        if job_generation != self.workspaces.assembly.motion_job_generation {
            let notice = format!(
                "Veraltetes Bewegungsstudien-Ergebnis (Job-Gen #{job_generation} != #{}) verworfen (ueberholt).",
                self.workspaces.assembly.motion_job_generation
            );
            self.workspaces.assembly.motion_last_discarded_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        if assembly_name != self.workspaces.assembly.assembly.name {
            let notice = format!(
                "Veraltetes Bewegungsstudien-Ergebnis fuer Baugruppe '{assembly_name}' (aktiv: '{}') verworfen.",
                self.workspaces.assembly.assembly.name
            );
            self.workspaces.assembly.motion_last_discarded_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        let live_identity = self.workspaces.assembly.compute_live_motion_identity();
        if live_identity.as_ref() != Some(&captured_identity) {
            let notice =
                "Veraltetes Bewegungsstudien-Ergebnis verworfen (Baugruppe, Mates, Ausgangspose oder Parameter zwischenzeitlich geaendert)."
                    .to_string();
            self.workspaces.assembly.motion_last_discarded_notice = Some(notice.clone());
            self.status_toast = notice;
            return false;
        }
        if let Some(ref rep_id) = report.request_identity {
            if rep_id.assembly_name != captured_identity.assembly_name
                || rep_id.assembly_content_hash != captured_identity.assembly_content_hash
                || rep_id.config_sha256 != captured_identity.config_sha256
            {
                let notice =
                    "Veraltetes Bewegungsstudien-Ergebnis verworfen (Bericht-Identitaet stimmt nicht mit Anfrage ueberein)."
                        .to_string();
                self.workspaces.assembly.motion_last_discarded_notice = Some(notice.clone());
                self.status_toast = notice;
                return false;
            }
        }
        let status = report.status;
        let comp_name = report.component_name.clone();
        let elapsed_ms = report.elapsed_ms;
        let min_clr = report.overall_min_clearance_mm;
        let first_val = report.first_collision_value;
        self.workspaces
            .assembly
            .install_motion_study_report(report, captured_identity);
        self.last_motion_asm_doc_gen = self.workspaces.assembly.doc_generation();
        self.last_motion_asm_revision = self.workspaces.assembly.revision;
        let u = crate::ui::i18n::active_unit_system();
        self.status_toast = match status {
            hainbuch_core::assembly::MotionStudyStatus::Colliding => format!(
                "Bewegungsstudie '{comp_name}': {} (Wert {:.2}, {:.0} ms)",
                status.label_de(),
                first_val.unwrap_or(0.0),
                elapsed_ms
            ),
            hainbuch_core::assembly::MotionStudyStatus::VerifiedRange => format!(
                "Bewegungsstudie '{comp_name}': {} | Min. Abstand {} ({:.0} ms)",
                status.label_de(),
                u.format_length(min_clr.unwrap_or(0.0)),
                elapsed_ms
            ),
            _ => format!(
                "Bewegungsstudie '{comp_name}': {} ({:.0} ms)",
                status.label_de(),
                elapsed_ms
            ),
        };
        true
    }

    /// Applies a validated preview frame pose from the active fresh motion study report off-live
    /// FIRST, leaving assembly and Undo/Redo untouched on error or no-op (`0` Undo), and pushing
    /// EXACTLY ONE atomic assembly Undo snapshot on success.
    pub(crate) fn apply_motion_preview_pose(&mut self, frame_index: usize) -> Result<(), String> {
        let _ = self.sync_motion_study_freshness();
        if let Err(err) = self
            .workspaces
            .assembly
            .can_apply_motion_preview_frame(frame_index)
        {
            let msg = format!("Pose-Uebernahme blockiert: {err}");
            self.workspaces.assembly.motion_last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        }
        let Some(report) = self.workspaces.assembly.motion_report.as_ref() else {
            let msg =
                "Pose-Uebernahme blockiert: Kein Bewegungsstudien-Bericht vorhanden.".to_string();
            self.workspaces.assembly.motion_last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            return Err(msg);
        };
        let frame_val = report
            .frames
            .get(frame_index)
            .map(|f| f.value)
            .unwrap_or(0.0);
        let frame_kind = report.kind;
        let staged_asm = hainbuch_core::assembly::apply_motion_frame_pose_validated(
            &self.workspaces.assembly.assembly,
            report,
            frame_index,
        )
        .map_err(|err| {
            let msg = format!("Off-Live Pose-Validierung fehlgeschlagen: {err}");
            self.workspaces.assembly.motion_last_error = Some(msg.clone());
            self.status_toast = msg.clone();
            msg
        })?;

        // No-op check: identical ContentHash -> 0 Undo pushed, live assembly & stacks untouched!
        let current_hash =
            hainbuch_core::evidence::ContentHash::from_json(&self.workspaces.assembly.assembly);
        let staged_hash = hainbuch_core::evidence::ContentHash::from_json(&staged_asm);
        if current_hash == staged_hash {
            self.workspaces.assembly.motion_last_error = None;
            self.status_toast =
                "Vorschau-Position entspricht bereits dem aktuellen Stand (keine Aenderung, 0 Undo)."
                    .to_string();
            return Ok(());
        }

        // Atomic EXACTLY ONE assembly Undo snapshot + clean rebuild + freshness sync
        self.workspaces.assembly.push_undo_snapshot();
        self.workspaces.assembly.assembly = staged_asm;
        self.workspaces.assembly.mark_scene_dirty();
        self.workspaces.assembly.revision = self.workspaces.assembly.revision.saturating_add(1);
        let _ = self.workspaces.assembly.resolve_and_sync();
        let _ = self.workspaces.assembly.bump_motion_generation();
        self.workspaces.assembly.motion_preview_frame_idx = None;
        self.workspaces.assembly.motion_last_error = None;
        let _ = self.sync_motion_study_freshness();
        let val_txt = match frame_kind {
            hainbuch_core::assembly::MotionKind::TranslateMm => {
                crate::ui::i18n::active_unit_system().format_length(frame_val)
            }
            hainbuch_core::assembly::MotionKind::RotateDeg => format!("{frame_val:.2}°"),
        };
        self.status_toast = format!(
            "Vorschau-Position (Frame #{}, {val_txt}) atomar uebernommen (1 Undo-Schritt)",
            frame_index + 1
        );
        Ok(())
    }

    fn show_assembly_panel(&mut self, ctx: &egui::Context) {
        let _ = self.sync_motion_study_freshness();
        let mut asm_act = AssemblyUiAction::None;
        egui::CentralPanel::default().show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                asm_act = crate::workspaces::assembly::ui_assembly(
                    &mut self.workspaces.assembly,
                    ui,
                    &self.ctrl.doc,
                    &mut self.status_toast,
                );
            });
        });
        let _ = self.sync_motion_study_freshness();
        self.handle_assembly_action(asm_act);
    }

    pub(crate) fn handle_assembly_action(&mut self, asm_act: AssemblyUiAction) {
        match asm_act {
            AssemblyUiAction::None => {}
            AssemblyUiAction::OpenCalculixLabFromAssembly => {
                self.workspaces.calculix_lab.infer_from_assembly(
                    &self.workspaces.assembly.assembly,
                    self.workspaces.assembly.assembly_out(),
                );
                self.center_mode = CenterMode::CalculixLab;
                self.ribbon_tab = RibbonTab::Engineering;
                self.status_toast = format!(
                    "CalculiX & Toleranz-Lab geoeffnet (Parameter aus Baugruppe '{}' uebernommen)",
                    self.workspaces.assembly.assembly.name
                );
            }
            AssemblyUiAction::RunMotionStudy { config, identity } => {
                let _ = self.submit_async_motion_study(config, identity);
            }
            AssemblyUiAction::CancelMotionStudy => {
                self.cancel_async_motion_study();
            }
            AssemblyUiAction::ApplyMotionPreviewPose { frame_index } => {
                let _ = self.apply_motion_preview_pose(frame_index);
            }
        }
    }

    /// Polls the non-blocking background engineering worker once and routes any completed
    /// FEM, HLR drawing, 3D diff, Evidence Graph, or Workholding Optimization result through
    /// its fail-closed delivery gate. Returns `true` when a result message was processed.
    pub(crate) fn poll_background_worker_once(&mut self) -> bool {
        let Some(bg_res) = self.worker.poll_result() else {
            return false;
        };
        match bg_res {
            BackgroundResult::FemAnalysis {
                doc_name,
                mesh_revision,
                job_generation,
                captured_identity,
                job_cfg,
                result: res,
            } => {
                let _ = self.handle_polled_fem_analysis_result(
                    doc_name,
                    mesh_revision,
                    job_generation,
                    captured_identity,
                    job_cfg,
                    *res,
                );
            }
            BackgroundResult::FemConvergence {
                doc_name,
                mesh_revision,
                report: conv,
            } => {
                if doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision {
                    self.workspaces.fem.fem_conv = Some(conv);
                    self.status_toast = "Netzkonvergenzstudie abgeschlossen".into();
                }
            }
            BackgroundResult::FemAdaptiveConvergence {
                doc_name,
                mesh_revision,
                report: arep,
            } => {
                if doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision {
                    self.status_toast = arep.summary_de.clone();
                    if let Some(ref fres) = arep.final_result {
                        if let Some((_, live_id)) = self.live_fem_identity() {
                            let cfg = self.workspaces.fem.fem_cfg.clone();
                            self.workspaces
                                .fem
                                .apply_verified_result(fres.clone(), live_id, cfg);
                        }
                    }
                    self.workspaces.fem.adaptive_conv = Some(*arep);
                }
            }
            BackgroundResult::FemModal {
                doc_name,
                mesh_revision,
                result: mres,
            } => {
                if doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision {
                    let ok = mres.status == hainbuch_core::fem::FemStatus::Valid;
                    let f1_msg = mres
                        .modes
                        .first()
                        .map(|m| format!("f1 = {:.2} Hz", m.frequency_hz))
                        .unwrap_or_default();
                    self.workspaces
                        .fem
                        .apply_modal_result_for_revision(mres, Some(mesh_revision));
                    self.status_toast = if ok {
                        format!("Modalanalyse abgeschlossen ({f1_msg} | 3D-Amplitude aktiv)")
                    } else {
                        "Modalanalyse mit Fehler/Warnung beendet".into()
                    };
                } else {
                    self.status_toast =
                        "Veraltetes Modalanalyse-Ergebnis verworfen (Bauteil geaendert)".into();
                }
            }
            BackgroundResult::FemThermal {
                doc_name,
                mesh_revision,
                result,
            } => {
                if doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision {
                    self.status_toast = match &result {
                        Ok(t) => format!(
                            "3D-Thermik fertig: {:.1}..{:.1} C | q_max={:.0} W/m2",
                            t.min_temp_c, t.max_temp_c, t.max_heat_flux_w_m2
                        ),
                        Err(e) => format!("Thermik-Fehler: {e}"),
                    };
                    self.workspaces.fem.thermal_out = Some(result);
                }
            }
            BackgroundResult::FemThermoMechanical {
                doc_name,
                mesh_revision,
                result,
            } => {
                if doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision {
                    self.status_toast = match &result {
                        Ok(tm) => format!(
                            "Thermo-Mechanik fertig: u_max={:.4} mm | s_vM={:.1} MPa | SF={:.2}x",
                            tm.max_displacement_mm, tm.max_von_mises_mpa, tm.min_safety_factor
                        ),
                        Err(e) => format!("Thermo-Mechanik-Fehler: {e}"),
                    };
                    self.workspaces.fem.thermomech_out = Some(result);
                }
            }
            BackgroundResult::FemBuckling {
                doc_name,
                mesh_revision,
                result,
            } => {
                if doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision {
                    self.status_toast = match &result {
                        Ok(b) => format!(
                            "Beulanalyse fertig: lambda_cr={:.2} ({})",
                            b.critical_load_factor,
                            if b.buckling_safe {
                                "SICHER"
                            } else {
                                "KRITISCH"
                            }
                        ),
                        Err(e) => format!("Beulanalyse-Fehler: {e}"),
                    };
                    self.workspaces.fem.buckling_out = Some(result);
                }
            }
            BackgroundResult::FemElastoplastic {
                doc_name,
                mesh_revision,
                result,
            } => {
                if doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision {
                    self.status_toast = match &result {
                        Ok(ep) => format!(
                            "J2-Elastoplastizitaet fertig: u_max={:.4} mm | eps_p={:.5} | {}/{} Elem. plast.",
                            ep.max_displacement_mm,
                            ep.max_equiv_plastic_strain,
                            ep.yielded_element_count,
                            ep.total_element_count
                        ),
                        Err(e) => format!("Elastoplastizitaet-Fehler: {e}"),
                    };
                    self.workspaces.fem.elastoplastic_out = Some(result);
                }
            }
            BackgroundResult::FemNlgeom {
                doc_name,
                mesh_revision,
                result,
            } => {
                if doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision {
                    self.status_toast = match &result {
                        Ok(nl) => format!(
                            "NLGEOM fertig: u_NL={:.4} mm vs u_lin={:.4} mm (Faktor {:.3}x)",
                            nl.max_displacement_mm,
                            nl.linear_max_displacement_mm,
                            nl.geometric_stiffening_ratio
                        ),
                        Err(e) => format!("NLGEOM-Fehler: {e}"),
                    };
                    self.workspaces.fem.nlgeom_out = Some(result);
                }
            }
            BackgroundResult::DrawingGeneration {
                doc_name,
                mesh_revision,
                job_generation,
                captured_identity,
                output,
            } => {
                let _ = self.deliver_drawing_generation_result(
                    doc_name,
                    mesh_revision,
                    job_generation,
                    captured_identity,
                    *output,
                );
            }
            BackgroundResult::Visual3dDiff {
                doc_name,
                mesh_revision,
                result,
            } => {
                if doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision {
                    match result {
                        Ok(diff) => {
                            let unit = self.panels.unit_system;
                            let sign_mass = if diff.delta_mass_grams >= 0.0 {
                                "+"
                            } else {
                                ""
                            };
                            self.status_toast = format!(
                                "3D-Diff gegen '{}': +{} (Gruen) / -{} (Rot) | Delta={}{}",
                                diff.baseline_label,
                                unit.format_volume_mm3(diff.added_volume_mm3),
                                unit.format_volume_mm3(diff.removed_volume_mm3),
                                sign_mass,
                                unit.format_mass_grams(diff.delta_mass_grams)
                            );
                            self.visual_diff_mesh_rev = mesh_revision;
                            self.visual_diff = Some(diff);
                            self.center_mode = CenterMode::Viewport3D;
                        }
                        Err(e) => {
                            self.status_toast = format!("3D-Diff Fehler: {e}");
                        }
                    }
                }
            }
            BackgroundResult::EvidenceGraphRefresh {
                doc_name,
                mesh_revision,
                job_generation,
                captured_identity_sha256,
                scenario_sha256,
                policy_choice,
                graph,
                decision,
                refresh_note,
            } => {
                let _ = self.deliver_evidence_graph_result(
                    doc_name,
                    mesh_revision,
                    job_generation,
                    captured_identity_sha256,
                    scenario_sha256,
                    policy_choice,
                    *graph,
                    decision,
                    refresh_note,
                );
            }
            BackgroundResult::WorkholdingOptimization {
                doc_name,
                job_generation,
                captured_identity_sha256,
                result,
            } => {
                let _ = self.deliver_workholding_report_result(
                    doc_name,
                    job_generation,
                    captured_identity_sha256,
                    result.map(|b| *b),
                );
            }
            BackgroundResult::MotionStudy {
                assembly_name,
                job_generation,
                captured_identity,
                report,
            } => {
                let _ = self.deliver_motion_study_result(
                    assembly_name,
                    job_generation,
                    captured_identity,
                    *report,
                );
            }
            BackgroundResult::WorkerAborted { label } => {
                let abort_msg =
                    format!("Hintergrund-Job '{label}' unerwartet abgebrochen (Worker-Fehler).");
                if self.in_flight_evidence_job.take().is_some() {
                    self.workspaces.optimize.evidence_job_running = false;
                    self.workspaces.optimize.last_error = Some(abort_msg.clone());
                }
                if self.in_flight_workholding_job.take().is_some() {
                    self.workspaces
                        .optimize
                        .clear_workholding_report_on_error(abort_msg.clone());
                }
                if self.in_flight_motion_job.take().is_some() {
                    self.workspaces.assembly.motion_job_running = false;
                    self.workspaces.assembly.motion_last_error = Some(abort_msg.clone());
                    self.workspaces
                        .assembly
                        .mark_motion_study_cancelled(abort_msg.clone());
                }
                if self.in_flight_fem_job.take().is_some() {
                    self.workspaces.fem.mark_cancelled();
                }
                if self.in_flight_drawing_job.take().is_some() {
                    self.workspaces.drawing.last_discarded_stale_job_notice =
                        Some(abort_msg.clone());
                }
                self.status_toast = abort_msg;
            }
        }
        true
    }

    fn show_optimize_panel(&mut self, ctx: &egui::Context) {
        // Frame-0 pre-check: detect any scenario/OEM/policy/model/FEM drift BEFORE painting widgets!
        self.sync_optimize_freshness();
        let fem_cert = self.active_verified_fem_cert_sha256();
        let mut opt_act = OptimizeAction::None;
        egui::CentralPanel::default().show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                opt_act = crate::workspaces::optimize::ui_optimize_lab(
                    &mut self.workspaces.optimize,
                    ui,
                    &self.ctrl,
                    self.workspaces.calculix_lab.scan_report.as_ref(),
                    fem_cert.as_deref(),
                );
            });
        });
        // Frame-0 post-check: immediately selectively invalidate & cancel superseded jobs if any
        // scenario/OEM/policy widget changed on this frame!
        self.sync_optimize_freshness();
        self.handle_optimize_action(ctx, opt_act);
    }

    fn finish_optimize_mutation(
        &mut self,
        pre_snap: PartDocument,
        res: hainbuch_core::optimizer::OptimizationActionResult,
    ) {
        if res.applied {
            if let Some(ref mut cmd) = self.pending_cmd {
                cmd.invalidate_for_external_change();
            }
            self.ctrl
                .push_undo_snapshot_labeled(pre_snap, format!("Optimierer: {}", res.action_name));
            self.ctrl.rebuild();
            self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
            self.sync_pmi_from_part_to_drawing();
            self.workspaces.optimize.force_resync();
            self.workspaces.optimize.current_snapshot = Some(res.after.clone());
            self.workspaces.optimize.snapshot_mesh_rev = self.ctrl.mesh_revision;
            self.sync_fem_and_evidence_freshness();
            self.status_toast = format!("Optimierung uebernommen: {}", res.action_name);
        } else {
            self.ctrl.doc = pre_snap;
            self.status_toast = format!("Optimierer: {}", res.summary_de);
        }
        self.workspaces.optimize.last_result = Some(res);
        self.workspaces.optimize.last_error = None;
    }

    fn handle_optimize_action(&mut self, ctx: &egui::Context, opt_act: OptimizeAction) {
        match opt_act {
            OptimizeAction::None => {}
            OptimizeAction::BackTo3D => {
                self.center_mode = CenterMode::Viewport3D;
                self.ribbon_tab = RibbonTab::Features;
            }
            OptimizeAction::SwitchMode(m) => {
                self.center_mode = m;
                self.ribbon_tab = RibbonTab::Engineering;
            }
            OptimizeAction::RefreshSnapshot => {
                self.refresh_optimize_snapshot();
            }
            OptimizeAction::UndoLast => {
                self.handle_ribbon_action(ctx, RibbonAction::Undo);
                self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
                self.workspaces.optimize.last_result = None;
                self.workspaces.optimize.last_error = None;
                self.workspaces.optimize.force_resync();
                if self.ctrl.solid.is_some() {
                    self.refresh_optimize_snapshot();
                } else {
                    self.workspaces.optimize.current_snapshot = None;
                    self.workspaces.optimize.snapshot_mesh_rev = u64::MAX;
                }
            }
            OptimizeAction::RunAutoBalance => {
                let pre_snap = self.ctrl.doc.clone();
                let cfg = self.workspaces.optimize.balance_cfg.clone();
                match hainbuch_core::optimizer::apply_auto_balance_hole(&mut self.ctrl.doc, &cfg) {
                    Ok(res) => self.finish_optimize_mutation(pre_snap, res),
                    Err(e) => {
                        self.ctrl.doc = pre_snap;
                        self.workspaces.optimize.last_error = Some(e.to_string());
                        self.status_toast = format!("Auto-Auswuchten Fehler: {e}");
                    }
                }
            }
            OptimizeAction::RunApplyTolerances => {
                let scan = if let Some(ref existing) = self.workspaces.calculix_lab.scan_report {
                    existing.clone()
                } else {
                    if self.workspaces.calculix_lab.tol_specs.is_empty() {
                        self.workspaces.calculix_lab.tol_specs =
                            hainbuch_core::tolerance_scan::default_chuck_tolerance_specs();
                    }
                    let rep = hainbuch_core::tolerance_scan::run_assembly_tolerance_scan(
                        &self.ctrl.doc.name,
                        &self.workspaces.calculix_lab.load_case,
                        &self.workspaces.calculix_lab.tol_specs,
                        self.workspaces.calculix_lab.sample_count,
                    );
                    self.workspaces.calculix_lab.scan_report = Some(rep.clone());
                    rep
                };
                let pre_snap = self.ctrl.doc.clone();
                let cfg = self.workspaces.optimize.balance_cfg.clone();
                match hainbuch_core::optimizer::apply_tolerance_optimizations(
                    &mut self.ctrl.doc,
                    &scan,
                    cfg.rpm,
                    cfg.axis,
                    cfg.target_grade,
                ) {
                    Ok(res) => self.finish_optimize_mutation(pre_snap, res),
                    Err(e) => {
                        self.ctrl.doc = pre_snap;
                        self.workspaces.optimize.last_error = Some(e.to_string());
                        self.status_toast = format!("Toleranz-Optimierung Fehler: {e}");
                    }
                }
            }
            OptimizeAction::RunAddKssChannels => {
                let pre_snap = self.ctrl.doc.clone();
                let cfg = self.workspaces.optimize.balance_cfg.clone();
                let count = self.workspaces.optimize.kss_count;
                let dia = self.workspaces.optimize.kss_dia_mm;
                let bcd = self.workspaces.optimize.kss_bcd_mm;
                let depth = self.workspaces.optimize.kss_depth_mm;
                let from_top = self.workspaces.optimize.kss_drill_from_top;
                match hainbuch_core::optimizer::apply_kss_flush_channels(
                    &mut self.ctrl.doc,
                    count,
                    dia,
                    bcd,
                    depth,
                    from_top,
                    cfg.rpm,
                    cfg.axis,
                    cfg.target_grade,
                ) {
                    Ok(res) => self.finish_optimize_mutation(pre_snap, res),
                    Err(e) => {
                        self.ctrl.doc = pre_snap;
                        self.workspaces.optimize.last_error = Some(e.to_string());
                        self.status_toast = format!("KSS-Spuelkanaele Fehler: {e}");
                    }
                }
            }
            OptimizeAction::RunMaterialAndParams => {
                let pre_snap = self.ctrl.doc.clone();
                let cfg = self.workspaces.optimize.balance_cfg.clone();
                let mat_opt = (self.workspaces.optimize.selected_material
                    != self.ctrl.doc.material)
                    .then_some(self.workspaces.optimize.selected_material);
                let param_updates: Vec<(String, f64)> = self
                    .workspaces
                    .optimize
                    .param_drafts
                    .iter()
                    .filter_map(|(name, val, _unit)| {
                        let prev = self.ctrl.resolved_parameters.get(name).copied();
                        let changed = prev.is_none_or(|p| (p - *val).abs() > 1.0e-9);
                        changed.then(|| (name.clone(), *val))
                    })
                    .collect();
                match hainbuch_core::optimizer::apply_material_and_parameters(
                    &mut self.ctrl.doc,
                    mat_opt,
                    &param_updates,
                    cfg.rpm,
                    cfg.axis,
                    cfg.target_grade,
                ) {
                    Ok(res) => self.finish_optimize_mutation(pre_snap, res),
                    Err(e) => {
                        self.ctrl.doc = pre_snap;
                        self.workspaces.optimize.last_error = Some(e.to_string());
                        self.status_toast = format!("Werkstoff-/Parameter-Tuning Fehler: {e}");
                    }
                }
            }
            OptimizeAction::BindOemDatasheetFile(opt_path) => match opt_path {
                Some(path_str) => {
                    let trimmed = path_str.trim();
                    if trimmed.is_empty() {
                        let msg = "Kein lokaler Datenblatt-Dateipfad angegeben.".to_string();
                        self.workspaces.optimize.oem_verification_error = Some(msg.clone());
                        self.status_toast = msg;
                    } else {
                        let _ = self.bind_oem_datasheet_file_path(std::path::Path::new(trimmed));
                    }
                }
                None => {
                    if let Some(p) = rfd::FileDialog::new()
                        .set_title("Hersteller-Datenblatt auswaehlen (SHA-256 Bindung)")
                        .pick_file()
                    {
                        let _ = self.bind_oem_datasheet_file_path(&p);
                    }
                }
            },
            OptimizeAction::ReverifyOemDatasheetFile => {
                let res = self.workspaces.optimize.reverify_bound_oem_datasheet_file();
                self.sync_optimize_freshness();
                match res {
                    Ok(()) => {
                        self.status_toast =
                            "Gebundenes Hersteller-Datenblatt erfolgreich per Datei-SHA-256 erneut verifiziert"
                                .into();
                    }
                    Err(err) => {
                        self.status_toast =
                            format!("Datenblatt-Nachpruefung fehlgeschlagen: {err}");
                    }
                }
            }
            OptimizeAction::RefreshEvidenceGraph => {
                let _ = self.submit_async_evidence_graph_refresh();
            }
            OptimizeAction::CancelBackgroundEvidence => {
                self.evidence_job_generation = self.evidence_job_generation.wrapping_add(1).max(1);
                if self.in_flight_evidence_job.take().is_some() {
                    self.worker.cancel_current();
                }
                self.workspaces.optimize.mark_evidence_job_cancelled(
                    "Evidence-Graph-Pruefung abgebrochen (bestehender Zustand bleibt unveraendert).",
                );
                self.status_toast = "Hintergrund-Evidence-Pruefung abgebrochen".into();
            }
            OptimizeAction::RunWorkholdingMultiFidelity => {
                let _ = self.submit_async_workholding_optimization();
            }
            OptimizeAction::CancelBackgroundWorkholding => {
                self.workholding_job_generation =
                    self.workholding_job_generation.wrapping_add(1).max(1);
                if self.in_flight_workholding_job.take().is_some() {
                    self.worker.cancel_current();
                }
                self.workspaces.optimize.mark_workholding_job_cancelled(
                    "Multi-Fidelity Spannmittel-Optimierung abgebrochen.",
                );
                self.status_toast = "Hintergrund-Spannmittel-Optimierung abgebrochen".into();
            }
            OptimizeAction::LoadWorkholdingCandidate(candidate_id) => {
                let _ = self.load_workholding_candidate(&candidate_id);
            }
        }
    }

    /// Clears all document-scoped analysis overlays, active modal reports, section cuts,
    /// pending commands, interactive sketch states, and any unreferenced `.hcproj` temp directory.
    /// Must be called on every document switch so stale overlays never leak across parts.
    #[cfg(test)]
    fn clear_analysis_overlays(&mut self) {
        self.clear_analysis_overlays_keep_temp_dir();
        self.dimxpert.sync_from_part_doc(&self.ctrl.doc);
        self.cleanup_project_temp_dir();
    }

    fn next_sketch_index(&self) -> usize {
        self.ctrl
            .doc
            .features
            .iter()
            .filter(|f| {
                matches!(
                    f.kind,
                    FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                )
            })
            .count()
            + 1
    }

    pub(crate) fn undo_active_sketch(&mut self) -> bool {
        let Some(sid) = self.active_sketch_id else {
            return false;
        };
        let undone = self
            .ctrl
            .doc
            .feature_mut(sid)
            .map(|f| match &mut f.kind {
                FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } => {
                    self.workspaces.sketch.undo(sketch)
                }
                _ => false,
            })
            .unwrap_or(false);
        if undone {
            self.workspaces.sketch.invalidate_solve_cache();
            if self.ctrl.in_transaction() {
                self.ctrl.mark_tx_modified_and_rebuild();
            } else {
                self.ctrl.dirty = true;
                self.ctrl.rebuild();
            }
            self.sync_fem_and_evidence_freshness();
            self.status_toast = "Skizzen-Schritt rueckgaengig (Ctrl+Z)".into();
        } else {
            self.status_toast =
                "Kein weiterer Skizzen-Schritt zum Rueckgaengigmachen (Skizze bleibt offen)".into();
        }
        undone
    }

    pub(crate) fn redo_active_sketch(&mut self) -> bool {
        let Some(sid) = self.active_sketch_id else {
            return false;
        };
        let redone = self
            .ctrl
            .doc
            .feature_mut(sid)
            .map(|f| match &mut f.kind {
                FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } => {
                    self.workspaces.sketch.redo(sketch)
                }
                _ => false,
            })
            .unwrap_or(false);
        if redone {
            self.workspaces.sketch.invalidate_solve_cache();
            if self.ctrl.in_transaction() {
                self.ctrl.mark_tx_modified_and_rebuild();
            } else {
                self.ctrl.dirty = true;
                self.ctrl.rebuild();
            }
            self.sync_fem_and_evidence_freshness();
            self.status_toast = "Skizzen-Schritt wiederhergestellt (Ctrl+Y)".into();
        }
        redone
    }

    fn undo_active_sketch_steps(&mut self, count: usize) -> usize {
        let Some(sid) = self.active_sketch_id else {
            return 0;
        };
        let mut done = 0usize;
        if let Some(f) = self.ctrl.doc.feature_mut(sid) {
            if let FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } =
                &mut f.kind
            {
                while done < count && self.workspaces.sketch.undo(sketch) {
                    done += 1;
                }
            }
        }
        if done > 0 {
            self.workspaces.sketch.invalidate_solve_cache();
            if self.ctrl.in_transaction() {
                self.ctrl.mark_tx_modified_and_rebuild();
            } else {
                self.ctrl.dirty = true;
                self.ctrl.rebuild();
            }
            self.sync_fem_and_evidence_freshness();
            self.status_toast = format!("{done} Skizzen-Schritt(e) rueckgaengig gemacht");
        }
        done
    }

    fn open_existing_sketch_for_edit(&mut self, fid: FeatureId) {
        let Some(name) = self.ctrl.doc.feature(fid).map(|f| f.name.clone()) else {
            return;
        };
        self.awaiting_sketch_plane = false;
        self.banner_hover_plane = None;
        self.cancel_pending_cmd_headless();
        self.ctrl
            .begin_transaction(format!("Skizze bearbeiten: {name}"), Some(fid));
        self.workspaces
            .sketch
            .reset_for_sketch(SketchTool::SelectDrag);
        self.tree_state.selected_feature = Some(fid);
        self.active_sketch_id = Some(fid);
        self.active_sketch_is_new = false;
        self.center_mode = CenterMode::Sketch2D;
        self.ribbon_tab = RibbonTab::Sketch;
        self.status_toast = format!(
            "Bestehende Skizze '{name}' zur Bearbeitung geoeffnet - [OK] Beenden oder Abbrechen"
        );
    }

    fn finish_active_sketch(&mut self) -> Option<FeatureId> {
        let sid = self.active_sketch_id.take()?;
        let was_new = self.active_sketch_is_new;
        self.active_sketch_is_new = false;
        let sketch_conflict_summary =
            self.ctrl
                .doc
                .feature_mut(sid)
                .and_then(|f| match &mut f.kind {
                    FeatureKind::Sketch { sketch, .. }
                    | FeatureKind::SketchOnFace { sketch, .. } => {
                        self.workspaces.sketch.active_conflict_summary(sketch)
                    }
                    _ => None,
                });
        self.workspaces.sketch.clear_history();
        self.workspaces.sketch.invalidate_solve_cache();
        let committed_label = if self.ctrl.in_transaction() {
            let is_noop_existing = !was_new
                && self.ctrl.active_tx.as_ref().is_some_and(|tx| {
                    !tx.modified
                        || hainbuch_core::evidence::ContentHash::from_json(&self.ctrl.doc)
                            == hainbuch_core::evidence::ContentHash::from_json(&tx.snapshot)
                });
            if is_noop_existing {
                // Closing an existing sketch with zero net document delta (including edit -> local
                // sketch Undo -> Finish) must push ZERO CAD Undo entries.
                self.ctrl.rollback_transaction();
                None
            } else {
                self.ctrl.commit_transaction()
            }
        } else {
            self.ctrl.rebuild();
            None
        };
        self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
        self.sync_pmi_from_part_to_drawing();
        self.workspaces.optimize.force_resync();
        self.sync_fem_and_evidence_freshness();
        self.center_mode = CenterMode::Viewport3D;
        self.ribbon_tab = RibbonTab::Features;
        self.tree_state.selected_feature = Some(sid);
        if let Some(err_summary) = self
            .sketch_error_summary(sid)
            .or(sketch_conflict_summary)
            .or_else(|| self.active_invalid_sketch_gate_reason())
        {
            self.status_toast = format!(
                "WARNUNG: Skizze #{sid} beendet, aber fehlerhaft ({err_summary}) — FEM, 2D-Zeichnung & Export blockiert"
            );
        } else if committed_label.is_none() && !was_new {
            self.status_toast = format!("Skizze #{sid} unveraendert geschlossen");
        } else {
            self.status_toast = format!(
                "Skizze #{sid} beendet - waehle jetzt 'Austragen' oder 'Schnitt' im Reiter Features"
            );
        }
        Some(sid)
    }

    fn cancel_active_sketch(&mut self) {
        let Some(sid) = self.active_sketch_id.take() else {
            return;
        };
        let was_new = self.active_sketch_is_new;
        self.active_sketch_is_new = false;
        if let Some(f) = self.ctrl.doc.feature_mut(sid) {
            if let FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } =
                &mut f.kind
            {
                let _ = self.workspaces.sketch.cancel_pending_edits(sketch);
            }
        }
        self.workspaces.sketch.clear_history();
        self.workspaces.sketch.invalidate_solve_cache();
        if self.ctrl.in_transaction() {
            self.ctrl.rollback_transaction();
        } else if was_new {
            let _ = self.ctrl.doc.delete_feature_checked(sid);
            self.ctrl.rebuild();
        }
        self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
        self.sync_pmi_from_part_to_drawing();
        self.workspaces.optimize.force_resync();
        self.sync_fem_and_evidence_freshness();
        self.tree_state.selected_feature = None;
        self.center_mode = CenterMode::Viewport3D;
        self.status_toast = "Skizzenbearbeitung abgebrochen (Bauteil unveraendert)".into();
    }

    /// Isolates standard plane visibility to ONLY `keep_plane` (hiding all other standard planes)
    /// once the user chooses a plane or face. All standard planes automatically reappear whenever
    /// the user asks for another plane (`Neue Skizze` / `Skizzenebene aendern`).
    fn isolate_standard_plane_visibility(&mut self, keep_plane: Option<BasePlane>) {
        for bp in [
            BasePlane::Front,
            BasePlane::Back,
            BasePlane::Top,
            BasePlane::Bottom,
            BasePlane::Right,
            BasePlane::Left,
        ] {
            let vis = keep_plane == Some(bp);
            self.ctrl.doc.set_standard_plane_visible(bp, vis);
            if let Some(rp) = self
                .ctrl
                .resolved_planes
                .iter_mut()
                .find(|p| p.base_plane == Some(bp))
            {
                rp.visible = vis;
            }
        }
        self.ctrl.refresh_provenance_hashes_after_visual_edit();
    }

    /// Cancels and clears any active pending feature command when no `egui::Context` is available
    /// (stopping its background preview worker immediately so no late stale job can survive).
    fn cancel_pending_cmd_headless(&mut self) {
        if let Some(mut cmd) = self.pending_cmd.take() {
            cmd.invalidate_for_external_change();
            cmd.cancel_preview();
        }
    }

    /// Cancels and clears any active pending feature command (stopping its background preview
    /// worker and wiping leaked On-Canvas gizmo inline-edit state).
    fn cancel_pending_cmd(&mut self, ctx: &egui::Context) {
        if let Some(mut cmd) = self.pending_cmd.take() {
            cmd.invalidate_for_external_change();
            cmd.cancel_preview();
            for gizmo_kind in 0u8..8u8 {
                let gizmo_id = format!("cad_active_gizmo_v4_{gizmo_kind}_{}", cmd.name);
                crate::viewport::gizmos::clear_drag_gizmo_inline_state(ctx, &gizmo_id);
            }
        }
    }

    /// Returns the 3D ghost preview mesh ONLY when the active `PendingFeatureCmd` preview is
    /// strictly fresh for the live document/B-Rep/TNP identity (`current_preview_mesh_if_fresh`).
    /// Stale, debouncing, computing, cancelled, or error previews NEVER return a ghost mesh.
    pub(crate) fn viewport_ghost_preview(
        &self,
    ) -> (
        Option<std::sync::Arc<hainbuch_kernel::RenderMesh>>,
        u64,
        [f32; 4],
    ) {
        match &self.pending_cmd {
            Some(cmd) => match cmd.current_preview_mesh_if_fresh() {
                Some(mesh) => (
                    Some(std::sync::Arc::clone(mesh)),
                    cmd.preview_revision,
                    cmd.ghost_color(),
                ),
                None => (None, 0, [0.14, 0.72, 0.46, 0.42]),
            },
            None => (None, 0, [0.14, 0.72, 0.46, 0.42]),
        }
    }

    fn create_new_sketch_on_plane(&mut self, plane: BasePlane) {
        self.awaiting_sketch_plane = false;
        self.editing_sketch_plane_for = None;
        self.banner_hover_plane = None;
        self.ctrl.commit_transaction();
        let n = self.next_sketch_index();
        self.ctrl
            .begin_transaction(format!("Neue Skizze{n} ({})", plane.label()), None);
        self.isolate_standard_plane_visibility(Some(plane));
        let id = self.ctrl.doc.push_feature(
            format!("Skizze{n} ({})", plane.label()),
            FeatureKind::Sketch {
                plane: PlaneRef::new(plane, 0.0),
                plane_feature_id: None,
                sketch: Sketch2D::new(),
            },
        );
        if let Some(ref mut tx) = self.ctrl.active_tx {
            tx.feature_id = Some(id);
            tx.modified = true;
        }
        self.camera.align_normal_to_frame(&plane.frame());
        self.tree_state.selected_feature = Some(id);
        self.selected_plane = None;
        self.cancel_pending_cmd_headless();
        self.active_sketch_id = Some(id);
        self.active_sketch_is_new = true;
        self.center_mode = CenterMode::Sketch2D;
        self.ribbon_tab = RibbonTab::Sketch;
        let armed_tool = self.pending_sketch_tool.take().unwrap_or(SketchTool::Line);
        self.workspaces.sketch.reset_for_sketch(armed_tool);
        self.ctrl.rebuild_no_autosave();
        self.status_toast = format!(
            "Neue Skizze{n} auf {} geoeffnet (Werkzeug: {})",
            plane.label(),
            armed_tool.label_de()
        );
    }

    fn create_new_sketch_on_ref_plane(&mut self, ref_plane_id: FeatureId) {
        let Some((rp_name, rp_frame)) = self
            .ctrl
            .doc
            .feature(ref_plane_id)
            .filter(|f| !f.suppressed && matches!(f.kind, FeatureKind::RefPlane { .. }))
            .and_then(|f| {
                self.ctrl
                    .resolved_planes
                    .iter()
                    .find(|p| p.feature_id == Some(ref_plane_id))
                    .map(|p| (f.name.clone(), p.frame))
            })
        else {
            self.status_toast =
                "Keine aktive Benutzer-Referenzebene ausgewaehlt (unterdrueckte/zurueckgerollte Ebenen nicht waehlbar)".into();
            return;
        };
        self.awaiting_sketch_plane = false;
        self.editing_sketch_plane_for = None;
        self.banner_hover_plane = None;
        self.camera.align_normal_to_frame(&rp_frame);
        self.ctrl.commit_transaction();
        let n = self.next_sketch_index();
        self.ctrl
            .begin_transaction(format!("Neue Skizze{n} ({rp_name})"), None);
        self.isolate_standard_plane_visibility(None);
        let id = self.ctrl.doc.push_feature(
            format!("Skizze{n} ({rp_name})"),
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: Some(ref_plane_id),
                sketch: Sketch2D::new(),
            },
        );
        if let Some(ref mut tx) = self.ctrl.active_tx {
            tx.feature_id = Some(id);
            tx.modified = true;
        }
        self.tree_state.selected_feature = Some(id);
        self.selected_plane = None;
        self.cancel_pending_cmd_headless();
        self.active_sketch_id = Some(id);
        self.active_sketch_is_new = true;
        self.center_mode = CenterMode::Sketch2D;
        self.ribbon_tab = RibbonTab::Sketch;
        let armed_tool = self.pending_sketch_tool.take().unwrap_or(SketchTool::Line);
        self.workspaces.sketch.reset_for_sketch(armed_tool);
        self.ctrl.rebuild_no_autosave();
        self.status_toast = format!(
            "Neue parametrische Skizze{n} an Ref-Ebene '{rp_name}' (#{ref_plane_id}) gebunden (Werkzeug: {})",
            armed_tool.label_de()
        );
    }

    fn plane_frame_for_face(&self, fid: u32) -> Option<hainbuch_kernel::PlaneFrame> {
        if let Some(frame) = self
            .ctrl
            .solid
            .as_ref()
            .and_then(|s| s.planar_face_frame(fid))
        {
            return Some(frame);
        }
        let f = self
            .ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.id == fid && f.is_planar)?;
        let n = glam::DVec3::new(f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64)
            .normalize_or_zero();
        if n.length_squared() < 0.5 {
            return None;
        }
        let up_ref = if n.y.abs() < 0.9 {
            glam::DVec3::Y
        } else {
            glam::DVec3::NEG_Z
        };
        let u = up_ref.cross(n).normalize_or_zero();
        let v = n.cross(u).normalize_or_zero();
        Some(hainbuch_kernel::PlaneFrame {
            origin: f.centroid_world_f64(),
            u_axis: u.to_array(),
            v_axis: v.to_array(),
            normal: n.to_array(),
        })
    }

    fn plane_display_name(&self, target: PlaneTarget) -> String {
        match target {
            PlaneTarget::Standard(bp) => bp.label().to_string(),
            PlaneTarget::Feature(fid) => self
                .ctrl
                .resolved_planes
                .iter()
                .find(|p| p.feature_id == Some(fid))
                .map(|p| p.name.clone())
                .or_else(|| self.ctrl.doc.feature(fid).map(|f| f.name.clone()))
                .unwrap_or_else(|| format!("Ref-Ebene #{fid}")),
        }
    }

    fn plane_hover_badge_text(&self, target: PlaneTarget) -> String {
        match target {
            PlaneTarget::Standard(BasePlane::Front) => "Ebene: Vorne (+Z)".into(),
            PlaneTarget::Standard(BasePlane::Back) => "Ebene: Hinten (-Z)".into(),
            PlaneTarget::Standard(BasePlane::Top) => "Ebene: Oben (+Y)".into(),
            PlaneTarget::Standard(BasePlane::Bottom) => "Ebene: Unten (-Y)".into(),
            PlaneTarget::Standard(BasePlane::Right) => "Ebene: Rechts (+X)".into(),
            PlaneTarget::Standard(BasePlane::Left) => "Ebene: Links (-X)".into(),
            PlaneTarget::Feature(fid) => {
                format!("Ref-Ebene: {} (#{fid})", self.plane_display_name(target))
            }
        }
    }

    fn is_plane_persistently_visible(&self, target: PlaneTarget) -> bool {
        match target {
            PlaneTarget::Standard(bp) => self.ctrl.doc.is_standard_plane_visible(bp),
            PlaneTarget::Feature(fid) => self
                .ctrl
                .doc
                .feature(fid)
                .map(|f| match f.kind {
                    FeatureKind::RefPlane { visible, .. } => visible,
                    _ => false,
                })
                .unwrap_or(false),
        }
    }

    fn set_plane_visibility(&mut self, target: PlaneTarget, vis: bool) {
        if self.is_plane_persistently_visible(target) != vis {
            self.ctrl.push_undo_atomic();
        }
        match target {
            PlaneTarget::Standard(bp) => {
                self.ctrl.doc.set_standard_plane_visible(bp, vis);
                if let Some(rp) = self
                    .ctrl
                    .resolved_planes
                    .iter_mut()
                    .find(|p| p.base_plane == Some(bp))
                {
                    rp.visible = vis;
                }
                self.ctrl.dirty = true;
            }
            PlaneTarget::Feature(fid) => {
                if let Some(f) = self.ctrl.doc.feature_mut(fid) {
                    if let FeatureKind::RefPlane { visible, .. } = &mut f.kind {
                        *visible = vis;
                    }
                }
                if let Some(rp) = self
                    .ctrl
                    .resolved_planes
                    .iter_mut()
                    .find(|p| p.feature_id == Some(fid))
                {
                    rp.visible = vis;
                }
                self.ctrl.dirty = true;
            }
        }
        if vis {
            self.show_planes = true;
        }
        let pname = self.plane_display_name(target);
        self.status_toast = if vis {
            format!("'{pname}' eingeblendet")
        } else {
            format!("'{pname}' ausgeblendet")
        };
    }

    fn toggle_plane_visibility(&mut self, target: PlaneTarget) {
        let next = !self.is_plane_persistently_visible(target);
        self.set_plane_visibility(target, next);
    }

    fn start_offset_plane_from_target(&mut self, target: PlaneTarget) {
        self.awaiting_sketch_plane = false;
        self.banner_hover_plane = None;
        self.ctrl.commit_transaction();
        self.center_mode = CenterMode::Viewport3D;
        self.panels.show_property_manager = true;
        match target {
            PlaneTarget::Standard(bp) => {
                self.pending_cmd = Some(PendingFeatureCmd::start_ref_plane_offset(
                    bp,
                    None,
                    bp.short_label(),
                    25.0,
                ));
                self.status_toast = format!(
                    "Versatz-Ebene auf {} im PropertyManager geoeffnet - Vorschau pruefen & mit OK bestaetigen",
                    bp.label()
                );
            }
            PlaneTarget::Feature(fid) => {
                let lbl = self.plane_display_name(target);
                self.pending_cmd = Some(PendingFeatureCmd::start_ref_plane_offset(
                    BasePlane::Top,
                    Some(fid),
                    &lbl,
                    25.0,
                ));
                self.status_toast =
                    format!("Abhaengige Versatz-Ebene auf '{lbl}' geoeffnet - mit OK bestaetigen");
            }
        }
    }

    fn align_camera_to_plane(&mut self, target: PlaneTarget) {
        let resolved = self.ctrl.resolved_planes.iter().find(|p| match target {
            PlaneTarget::Standard(bp) => p.base_plane == Some(bp),
            PlaneTarget::Feature(fid) => p.feature_id == Some(fid),
        });
        if let Some((frame, name)) = resolved.map(|rp| (rp.frame, rp.name.clone())) {
            self.camera.transition_to_frame(&frame);
            self.status_toast = format!("Kamera normal zu '{name}' ausgerichtet");
        } else if let PlaneTarget::Standard(bp) = target {
            self.camera.transition_to_frame(&bp.frame());
            self.status_toast = format!("Kamera normal zu '{}' ausgerichtet", bp.label());
        }
    }

    fn resolve_sketch_plane_frame(&self, sketch_id: FeatureId) -> hainbuch_kernel::PlaneFrame {
        let Some(feat) = self.ctrl.doc.feature(sketch_id) else {
            return BasePlane::Top.frame();
        };
        match &feat.kind {
            FeatureKind::Sketch {
                plane,
                plane_feature_id,
                ..
            } => {
                if let Some(pid) = plane_feature_id {
                    if let Some(rp) = self
                        .ctrl
                        .resolved_planes
                        .iter()
                        .find(|p| p.feature_id == Some(*pid))
                    {
                        return rp.frame;
                    }
                }
                plane.to_frame()
            }
            FeatureKind::SketchOnFace {
                face_id,
                fallback_plane,
                ..
            } => self
                .plane_frame_for_face(*face_id)
                .unwrap_or_else(|| fallback_plane.to_frame()),
            _ => BasePlane::Top.frame(),
        }
    }

    fn focus_pivot_on_selection(&mut self, mesh: &hainbuch_kernel::RenderMesh) {
        if let Some(eid) = self.selection.selected_edges.last().copied() {
            if let Some(e) = mesh.edges.iter().find(|e| e.id == eid) {
                self.camera.focus_point_f64(e.midpoint_world_f64());
                self.status_toast = format!("Drehpunkt auf Kante #{eid} gesetzt");
                return;
            }
        }
        if let Some(fid) = self.selection.selected_faces.last().copied() {
            if let Some(f) = mesh.faces.iter().find(|f| f.id == fid) {
                self.camera.focus_point_f64(f.centroid_world_f64());
                self.status_toast = format!("Drehpunkt auf Flaeche #{fid} gesetzt");
                return;
            }
        }
        if let Some(pt) = self.selected_plane {
            if let Some(rp) = self.ctrl.resolved_planes.iter().find(|p| match pt {
                PlaneTarget::Standard(bp) => p.base_plane == Some(bp),
                PlaneTarget::Feature(fid) => p.feature_id == Some(fid),
            }) {
                self.camera.focus_point_f64(rp.frame.origin);
                self.status_toast = format!("Drehpunkt auf '{}' gesetzt", rp.name);
                return;
            }
        }
        self.camera
            .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
        self.status_toast = "Drehpunkt auf Modellmitte zurueckgesetzt".into();
    }

    fn create_sketch_on_face_id(&mut self, face_id: u32) {
        let Some(fmeta) = self
            .ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.id == face_id && f.is_planar)
        else {
            self.status_toast = format!(
                "Ausgewaehlte Flaeche #{face_id} ist nicht planar - bitte eine ebene Flaeche waehlen"
            );
            return;
        };

        let sig = FaceSignature::from(fmeta);
        let fid_num = fmeta.id;
        if let Some(frame) = self.plane_frame_for_face(fid_num) {
            self.camera.align_normal_to_frame(&frame);
        }
        self.awaiting_sketch_plane = false;
        self.editing_sketch_plane_for = None;
        self.banner_hover_plane = None;
        self.ctrl.commit_transaction();
        self.ctrl
            .begin_transaction(format!("Neue Skizze auf Flaeche #{fid_num}"), None);
        self.isolate_standard_plane_visibility(None);
        let id = self.ctrl.doc.push_feature(
            format!("Skizze auf Flaeche #{fid_num}"),
            FeatureKind::SketchOnFace {
                face_id: fid_num,
                face_signature: sig,
                fallback_plane: PlaneRef::new(BasePlane::Top, 0.0),
                sketch: Sketch2D::new(),
            },
        );
        self.ctrl
            .doc
            .auto_bind_tnp_for_feature(id, &self.ctrl.tnp_registry);
        if let Some(ref mut tx) = self.ctrl.active_tx {
            tx.feature_id = Some(id);
            tx.modified = true;
        }
        self.tree_state.selected_feature = Some(id);
        self.selected_plane = None;
        self.cancel_pending_cmd_headless();
        self.active_sketch_id = Some(id);
        self.active_sketch_is_new = true;
        self.center_mode = CenterMode::Sketch2D;
        self.ribbon_tab = RibbonTab::Sketch;
        let armed_tool = self.pending_sketch_tool.take().unwrap_or(SketchTool::Line);
        self.workspaces.sketch.reset_for_sketch(armed_tool);
        self.ctrl.rebuild_no_autosave();
        self.status_toast = format!(
            "Neue Skizze auf planarer Flaeche #{fid_num} erstellt (Werkzeug: {})",
            armed_tool.label_de()
        );
    }

    fn start_edit_sketch_plane(&mut self, fid: FeatureId) {
        let is_sketch = self
            .ctrl
            .doc
            .feature(fid)
            .map(|f| {
                matches!(
                    f.kind,
                    FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                )
            })
            .unwrap_or(false);
        if !is_sketch {
            self.status_toast =
                "Skizzenebene aendern: Bitte zuerst eine Skizze im Modellbaum auswaehlen".into();
            return;
        }
        if self.active_sketch_id.is_some() {
            self.ctrl.commit_transaction();
            self.active_sketch_id = None;
            self.active_sketch_is_new = false;
        }
        self.cancel_pending_cmd_headless();
        self.awaiting_sketch_plane = false;
        self.pending_sketch_tool = None;
        self.banner_hover_plane = None;
        self.editing_sketch_plane_for = Some(fid);
        self.tree_state.selected_feature = Some(fid);
        self.center_mode = CenterMode::Viewport3D;
        self.show_planes = true;
        self.status_toast = format!(
            "Skizzenebene aendern fuer Skizze #{fid}: Klicke Ebene (Vorne/Oben/Rechts/Hinten/Unten/Links), Ref-Ebene oder 3D-Planflaeche"
        );
    }

    /// Re-hosts an existing `Sketch` or `SketchOnFace` feature onto a new standard plane,
    /// reference plane feature, or planar 3D face while preserving all sketch entities,
    /// constraints, and construction lines, pushing exactly 1 Undo snapshot and rebuilding.
    pub(crate) fn change_sketch_plane(
        &mut self,
        fid: FeatureId,
        target: SketchPlaneTarget,
    ) -> bool {
        self.ctrl.commit_transaction();
        let Some(sketch_idx) = self.ctrl.doc.features.iter().position(|f| {
            f.id == fid
                && matches!(
                    f.kind,
                    FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                )
        }) else {
            self.status_toast = format!("Skizze #{fid} nicht gefunden");
            return false;
        };

        // Validate target before capturing undo snapshot or mutating document
        let (target_label, target_frame, face_sig_opt): (
            String,
            Option<hainbuch_kernel::PlaneFrame>,
            Option<FaceSignature>,
        ) = match target {
            SketchPlaneTarget::Base(bp) => (bp.label().to_string(), Some(bp.frame()), None),
            SketchPlaneTarget::RefPlane(ref_fid) => {
                let ref_idx = self.ctrl.doc.features.iter().position(|f| {
                    f.id == ref_fid
                        && !f.suppressed
                        && matches!(f.kind, FeatureKind::RefPlane { .. })
                });
                let Some(ridx) = ref_idx else {
                    self.status_toast =
                        format!("Referenzebene #{ref_fid} nicht verfuegbar oder unterdrueckt");
                    return false;
                };
                if ridx >= sketch_idx {
                    self.status_toast = format!(
                        "Ref-Ebene #{ref_fid} liegt nach Skizze #{fid} im Modellbaum (DAG-Zyklus verhindert)"
                    );
                    return false;
                }
                let frame = self
                    .ctrl
                    .resolved_planes
                    .iter()
                    .find(|p| p.feature_id == Some(ref_fid))
                    .map(|p| p.frame);
                (
                    self.plane_display_name(PlaneTarget::Feature(ref_fid)),
                    frame,
                    None,
                )
            }
            SketchPlaneTarget::PlanarFace(face_id) => {
                if sketch_idx == 0 {
                    self.status_toast = format!(
                        "Skizze #{fid} ist das erste Feature - eine 3D-Planflaeche existiert erst nach einem Volumenkoerper"
                    );
                    return false;
                }
                if let Some(face_key) = self.ctrl.tnp_registry.face_id_to_key.get(&face_id) {
                    let Some(owner_idx) = self
                        .ctrl
                        .doc
                        .features
                        .iter()
                        .position(|f| f.id == face_key.feature_id)
                    else {
                        self.status_toast = format!(
                            "Flaeche #{face_id} verweist auf unbekanntes Ursprungs-Feature #{} (DAG-Schutz)",
                            face_key.feature_id
                        );
                        return false;
                    };
                    if owner_idx >= sketch_idx {
                        self.status_toast = format!(
                            "Flaeche #{face_id} gehoert zu Feature #{} nach Skizze #{fid} (DAG-Zyklus verhindert)",
                            face_key.feature_id
                        );
                        return false;
                    }
                } else if !self.ctrl.tnp_registry.face_id_to_key.is_empty() {
                    self.status_toast = format!(
                        "Flaeche #{face_id} hat keine gueltige Herkunfts-Referenz (DAG-Schutz)"
                    );
                    return false;
                }
                let Some(fmeta) = self
                    .ctrl
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.id == face_id && f.is_planar)
                else {
                    self.status_toast = format!(
                        "Flaeche #{face_id} ist nicht planar oder nicht vorhanden - Skizzenebene unveraendert"
                    );
                    return false;
                };
                let sig = FaceSignature::from(fmeta);
                let frame = self.plane_frame_for_face(face_id);
                (format!("3D-Planflaeche #{face_id}"), frame, Some(sig))
            }
        };

        let pre_snapshot = self.ctrl.doc.clone();
        let existing_sketch = match &mut self.ctrl.doc.features[sketch_idx].kind {
            FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } => {
                std::mem::take(sketch)
            }
            _ => return false,
        };

        self.ctrl.doc.features[sketch_idx].kind = match target {
            SketchPlaneTarget::Base(bp) => FeatureKind::Sketch {
                plane: PlaneRef::new(bp, 0.0),
                plane_feature_id: None,
                sketch: existing_sketch,
            },
            SketchPlaneTarget::RefPlane(ref_fid) => FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                plane_feature_id: Some(ref_fid),
                sketch: existing_sketch,
            },
            SketchPlaneTarget::PlanarFace(face_id) => FeatureKind::SketchOnFace {
                face_id,
                face_signature: face_sig_opt.unwrap_or_default(),
                fallback_plane: PlaneRef::new(BasePlane::Top, 0.0),
                sketch: existing_sketch,
            },
        };

        // Isolate standard plane visibility to ONLY the newly chosen plane (hide all others)
        match target {
            SketchPlaneTarget::Base(bp) => self.isolate_standard_plane_visibility(Some(bp)),
            SketchPlaneTarget::RefPlane(_) | SketchPlaneTarget::PlanarFace(_) => {
                self.isolate_standard_plane_visibility(None);
            }
        }

        // Clear any stale TNP binding before re-hosting; re-bind strictly against the pre-feature
        // upstream solid (never downstream split face IDs from the final solid!).
        self.ctrl.doc.tnp_face_refs.remove(&fid);
        if matches!(target, SketchPlaneTarget::PlanarFace(_)) {
            crate::ui::property_manager::rebind_feature_topo_refs_pre_fid(
                &mut self.ctrl.doc,
                fid,
                &self.ctrl.mesh,
            );
        }

        self.ctrl
            .push_undo_snapshot_labeled(pre_snapshot, format!("Skizzenebene aendern (#{fid})"));
        if let Some(ref mut cmd) = self.pending_cmd {
            cmd.invalidate_for_external_change();
        }
        self.ctrl.rebuild();
        self.editing_sketch_plane_for = None;
        self.banner_hover_plane = None;
        self.selected_plane = None;
        self.tree_state.selected_feature = Some(fid);
        if let Some(frame) = target_frame {
            self.camera.transition_to_frame(&frame);
        }
        self.status_toast = format!("Skizzenebene geaendert -> {target_label}");
        true
    }

    fn create_sketch_on_selected_face(&mut self) {
        // STRICT: never silently substitute an arbitrary planar face when user didn't pick one!
        let primary_f = self.selection.primary_face();
        if primary_f == 0 {
            self.status_toast =
                "Bitte zuerst eine planare 3D-Flaeche am Bauteil anklicken (kein stiller Fallback)"
                    .into();
            return;
        }
        self.create_sketch_on_face_id(primary_f);
    }

    fn start_feature_command(&mut self, cmd_type: PendingFeatureType) {
        if self.active_sketch_id.is_some() {
            self.finish_active_sketch();
        }
        self.awaiting_sketch_plane = false;
        self.banner_hover_plane = None;
        // Commit any open existing-feature edit transaction cleanly before starting a new command
        self.ctrl.commit_transaction();
        let sk_id = self
            .tree_state
            .selected_feature
            .filter(|id| {
                self.ctrl
                    .doc
                    .feature(*id)
                    .map(|f| {
                        matches!(
                            f.kind,
                            FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                        )
                    })
                    .unwrap_or(false)
            })
            .or_else(|| self.ctrl.last_sketch_id());

        let needs_sketch = matches!(
            cmd_type,
            PendingFeatureType::ExtrudeBoss
                | PendingFeatureType::ExtrudeCut
                | PendingFeatureType::RevolveBoss
                | PendingFeatureType::RevolveCut
                | PendingFeatureType::SweepProfile
                | PendingFeatureType::BooleanCombine
        );
        if needs_sketch && sk_id.is_none() {
            self.status_toast =
                "Bitte zuerst eine Skizze erstellen (Reiter 'Skizze' -> Neue Skizze)".into();
            return;
        }

        let needs_solid = matches!(
            cmd_type,
            PendingFeatureType::HoleWizard
                | PendingFeatureType::DeleteFace
                | PendingFeatureType::MoveFace
                | PendingFeatureType::SplitFace
                | PendingFeatureType::DeepHeal
        );
        if needs_solid && self.ctrl.solid.is_none() {
            self.status_toast =
                "Benoetigt zuerst einen 3D-Volumenkoerper (Skizze -> Austragen).".into();
            return;
        }

        let mut cmd = match PendingFeatureCmd::try_start_with_mesh(
            cmd_type,
            sk_id,
            &self.selection.selected_edges,
            &self.selection.selected_faces,
            Some(&self.ctrl.mesh),
        ) {
            Ok(c) => c,
            Err(err_msg) => {
                self.status_toast = err_msg;
                return;
            }
        };
        cmd.update_preview_if_needed_with_tnp(
            &self.ctrl.doc,
            &self.ctrl.resolved_planes,
            self.ctrl.solid.as_ref(),
            Some(&self.ctrl.mesh),
            Some(&self.ctrl.tnp_registry),
        );
        self.status_toast = match cmd.hole_pick_stage {
            Some(HolePickStage::SelectFace) => {
                self.selection.selected_faces.clear();
                self.selection.selected_edges.clear();
                "Bohrung Schritt 1/2: Bitte zuerst eine ebene 3D-Flaeche im Viewport anklicken"
                    .to_string()
            }
            Some(HolePickStage::PlacePoint { face_id }) => {
                self.selection.selected_faces = vec![face_id];
                self.selection.selected_edges.clear();
                format!(
                    "Bohrung Schritt 2/2: Flaeche F{face_id} gewaehlt - jetzt Punkt mit der Maus anklicken"
                )
            }
            _ => format!(
                "{} im PropertyManager geoeffnet - Vorschau pruefen & mit OK bestaetigen",
                cmd_type.title_de()
            ),
        };
        self.panels.show_property_manager = true;
        if self.panels.unified_left_tabs {
            self.panels.select_left_tab(LeftManagerTab::PropertyManager);
        }
        self.cancel_pending_cmd_headless();
        self.pending_cmd = Some(cmd);
    }

    fn commit_pending_feature(&mut self) {
        if let Some(ref cmd) = self.pending_cmd {
            if let Err(err_msg) = cmd.validate_before_commit() {
                self.status_toast = err_msg;
                return;
            }
        }
        let Some(cmd) = self.pending_cmd.take() else {
            return;
        };
        let cmd_name = cmd.name.clone();
        let is_deep_heal = matches!(cmd.kind, FeatureKind::DeepHeal);
        match cmd.commit(&mut self.ctrl) {
            Ok(fid) => {
                self.tree_state.selected_feature = Some(fid);
                self.featureworks_report = None;
                self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
                self.sync_pmi_from_part_to_drawing();
                self.workspaces.optimize.force_resync();
                self.sync_fem_and_evidence_freshness();
                if is_deep_heal {
                    if let Some(ref hr) = self.ctrl.last_heal_report {
                        self.status_toast = format!(
                            "Geometrie geheilt: {} -> {} Flaechen, {} -> {} Kanten",
                            hr.before_faces, hr.after_faces, hr.before_edges, hr.after_edges
                        );
                    } else {
                        self.status_toast =
                            format!("Geometrie geheilt (#{fid}, {:.1} ms)", self.ctrl.rebuild_ms);
                    }
                } else {
                    self.status_toast = format!(
                        "Feature '{cmd_name}' (#{fid}) uebernommen ({:.1} ms)",
                        self.ctrl.rebuild_ms
                    );
                }
            }
            Err(err_msg) => {
                self.status_toast = err_msg;
            }
        }
    }

    fn start_smart_sketch(&mut self) {
        if let Some(pt) = self.selected_plane {
            match pt {
                PlaneTarget::Standard(bp) => self.create_new_sketch_on_plane(bp),
                PlaneTarget::Feature(fid) => self.create_new_sketch_on_ref_plane(fid),
            }
        } else {
            let primary_f = self.selection.primary_face();
            let is_planar_selected = primary_f != 0
                && self
                    .ctrl
                    .mesh
                    .faces
                    .iter()
                    .any(|f| f.id == primary_f && f.is_planar);
            if is_planar_selected {
                self.create_sketch_on_face_id(primary_f);
            } else {
                self.cancel_pending_cmd_headless();
                self.center_mode = CenterMode::Viewport3D;
                self.ribbon_tab = RibbonTab::Sketch;
                self.awaiting_sketch_plane = true;
                self.banner_hover_plane = None;
                self.status_toast = "Ebene oder Planflaeche fuer neue Skizze anklicken (Vorne / Oben / Rechts oder 3D-Flaeche) - [Esc] Abbrechen".into();
            }
        }
    }

    fn align_normal_to_active_target(&mut self) {
        if let Some(pt) = self.selected_plane {
            self.align_camera_to_plane(pt);
            return;
        }
        let pf = self.selection.primary_face();
        if pf != 0 {
            if let Some(frame) = self.plane_frame_for_face(pf) {
                self.camera.transition_to_frame(&frame);
                self.status_toast = format!("Kamera normal zu Flaeche #{pf} ausgerichtet");
                return;
            }
        }
        self.status_toast =
            "Normal auf: bitte zuerst eine Referenzebene oder planare 3D-Flaeche auswaehlen".into();
    }

    fn execute_gesture_command(&mut self, cmd: GestureCommand) {
        match cmd {
            GestureCommand::ViewTop => {
                self.camera.transition_to_standard_view(StandardView::Top);
                self.status_toast = "Mausgeste: Ansicht Oben".into();
            }
            GestureCommand::ViewFront => {
                self.camera.transition_to_standard_view(StandardView::Front);
                self.status_toast = "Mausgeste: Ansicht Vorne".into();
            }
            GestureCommand::ViewRight => {
                self.camera.transition_to_standard_view(StandardView::Right);
                self.status_toast = "Mausgeste: Ansicht Rechts".into();
            }
            GestureCommand::ViewLeft => {
                self.camera.transition_to_standard_view(StandardView::Left);
                self.status_toast = "Mausgeste: Ansicht Links".into();
            }
            GestureCommand::ViewIso => {
                self.camera
                    .transition_to_standard_view(StandardView::Isometric);
                self.status_toast = "Mausgeste: Isometrische Ansicht".into();
            }
            GestureCommand::ZoomToFit => {
                self.camera
                    .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
                self.status_toast = "Mausgeste: In Fenster zoomen".into();
            }
            GestureCommand::ToggleSection => {
                self.section.enabled = !self.section.enabled;
                self.status_toast = if self.section.enabled {
                    "Mausgeste: Schnittansicht aktiviert".into()
                } else {
                    "Mausgeste: Schnittansicht deaktiviert".into()
                };
            }
            GestureCommand::SmartSketch => {
                self.start_smart_sketch();
            }
        }
    }

    fn insert_library_item_by_id(&mut self, item_id: &str) {
        let plane = match self.selected_plane {
            Some(PlaneTarget::Standard(bp)) => PlaneRef::new(bp, 0.0),
            _ => PlaneRef::new(BasePlane::Top, 0.0),
        };
        let sel_face = {
            let pf = self.selection.primary_face();
            if pf != 0 {
                self.ctrl
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.id == pf)
                    .map(|fm| (pf, FaceSignature::from(fm)))
            } else {
                None
            }
        };
        let pre_snap = self.ctrl.doc.clone();
        match hainbuch_core::library::insert_library_item(
            &mut self.ctrl.doc,
            item_id,
            plane,
            sel_face,
        ) {
            Ok(fids) => {
                self.awaiting_sketch_plane = false;
                self.pending_sketch_tool = None;
                self.ctrl
                    .push_undo_snapshot_labeled(pre_snap, format!("Norm-Baustein: {item_id}"));
                if let Some(&last_id) = fids.last() {
                    self.tree_state.selected_feature = Some(last_id);
                }
                self.cancel_pending_cmd_headless();
                self.ctrl.rebuild();
                self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
                self.featureworks_report = None;
                self.sync_pmi_from_part_to_drawing();
                self.workspaces.optimize.force_resync();
                self.sync_fem_and_evidence_freshness();
                self.status_toast = format!(
                    "Norm-Baustein '{item_id}' eingefuegt ({} Feature(s))",
                    fids.len()
                );
            }
            Err(e) => {
                self.status_toast = format!("Design Library Fehler: {e}");
            }
        }
    }

    /// Unified document loader used by File -> Open, File -> Open Project Package,
    /// Task Pane File Explorer, drag-and-drop / Finder open, and CLI startup file opening.
    /// Handles `.hcad`/`.hcpart`, `.hcproj`, `.hcasm`, `.hcdrw`, `.step`/`.stp`, `.iges`/`.igs`,
    /// `.brep`/`.brp`, and `.stl` uniformly with full cross-document state cleanup.
    fn open_part_or_project_path(&mut self, path: &std::path::Path) {
        match StartupFileKind::from_path(path) {
            StartupFileKind::Project => {
                let extract_dir = create_unique_project_extract_dir();
                match ProjectPackage::recover_and_open_hcproj(path, &extract_dir) {
                    Ok((mut pkg, report)) => {
                        self.clear_analysis_overlays_keep_temp_dir();
                        self.center_mode = CenterMode::Viewport3D;
                        self.ribbon_tab = RibbonTab::Features;
                        self.selection.clear();
                        self.selected_plane = None;
                        self.appearance_override_rgb = None;
                        self.appearance_override_pbr = None;
                        self.workspaces.drawing =
                            crate::workspaces::drawing::DrawingWorkspaceState::default();
                        if let Some(mut drw) = pkg.drawing {
                            if pkg.part.pmi_datums.is_empty() && !drw.datum_tags.is_empty() {
                                pkg.part.pmi_datums = drw.datum_tags.clone();
                            } else if !pkg.part.pmi_datums.is_empty() {
                                drw.datum_tags = pkg.part.pmi_datums.clone();
                            }
                            if pkg.part.pmi_gdt.is_empty() && !drw.gdt_callouts.is_empty() {
                                pkg.part.pmi_gdt = drw.gdt_callouts.clone();
                            } else if !pkg.part.pmi_gdt.is_empty() {
                                drw.gdt_callouts = pkg.part.pmi_gdt.clone();
                            }
                            self.workspaces.drawing.drawing_cfg = drw;
                        } else {
                            self.workspaces.drawing.drawing_cfg =
                                fresh_drawing_doc_for_part(&pkg.part);
                        }
                        if let Some(asm) = pkg.assembly {
                            self.workspaces.assembly.load_assembly(asm);
                        } else {
                            self.workspaces.assembly.load_assembly(
                                hainbuch_core::assembly::AssemblyDocument::empty("Baugruppe"),
                            );
                        }
                        self.bump_motion_job_generation_and_cancel_if_active(
                            "Bewegungsstudie beim Oeffnen des Projektpakets zurueckgesetzt.",
                        );
                        let _ = self.workspaces.assembly.sync_motion_freshness();
                        self.last_published_asm_rev = self.workspaces.assembly.revision;
                        self.ctrl
                            .replace_document(pkg.part, None, Some(path.to_path_buf()), true);
                        self.dimxpert.sync_from_part_doc(&self.ctrl.doc);
                        self.sync_drawing_freshness();
                        self.set_project_temp_dir(extract_dir);
                        self.camera
                            .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
                        if let Some(env) = pkg.evidence_envelope {
                            self.restore_persisted_evidence_envelope(env);
                        }
                        let cleaned_temp_count = report.cleaned_temp_files.len();
                        let temp_clause = if cleaned_temp_count > 0 {
                            format!(", {cleaned_temp_count} verwaiste Temp-Datei(en) bereinigt")
                        } else {
                            String::new()
                        };
                        match report.source {
                            ProjectRecoverySource::RestoredFromBackup => {
                                let backup_label = report
                                    .recovered_from
                                    .as_ref()
                                    .and_then(|p| p.file_name())
                                    .map(|n| n.to_string_lossy().to_string())
                                    .unwrap_or_else(|| ".bak".to_string());
                                self.project_open_notice = Some(ProjectOpenNotice {
                                    kind: ProjectOpenNoticeKind::RecoveredFromBackup,
                                    title: "Projektpaket aus Sicherung (.bak) wiederhergestellt"
                                        .into(),
                                    detail: format!(
                                        "'{}' war nach einem abgebrochenen Speichervorgang unvollstaendig und wurde SHA-256-geprueft aus Backup '{}' wiederhergestellt{temp_clause}.",
                                        path.display(),
                                        backup_label
                                    ),
                                    recovered_from: report.recovered_from,
                                    cleaned_temp_count,
                                });
                                self.status_toast = format!(
                                    "WARNUNG: Projektpaket '{}' aus Backup '{}' wiederhergestellt (SHA-256 geprueft{temp_clause})",
                                    path.display(),
                                    backup_label
                                );
                            }
                            ProjectRecoverySource::Primary => {
                                self.project_open_notice = None;
                                self.status_toast = format!(
                                    "Projektpaket '{}' (SHA-256 geprueft{temp_clause}) geladen",
                                    path.display()
                                );
                            }
                        }
                    }
                    Err(e) => {
                        let _ = std::fs::remove_dir_all(&extract_dir);
                        self.project_open_notice = Some(ProjectOpenNotice {
                            kind: ProjectOpenNoticeKind::IntegrityOrOpenError,
                            title: "Projektpaket abgelehnt (Integritaets-/Dateifehler)".into(),
                            detail: format!(
                                "'{}' wurde aus Sicherheits-/Integritaetsgruenden nicht geladen: {e}",
                                path.display()
                            ),
                            recovered_from: None,
                            cleaned_temp_count: 0,
                        });
                        self.status_toast = format!("Projektpaket-Fehler: {e}");
                    }
                }
            }
            StartupFileKind::Part => match PartDocument::load_from_file_with_evidence(path) {
                Ok((loaded, evidence_env)) => {
                    self.project_open_notice = None;
                    self.clear_analysis_overlays_keep_temp_dir();
                    self.center_mode = CenterMode::Viewport3D;
                    self.ribbon_tab = RibbonTab::Features;
                    self.selection.clear();
                    self.selected_plane = None;
                    self.appearance_override_rgb = None;
                    self.appearance_override_pbr = None;
                    self.ctrl
                        .replace_document(loaded, Some(path.to_path_buf()), None, true);
                    self.reset_workspaces_for_standalone_part();
                    self.cleanup_project_temp_dir();
                    self.camera
                        .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
                    self.status_toast = format!("Geoeffnet: {}", path.display());
                    if let Some(env) = evidence_env {
                        self.restore_persisted_evidence_envelope(env);
                    }
                }
                Err(e) => {
                    self.project_open_notice = Some(ProjectOpenNotice {
                        kind: ProjectOpenNoticeKind::IntegrityOrOpenError,
                        title: "Bauteil-Datei abgelehnt (Integritaets-/Dateifehler)".into(),
                        detail: format!(
                            "'{}' wurde aus Sicherheits-/Integritaetsgruenden nicht geladen (aktuelles Dokument bleibt unveraendert): {e}",
                            path.display()
                        ),
                        recovered_from: None,
                        cleaned_temp_count: 0,
                    });
                    self.status_toast = format!("Oeffnen fehlgeschlagen: {e}");
                }
            },
            StartupFileKind::Assembly => {
                match hainbuch_core::assembly::AssemblyDocument::load_from_file(path) {
                    Ok(asm) => {
                        self.project_open_notice = None;
                        self.clear_analysis_overlays_keep_temp_dir();
                        self.dimxpert.sync_from_part_doc(&self.ctrl.doc);
                        self.selection.clear();
                        self.selected_plane = None;
                        let name = asm.name.clone();
                        let n_comp = asm.components.len();
                        self.workspaces.assembly.load_assembly(asm);
                        self.bump_motion_job_generation_and_cancel_if_active(
                            "Bewegungsstudie beim Oeffnen der Baugruppe zurueckgesetzt.",
                        );
                        let _ = self.workspaces.assembly.sync_motion_freshness();
                        self.last_published_asm_rev = self.workspaces.assembly.revision;
                        self.cleanup_project_temp_dir();
                        self.ribbon_tab = RibbonTab::Assembly;
                        self.center_mode = CenterMode::Assembly;
                        self.status_toast = format!(
                            "Baugruppe '{}' ({n_comp} Komp.) geoeffnet: {}",
                            name,
                            path.display()
                        );
                    }
                    Err(e) => {
                        self.project_open_notice = Some(ProjectOpenNotice {
                            kind: ProjectOpenNoticeKind::IntegrityOrOpenError,
                            title: "Baugruppe abgelehnt (Integritaets-/Dateifehler)".into(),
                            detail: format!(
                                "'{}' wurde aus Sicherheits-/Integritaetsgruenden nicht geladen (aktuelles Dokument bleibt unveraendert): {e}",
                                path.display()
                            ),
                            recovered_from: None,
                            cleaned_temp_count: 0,
                        });
                        self.status_toast = format!("Baugruppe oeffnen fehlgeschlagen: {e}");
                    }
                }
            }
            StartupFileKind::Drawing => match std::fs::read_to_string(path) {
                Ok(raw) => match hainbuch_core::drawing::DrawingDocument::from_json_str(&raw) {
                    Ok(drw) => {
                        self.project_open_notice = None;
                        self.clear_analysis_overlays_keep_temp_dir();
                        let title = drw.title.clone();
                        self.ctrl.doc.pmi_datums = drw.datum_tags.clone();
                        self.ctrl.doc.pmi_gdt = drw.gdt_callouts.clone();
                        self.workspaces.drawing.drawing_cfg = drw;
                        self.workspaces.drawing.drawing_out = None;
                        self.dimxpert.sync_from_part_doc(&self.ctrl.doc);
                        self.sync_drawing_freshness();
                        self.ribbon_tab = RibbonTab::Drawing;
                        self.center_mode = CenterMode::Drawing;
                        self.status_toast =
                            format!("Zeichnung '{}' geoeffnet: {}", title, path.display());
                    }
                    Err(e) => {
                        self.status_toast = format!("Zeichnung oeffnen fehlgeschlagen: {e}");
                    }
                },
                Err(e) => {
                    self.status_toast = format!("Zeichnung lesen fehlgeschlagen: {e}");
                }
            },
            StartupFileKind::ExternalCad => {
                if !path.is_file() {
                    self.status_toast = format!("CAD-Datei nicht gefunden: {}", path.display());
                    return;
                }
                self.project_open_notice = None;
                self.clear_analysis_overlays_keep_temp_dir();
                let stem = path
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .filter(|s| !s.is_empty())
                    .unwrap_or("Import")
                    .to_string();
                let fname = path
                    .file_name()
                    .map(|s| s.to_string_lossy().to_string())
                    .unwrap_or_else(|| "Import.step".into());
                let mut doc = PartDocument::empty(&stem);
                let id = doc.push_feature(
                    fname.clone(),
                    FeatureKind::ImportedStep {
                        path: path.to_path_buf(),
                    },
                );
                self.center_mode = CenterMode::Viewport3D;
                self.ribbon_tab = RibbonTab::Features;
                self.selection.clear();
                self.selected_plane = None;
                self.appearance_override_rgb = None;
                self.appearance_override_pbr = None;
                self.ctrl.replace_document(doc, None, None, true);
                let pmi_note = self.hydrate_step_pmi_if_applicable(path);
                self.reset_workspaces_for_standalone_part();
                self.tree_state.selected_feature = Some(id);
                self.cleanup_project_temp_dir();
                self.camera
                    .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
                self.status_toast = format!(
                    "CAD-Modell '{fname}' importiert{pmi_note} (Tipp: als .hcproj speichern)"
                );
            }
            StartupFileKind::Unsupported => {
                self.status_toast = format!("Nicht unterstuetztes Dateiformat: {}", path.display());
            }
        }
    }

    pub(crate) fn handle_dropped_files(&mut self, dropped_files: &[egui::DroppedFile]) -> bool {
        if dropped_files.is_empty() {
            return false;
        }
        let chosen = dropped_files
            .iter()
            .filter_map(|df| df.path.as_deref())
            .find(|p| StartupFileKind::from_path(p) != StartupFileKind::Unsupported)
            .or_else(|| dropped_files.iter().find_map(|df| df.path.as_deref()));
        if let Some(path) = chosen {
            let p = path.to_path_buf();
            self.open_part_or_project_path(&p);
            true
        } else {
            false
        }
    }

    fn hydrate_step_pmi_if_applicable(&mut self, path: &std::path::Path) -> String {
        let is_step = path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp"));
        if !is_step || self.ctrl.solid.is_none() || self.ctrl.mesh.faces.is_empty() {
            return String::new();
        }
        let mut notes: Vec<String> = Vec::new();
        match self.ctrl.doc.hydrate_step_semantic_pmi(
            path,
            &self.ctrl.mesh,
            &self.ctrl.tnp_registry,
        ) {
            Ok(rep) => {
                if rep.hydrated_datums > 0
                    || rep.hydrated_gdt > 0
                    || rep.hydrated_dimensions > 0
                    || rep.unsupported_or_complex_count > 0
                {
                    if rep.is_release_grade_complete {
                        notes.push(format!(
                            "AP242 PMI hydriert: {} Bezuege, {} GD&T [{} Mod.], {} Masse (SI)",
                            rep.hydrated_datums,
                            rep.hydrated_gdt,
                            rep.hydrated_gdt_modifiers,
                            rep.hydrated_dimensions
                        ));
                    } else {
                        notes.push(format!(
                            "AP242 PMI hydriert: {} Bezuege, {} GD&T [{} Mod.], {} Masse ({} komplexe/ungeloeste Hinweise)",
                            rep.hydrated_datums,
                            rep.hydrated_gdt,
                            rep.hydrated_gdt_modifiers,
                            rep.hydrated_dimensions,
                            rep.unsupported_or_complex_count
                        ));
                    }
                }
            }
            Err(_) => {
                self.ctrl.doc.record_step_import_provenance_from_file(path);
            }
        }
        if let Some(prov) = self
            .ctrl
            .doc
            .step_import_provenance
            .iter()
            .find(|p| p.supplemental_geometry_omitted_from_primary_solid)
        {
            let names = if prov.supplemental_entity_names.is_empty() {
                "Hilfsflaechen".to_string()
            } else {
                prov.supplemental_entity_names.join(", ")
            };
            notes.push(format!(
                "{} abgetrennte Konstruktions-Shell(s) [{names}] ({:.2} mm²) nicht im Hauptkoerper (Provenienz gesichert)",
                prov.supplemental_shell_count, prov.supplemental_area_mm2
            ));
        }
        if notes.is_empty() {
            String::new()
        } else {
            format!(" — {}", notes.join("; "))
        }
    }

    /// Exports the current Desktop `PartDocument` + solid to STEP AP242 + semantic PMI via the
    /// unified fail-closed [`hainbuch_core::drawing::export_document_step_ap242_with_fidelity`]
    /// pipeline.
    ///
    /// - When `allow_lossy` is `false` (default release-grade policy), export is refused BEFORE
    ///   creating or writing any file if ANY PMI datum, GD&T callout, modifier, dimensional
    ///   tolerance, product-wide callout, or separated supplemental geometry cannot be exported
    ///   losslessly.
    /// - When `allow_lossy` is `true`, performs an explicit exploratory export and surfaces the
    ///   exact quantified semantic-loss warning visibly in `self.status_toast`.
    pub(crate) fn export_step_ap242_to_path(
        &mut self,
        p: &std::path::Path,
        allow_lossy: bool,
    ) -> Result<hainbuch_core::drawing::StepPmiExportReport, String> {
        self.export_production_cad_gate("STEP AP242")?;
        self.ctrl
            .doc
            .sync_pmi_bindings(&self.ctrl.mesh, &self.ctrl.tnp_registry);
        self.workspaces.drawing.drawing_cfg.datum_tags = self.ctrl.doc.pmi_datums.clone();
        self.workspaces.drawing.drawing_cfg.gdt_callouts = self.ctrl.doc.pmi_gdt.clone();
        let Some(ref solid) = self.ctrl.solid else {
            let msg = "Kein gueltiger 3D-Koerper fuer STEP-AP242-Export vorhanden".to_string();
            self.status_toast = format!("STEP-AP242-Export fehlgeschlagen: {msg}");
            return Err(msg);
        };
        let drw = hainbuch_core::drawing::generate_drawing(
            &self.ctrl.doc,
            solid,
            &self.ctrl.mesh,
            &self.ctrl.mass_props,
            self.ctrl.mass_grams,
            &self.workspaces.drawing.drawing_cfg,
        );
        let policy = if allow_lossy {
            hainbuch_core::drawing::StepAp242ExportFidelityPolicy::ExploratoryAllowLoss
        } else {
            hainbuch_core::drawing::StepAp242ExportFidelityPolicy::StrictLossless
        };
        match hainbuch_core::drawing::export_document_step_ap242_with_fidelity(
            &self.ctrl.doc,
            solid,
            &drw,
            p,
            Some(&self.ctrl.tnp_registry),
            false,
            policy,
        ) {
            Ok(rep) => {
                if rep.semantic_loss_report.is_lossless {
                    self.status_toast = format!(
                        "STEP AP242 + PMI verlustfrei exportiert ({} Bezuege, {} GD&T [{} Mod.], {} Dim.): {}",
                        rep.bound_datum_count,
                        rep.bound_gdt_count,
                        rep.bound_gdt_modifier_count,
                        rep.bound_dimension_count,
                        p.display()
                    );
                } else {
                    self.status_toast = format!(
                        "STEP AP242 EXPLORATIV (NICHT VERLUSTFREI!) exportiert — {}: {}",
                        rep.semantic_loss_report.summary,
                        p.display()
                    );
                }
                Ok(rep)
            }
            Err(e) => {
                self.status_toast = format!(
                    "STEP-AP242-Export blockiert (Verlustschutz aktiv, keine Datei geschrieben): {e}"
                );
                Err(e)
            }
        }
    }

    fn import_step_path(&mut self, p: std::path::PathBuf) {
        self.awaiting_sketch_plane = false;
        self.pending_sketch_tool = None;
        self.ctrl.push_undo_atomic();
        let fname = p
            .file_name()
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_else(|| "Import.step".into());
        let step_path_for_pmi = p.clone();
        let id = self
            .ctrl
            .doc
            .push_feature(fname.clone(), FeatureKind::ImportedStep { path: p });
        self.tree_state.selected_feature = Some(id);
        self.ribbon_tab = RibbonTab::Features;
        self.center_mode = CenterMode::Viewport3D;
        self.ctrl.rebuild();
        let pmi_note = self.hydrate_step_pmi_if_applicable(&step_path_for_pmi);
        self.sync_pmi_from_part_to_drawing();
        self.camera
            .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
        self.status_toast = format!(
            "CAD-Modell '{fname}' importiert{pmi_note} (Tipp: als .hcproj speichern fuer portable Einbettung)"
        );
    }

    fn handle_tree_action(&mut self, tree_act: FeatureTreeAction) {
        match tree_act {
            FeatureTreeAction::None => {}
            FeatureTreeAction::NewSketchOnRefPlane(pid) => self.create_new_sketch_on_ref_plane(pid),
            FeatureTreeAction::NewOffsetPlaneFromFeature(pid) => {
                self.start_offset_plane_from_target(PlaneTarget::Feature(pid));
            }
            FeatureTreeAction::AlignCameraNormalToPlane(pt) => {
                self.center_mode = CenterMode::Viewport3D;
                self.align_camera_to_plane(pt);
            }
            FeatureTreeAction::SelectPlane(pt) => {
                if let Some(edit_fid) = self.editing_sketch_plane_for {
                    let target = match pt {
                        PlaneTarget::Standard(bp) => SketchPlaneTarget::Base(bp),
                        PlaneTarget::Feature(rf) => SketchPlaneTarget::RefPlane(rf),
                    };
                    self.change_sketch_plane(edit_fid, target);
                } else if self.awaiting_sketch_plane {
                    match pt {
                        PlaneTarget::Standard(bp) => self.create_new_sketch_on_plane(bp),
                        PlaneTarget::Feature(fid) => self.create_new_sketch_on_ref_plane(fid),
                    }
                } else {
                    self.selected_plane = Some(pt);
                }
            }
            FeatureTreeAction::OpenSketchEditor(fid) => {
                self.open_existing_sketch_for_edit(fid);
            }
            FeatureTreeAction::EditSketchPlane(fid) => {
                self.start_edit_sketch_plane(fid);
            }
            FeatureTreeAction::SelectBody => {
                self.selection.clear();
                self.selected_plane = None;
                self.selection.body_selected = true;
            }
            FeatureTreeAction::SelectFace(fid) => {
                self.center_mode = CenterMode::Viewport3D;
                self.selection.clear();
                self.selected_plane = None;
                self.selection.selected_faces.push(fid);
                self.status_toast = format!("Flaeche #{fid} im 3D-Viewport markiert");
            }
            FeatureTreeAction::Toast(msg) => self.status_toast = msg,
        }
    }

    fn export_sheet_metal_flat_pattern(&mut self, specific_fid: Option<FeatureId>, as_svg: bool) {
        let part = specific_fid
            .or(self.tree_state.selected_feature)
            .and_then(|fid| self.ctrl.doc.feature(fid))
            .and_then(|f| match &f.kind {
                FeatureKind::SheetMetal { part } => Some(part.clone()),
                _ => None,
            })
            .or_else(|| {
                self.ctrl
                    .doc
                    .features
                    .iter()
                    .rev()
                    .find_map(|f| match &f.kind {
                        FeatureKind::SheetMetal { part } if !f.suppressed => Some(part.clone()),
                        _ => None,
                    })
            });
        let Some(sm_part) = part else {
            self.status_toast =
                "Kein aktives Blech-Feature im Bauteil fuer Abwicklung gefunden".into();
            return;
        };
        let fp = match hainbuch_core::sheet_metal::compute_flat_pattern(&sm_part) {
            Ok(fp) => fp,
            Err(err) => {
                self.status_toast = format!("Blech-Abwicklung fehlgeschlagen: {err}");
                return;
            }
        };
        let (ext, filter_name, content) = if as_svg {
            (
                "svg",
                "Blechabwicklung SVG",
                hainbuch_core::sheet_metal::export_flat_pattern_svg(&fp),
            )
        } else {
            (
                "dxf",
                "Laser-DXF Abwicklung",
                hainbuch_core::sheet_metal::export_flat_pattern_dxf(&fp),
            )
        };
        if let Some(path) = rfd::FileDialog::new()
            .set_file_name(format!("{}_abwicklung.{ext}", self.ctrl.doc.name))
            .add_filter(filter_name, &[ext])
            .save_file()
        {
            match std::fs::write(&path, content) {
                Ok(()) => {
                    self.status_toast = format!(
                        "Abwicklung ({:.1} x {:.1} mm) exportiert: {}",
                        fp.flat_width_mm,
                        fp.flat_height_mm,
                        path.display()
                    );
                }
                Err(e) => {
                    self.status_toast = format!("Abwicklung-Export fehlgeschlagen: {e}");
                }
            }
        }
    }

    fn handle_property_action(&mut self, ctx: &egui::Context, prop_act: PropertyAction) {
        match prop_act {
            PropertyAction::None => {}
            PropertyAction::CommitPendingFeature => {
                self.commit_pending_feature();
                if self.panels.unified_left_tabs && self.pending_cmd.is_none() {
                    self.panels.active_left_tab = LeftManagerTab::FeatureManager;
                }
            }
            PropertyAction::CancelPendingFeature => {
                self.cancel_pending_cmd(ctx);
                if self.panels.unified_left_tabs {
                    self.panels.active_left_tab = LeftManagerTab::FeatureManager;
                }
                self.status_toast = "Feature-Erstellung abgebrochen".into();
            }
            PropertyAction::OpenSketchEditor(fid) => {
                self.open_existing_sketch_for_edit(fid);
            }
            PropertyAction::StartEditSketchPlane(fid) => {
                self.start_edit_sketch_plane(fid);
            }
            PropertyAction::ChangeSketchPlane { feature_id, target } => {
                self.change_sketch_plane(feature_id, target);
            }
            PropertyAction::ExportSheetMetalDxf(fid) => {
                self.export_sheet_metal_flat_pattern(Some(fid), false);
            }
            PropertyAction::HighlightEdge(eid) => {
                self.selection.clear();
                self.selection.selected_edges.push(eid);
                self.status_toast = format!("Betroffene Kante #{eid} im 3D-Viewport hervorgehoben");
            }
            PropertyAction::HighlightFace(fid) => {
                self.selection.clear();
                self.selection.selected_faces.push(fid);
                self.status_toast =
                    format!("Betroffene Flaeche #{fid} im 3D-Viewport hervorgehoben");
            }
            PropertyAction::Toast(msg) => self.status_toast = msg,
        }
    }

    fn handle_ribbon_action(&mut self, ctx: &egui::Context, act: RibbonAction) {
        match act {
            RibbonAction::None => {}
            RibbonAction::StartFeatureCmd(t) => self.start_feature_command(t),
            RibbonAction::NewSketchSmart => self.start_smart_sketch(),
            RibbonAction::CancelSketchPlaneSelection => {
                self.awaiting_sketch_plane = false;
                self.editing_sketch_plane_for = None;
                self.pending_sketch_tool = None;
                self.banner_hover_plane = None;
                self.status_toast = "Skizzen-Ebenenauswahl abgebrochen".into();
            }
            RibbonAction::NewSketchOnPlane(p) => self.create_new_sketch_on_plane(p),
            RibbonAction::EditSelectedSketchPlane => {
                let target_sk = self.active_sketch_id.or_else(|| {
                    self.tree_state.selected_feature.filter(|fid| {
                        self.ctrl
                            .doc
                            .feature(*fid)
                            .map(|f| {
                                matches!(
                                    f.kind,
                                    FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                                )
                            })
                            .unwrap_or(false)
                    })
                });
                if let Some(fid) = target_sk {
                    self.start_edit_sketch_plane(fid);
                } else {
                    self.status_toast = "Bitte zuerst eine Skizze im Modellbaum auswaehlen".into();
                }
            }
            RibbonAction::SelectSketchTool(tool) => {
                if self.active_sketch_id.is_some() && self.center_mode == CenterMode::Sketch2D {
                    self.workspaces.sketch.set_tool(tool);
                    self.status_toast = format!("Skizzenwerkzeug: {}", tool.label_de());
                } else {
                    self.pending_sketch_tool = Some(tool);
                    self.start_smart_sketch();
                    if self.awaiting_sketch_plane {
                        self.status_toast = format!(
                            "Waehle eine Ebene im 3D-Viewport fuer Skizze mit Werkzeug '{}'",
                            tool.label_de()
                        );
                    }
                }
            }
            RibbonAction::ToggleSketchConstruction => {
                if let Some(sid) = self.active_sketch_id {
                    let ids = self.workspaces.sketch.selected_entities.clone();
                    if ids.is_empty() {
                        self.status_toast =
                            "Bitte zuerst ein oder mehrere Skizzenelemente auswaehlen".into();
                    } else {
                        let toggled = self
                            .ctrl
                            .doc
                            .feature_mut(sid)
                            .map(|f| match &mut f.kind {
                                FeatureKind::Sketch { sketch, .. }
                                | FeatureKind::SketchOnFace { sketch, .. } => {
                                    let before = sketch.clone();
                                    let cnt = toggle_construction_for_entities(sketch, &ids);
                                    if cnt > 0 {
                                        self.workspaces.sketch.push_undo_snapshot(before);
                                    }
                                    cnt
                                }
                                _ => 0,
                            })
                            .unwrap_or(0);
                        if toggled > 0 {
                            if self.ctrl.in_transaction() {
                                self.ctrl.mark_tx_modified_and_rebuild();
                            } else {
                                self.ctrl.dirty = true;
                                self.ctrl.rebuild();
                            }
                            self.status_toast = format!(
                                "{toggled} Element(e) zwischen Hilfslinie und Linie umgeschaltet"
                            );
                        } else {
                            self.status_toast =
                                "Keine umschaltbaren Skizzenelemente gewaehlt".into();
                        }
                    }
                }
            }
            RibbonAction::FinishActiveSketch => {
                self.finish_active_sketch();
            }
            RibbonAction::FinishSketchAndFeature(ft) => {
                if self.finish_active_sketch().is_some() {
                    self.start_feature_command(ft);
                }
            }
            RibbonAction::CancelActiveSketch => {
                self.cancel_active_sketch();
            }
            RibbonAction::NewSketchOnSelectedRefPlane => {
                let target_rp = match self.selected_plane {
                    Some(PlaneTarget::Feature(fid)) => Some(fid),
                    _ => self
                        .tree_state
                        .selected_feature
                        .filter(|id| {
                            self.ctrl
                                .doc
                                .feature(*id)
                                .map(|f| matches!(f.kind, FeatureKind::RefPlane { .. }))
                                .unwrap_or(false)
                        })
                        .or_else(|| {
                            self.ctrl
                                .doc
                                .features
                                .iter()
                                .rev()
                                .find(|f| matches!(f.kind, FeatureKind::RefPlane { .. }))
                                .map(|f| f.id)
                        }),
                };
                if let Some(pid) = target_rp {
                    self.create_new_sketch_on_ref_plane(pid);
                } else {
                    self.status_toast =
                        "Keine Benutzer-Referenzebene vorhanden - erstelle zuerst eine unter Features -> Referenz"
                            .into();
                }
            }
            RibbonAction::NewSketchOnFace => self.create_sketch_on_selected_face(),
            RibbonAction::NewEmptyPart => {
                self.clear_analysis_overlays_keep_temp_dir();
                self.selection.clear();
                self.selected_plane = None;
                self.appearance_override_rgb = None;
                self.appearance_override_pbr = None;
                self.show_planes = true;
                self.show_plane_labels = true;
                self.awaiting_sketch_plane = true;
                self.ribbon_tab = RibbonTab::Sketch;
                self.center_mode = CenterMode::Viewport3D;
                self.ctrl
                    .replace_document(Self::default_startup_document(), None, None, true);
                self.reset_workspaces_for_standalone_part();
                self.cleanup_project_temp_dir();
                Self::frame_camera_for_doc(&mut self.camera, &self.ctrl);
                self.status_toast =
                    "Start: Bitte zuerst eine Ebene im 3D-Fenster waehlen (Vorne / Oben / Rechts)"
                        .into();
            }
            RibbonAction::LoadSampleFlange => {
                self.clear_analysis_overlays_keep_temp_dir();
                self.center_mode = CenterMode::Viewport3D;
                self.ribbon_tab = RibbonTab::Features;
                self.selection.clear();
                self.selected_plane = None;
                self.appearance_override_rgb = None;
                self.appearance_override_pbr = None;
                self.ctrl.replace_document(
                    PartDocument::sample_hainbuch_flange(),
                    None,
                    None,
                    true,
                );
                self.reset_workspaces_for_standalone_part();
                self.cleanup_project_temp_dir();
                self.camera
                    .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
                self.status_toast = "HAINBUCH Spannflansch DN110 geladen".into();
            }
            RibbonAction::OpenHcad => {
                if let Some(p) = rfd::FileDialog::new()
                    .add_filter(
                        "Hainbuch CAD (Teil / Projekt / Baugruppe / Zeichnung / CAD)",
                        &[
                            "hcad", "hcpart", "hcproj", "hcasm", "hcdrw", "step", "stp", "iges",
                            "igs", "brep", "brp", "stl", "json",
                        ],
                    )
                    .add_filter("Hainbuch Teil", &["hcad", "hcpart", "json"])
                    .add_filter("Hainbuch Projektpaket", &["hcproj"])
                    .add_filter("Hainbuch Baugruppe", &["hcasm"])
                    .add_filter("Hainbuch Zeichnung", &["hcdrw"])
                    .pick_file()
                {
                    self.open_part_or_project_path(&p);
                }
            }
            RibbonAction::SaveHcad => {
                let target = self.ctrl.current_file.clone().or_else(|| {
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.hcad", self.ctrl.doc.name))
                        .add_filter("Hainbuch CAD", &["hcad"])
                        .save_file()
                });
                if let Some(p) = target {
                    let _ = self.save_hcad_to_path(&p);
                }
            }
            RibbonAction::SaveAsHcad => {
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name(format!("{}.hcad", self.ctrl.doc.name))
                    .add_filter("Hainbuch CAD", &["hcad"])
                    .save_file()
                {
                    if self.save_hcad_to_path(&p).is_ok() {
                        self.status_toast = format!("Gespeichert unter: {}", p.display());
                    }
                }
            }
            RibbonAction::OpenProjectPackage => {
                if let Some(p) = rfd::FileDialog::new()
                    .add_filter("Hainbuch Projektpaket", &["hcproj"])
                    .add_filter(
                        "Hainbuch CAD (Alle Formate)",
                        &[
                            "hcproj", "hcad", "hcpart", "hcasm", "hcdrw", "step", "stp", "iges",
                            "igs", "brep", "brp", "stl", "json",
                        ],
                    )
                    .pick_file()
                {
                    self.open_part_or_project_path(&p);
                }
            }
            RibbonAction::SaveProjectPackage => {
                let default_name = format!("{}.hcproj", self.ctrl.doc.name);
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name(default_name)
                    .add_filter("Hainbuch Projektpaket", &["hcproj"])
                    .save_file()
                {
                    let _ = self.save_hcproj_to_path(&p);
                }
            }
            RibbonAction::ImportStep => {
                if let Some(p) = rfd::FileDialog::new()
                    .add_filter(
                        "CAD-Dateien (STEP/IGES/BREP/STL)",
                        &[
                            "step", "stp", "iges", "igs", "brep", "brp", "stl", "STEP", "STP",
                            "IGES", "IGS", "BREP", "BRP", "STL",
                        ],
                    )
                    .pick_file()
                {
                    self.import_step_path(p);
                }
            }
            RibbonAction::ExportStep => {
                if self.export_production_cad_gate("STEP").is_err() {
                    return;
                }
                if let (Some(solid), Some(p)) = (
                    &self.ctrl.solid,
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.step", self.ctrl.doc.name))
                        .add_filter("STEP AP214", &["step", "stp"])
                        .save_file(),
                ) {
                    match solid.export_step(&p) {
                        Ok(()) => {
                            let mp = solid.mass_properties();
                            let gvp_note = std::fs::read_to_string(&p)
                                .map_err(|e| e.to_string())
                                .and_then(|raw| {
                                    hainbuch_core::step_validation::inject_step_validation_properties(
                                        &raw,
                                        mp.volume_mm3,
                                        mp.surface_area_mm2,
                                        mp.center_of_mass,
                                    )
                                })
                                .and_then(|with_gvp| {
                                    std::fs::write(&p, with_gvp).map_err(|e| e.to_string())
                                });
                            match gvp_note {
                                Ok(()) => {
                                    self.status_toast = format!(
                                        "STEP inkl. CAx-IF GVP exportiert: {}",
                                        p.display()
                                    );
                                }
                                Err(gvp_err) => {
                                    self.status_toast = format!(
                                        "STEP exportiert (CAx-IF GVP Hinweis: {gvp_err}): {}",
                                        p.display()
                                    );
                                }
                            }
                        }
                        Err(e) => self.status_toast = format!("STEP-Export fehlgeschlagen: {e}"),
                    }
                }
            }
            RibbonAction::ExportStl => {
                if self.export_production_cad_gate("STL").is_err() {
                    return;
                }
                if let (Some(solid), Some(p)) = (
                    &self.ctrl.solid,
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.stl", self.ctrl.doc.name))
                        .add_filter("STL Mesh", &["stl"])
                        .save_file(),
                ) {
                    match solid.export_stl(&p, 0.08) {
                        Ok(()) => self.status_toast = format!("STL exportiert: {}", p.display()),
                        Err(e) => self.status_toast = format!("STL-Export fehlgeschlagen: {e}"),
                    }
                }
            }
            RibbonAction::ExportIges => {
                if self.export_production_cad_gate("IGES").is_err() {
                    return;
                }
                if let (Some(solid), Some(p)) = (
                    &self.ctrl.solid,
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.igs", self.ctrl.doc.name))
                        .add_filter("IGES CAD", &["igs", "iges"])
                        .save_file(),
                ) {
                    match solid.export_iges(&p) {
                        Ok(()) => self.status_toast = format!("IGES exportiert: {}", p.display()),
                        Err(e) => self.status_toast = format!("IGES-Export fehlgeschlagen: {e}"),
                    }
                }
            }
            RibbonAction::ExportBrep => {
                if self.export_production_cad_gate("BREP").is_err() {
                    return;
                }
                if let (Some(solid), Some(p)) = (
                    &self.ctrl.solid,
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.brep", self.ctrl.doc.name))
                        .add_filter("OpenCASCADE BREP", &["brep", "brp"])
                        .save_file(),
                ) {
                    match solid.export_brep(&p) {
                        Ok(()) => self.status_toast = format!("BREP exportiert: {}", p.display()),
                        Err(e) => self.status_toast = format!("BREP-Export fehlgeschlagen: {e}"),
                    }
                }
            }
            RibbonAction::ExportObj => {
                if self.export_production_cad_gate("OBJ").is_err() {
                    return;
                }
                if let (Some(solid), Some(p)) = (
                    &self.ctrl.solid,
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.obj", self.ctrl.doc.name))
                        .add_filter("Wavefront OBJ Mesh", &["obj"])
                        .save_file(),
                ) {
                    match solid.export_obj(&p) {
                        Ok(()) => self.status_toast = format!("OBJ exportiert: {}", p.display()),
                        Err(e) => self.status_toast = format!("OBJ-Export fehlgeschlagen: {e}"),
                    }
                }
            }
            RibbonAction::ExportGltf => {
                if self.export_production_cad_gate("glTF").is_err() {
                    return;
                }
                if let (Some(solid), Some(p)) = (
                    &self.ctrl.solid,
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.gltf", self.ctrl.doc.name))
                        .add_filter("glTF 2.0", &["gltf"])
                        .save_file(),
                ) {
                    match solid.export_gltf(&p) {
                        Ok(()) => {
                            self.status_toast = format!("glTF 2.0 exportiert: {}", p.display())
                        }
                        Err(e) => self.status_toast = format!("glTF-Export fehlgeschlagen: {e}"),
                    }
                }
            }
            RibbonAction::Export3mf => {
                if self.export_production_cad_gate("3MF").is_err() {
                    return;
                }
                if let (Some(solid), Some(p)) = (
                    &self.ctrl.solid,
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.3mf", self.ctrl.doc.name))
                        .add_filter("3MF 3D-Druck", &["3mf"])
                        .save_file(),
                ) {
                    let mesh = solid.tessellate(0.10, 0.25);
                    match hainbuch_core::export_3mf::export_mesh_3mf(
                        &mesh,
                        self.ctrl.doc.material,
                        &self.ctrl.doc.name,
                        &p,
                    ) {
                        Ok(rep) => {
                            self.status_toast = format!(
                                "3MF exportiert ({} Dreiecke): {}",
                                rep.triangle_count,
                                p.display()
                            )
                        }
                        Err(e) => self.status_toast = format!("3MF-Export fehlgeschlagen: {e}"),
                    }
                }
            }
            RibbonAction::ExportStepAp242 => {
                if self.export_production_cad_gate("STEP AP242").is_err() {
                    return;
                }
                if self.ctrl.solid.is_some() {
                    if let Some(p) = rfd::FileDialog::new()
                        .set_file_name(format!("{}_ap242.step", self.ctrl.doc.name))
                        .add_filter("STEP AP242 + PMI", &["step", "stp"])
                        .save_file()
                    {
                        let _ = self.export_step_ap242_to_path(&p, false);
                    }
                }
            }
            RibbonAction::ExportFlatPatternDxf => {
                self.export_sheet_metal_flat_pattern(None, false);
            }
            RibbonAction::ExportFlatPatternSvg => {
                self.export_sheet_metal_flat_pattern(None, true);
            }
            RibbonAction::RestoreAutosave => {
                if let Some(sess) = autosave::load_autosave_session() {
                    self.clear_analysis_overlays_keep_temp_dir();
                    self.center_mode = CenterMode::Viewport3D;
                    self.ribbon_tab = RibbonTab::Features;
                    self.selection.clear();
                    self.selected_plane = None;
                    self.appearance_override_rgb = None;
                    self.appearance_override_pbr = None;
                    self.ctrl.replace_document(sess.part, None, None, true);
                    self.reset_workspaces_for_standalone_part();
                    if let Some(asm) = sess.assembly {
                        self.workspaces.assembly.load_assembly(asm);
                        self.bump_motion_job_generation_and_cancel_if_active(
                            "Bewegungsstudie bei Autosave-Wiederherstellung zurueckgesetzt.",
                        );
                        let _ = self.workspaces.assembly.sync_motion_freshness();
                        self.last_published_asm_rev = self.workspaces.assembly.revision;
                    }
                    if let Some(drw) = sess.drawing {
                        self.workspaces.drawing.drawing_cfg = drw;
                        self.workspaces.drawing.drawing_out = None;
                    }
                    self.sync_drawing_freshness();
                    self.cleanup_project_temp_dir();
                    self.camera
                        .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
                    self.status_toast =
                        "Autosave-Sitzung (Teil/Baugruppe/Zeichnung) wiederhergestellt".into();
                } else {
                    self.status_toast = "Keine Autosave-Datei vorhanden".into();
                }
            }
            RibbonAction::QuitApp => {
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
            RibbonAction::ClearSelection => {
                self.selection.clear();
                self.selected_plane = None;
                self.status_toast = "Auswahl aufgehoben".into();
            }
            RibbonAction::SetStandardView(v) => {
                self.center_mode = CenterMode::Viewport3D;
                self.camera.transition_to_standard_view(v);
            }
            RibbonAction::FitView => {
                self.center_mode = CenterMode::Viewport3D;
                Self::frame_camera_for_doc(&mut self.camera, &self.ctrl);
            }
            RibbonAction::ToggleProjection => {
                self.camera.projection = self.camera.projection.toggle();
                self.status_toast = format!("Projektion: {}", self.camera.projection.short_label());
            }
            RibbonAction::SetDisplayMode(m) => {
                self.display_mode = m;
                self.status_toast = format!("Darstellungsart: {}", m.label());
            }
            RibbonAction::ToggleMeshWireframe => {
                self.show_mesh_wireframe = !self.show_mesh_wireframe;
                self.status_toast = if self.show_mesh_wireframe {
                    format!(
                        "Dreiecks-Netz (Wireframe) aktiv ({} Dreiecke)",
                        self.ctrl.mesh.indices.len() / 3
                    )
                } else {
                    "Dreiecks-Netz (Wireframe) ausgeblendet".into()
                };
            }
            RibbonAction::SetMeshQuality(preset) => {
                if self.ctrl.set_mesh_quality_preset(preset) {
                    self.sync_fem_and_evidence_freshness();
                    let tris = self.ctrl.mesh.indices.len() / 3;
                    self.status_toast =
                        format!("Mesh-Qualitaet: {} ({tris} Dreiecke)", preset.label_de());
                }
            }
            RibbonAction::MaterialChanged => {
                self.appearance_override_rgb = None;
                self.appearance_override_pbr = None;
                self.workspaces.optimize.force_resync();
                self.sync_fem_and_evidence_freshness();
                self.status_toast = format!("Werkstoff: {}", self.ctrl.doc.material.name());
            }
            RibbonAction::OpenViewPopup => {
                self.center_mode = CenterMode::Viewport3D;
                self.show_view_popup = true;
            }
            RibbonAction::ToggleMeasure => {
                self.tool = if self.tool == ViewportTool::Measure {
                    ViewportTool::Select
                } else {
                    self.measure_picks.clear();
                    ViewportTool::Measure
                };
            }
            RibbonAction::ToggleMassModal => self.show_mass_modal = !self.show_mass_modal,
            RibbonAction::ToggleProfilerModal => {
                self.show_profiler_modal = !self.show_profiler_modal;
            }
            RibbonAction::ToggleFeatureWorksModal => {
                self.show_featureworks_modal = !self.show_featureworks_modal;
                if self.show_featureworks_modal {
                    self.featureworks_report = None;
                }
            }
            RibbonAction::OpenVisualDiff => {
                if let Some(ref cur_solid) = self.ctrl.solid {
                    if let Some(path) = rfd::FileDialog::new()
                        .set_title(
                            "Baseline-Revision fuer 3D-Diff waehlen (.hcad / .hcproj / .step)",
                        )
                        .add_filter(
                            "CAD-Revision",
                            &[
                                "hcad", "hcpart", "hcproj", "json", "step", "stp", "iges", "igs",
                                "brep", "brp",
                            ],
                        )
                        .pick_file()
                    {
                        self.visual_diff_rev_counter = self.visual_diff_rev_counter.wrapping_add(1);
                        let baseline_label = path
                            .file_name()
                            .and_then(|n| n.to_str())
                            .unwrap_or("Baseline")
                            .to_string();
                        match self.worker.submit_visual_3d_diff(
                            self.ctrl.doc.clone(),
                            self.ctrl.mesh_revision,
                            cur_solid,
                            path,
                            baseline_label.clone(),
                            self.visual_diff_rev_counter,
                            None,
                        ) {
                            Ok(()) => {
                                self.center_mode = CenterMode::Viewport3D;
                                self.status_toast = format!(
                                    "3D-Revisionsvergleich gegen '{baseline_label}' wird im Hintergrund berechnet..."
                                );
                            }
                            Err(e) => {
                                self.status_toast = format!("3D-Diff Fehler: {e}");
                            }
                        }
                    }
                } else {
                    self.status_toast =
                        "3D-Diff erfordert einen aktiven 3D-Koerper im Viewport".into();
                }
            }
            RibbonAction::ToggleLibraryModal => {
                self.show_library_modal = !self.show_library_modal;
            }
            RibbonAction::OpenParameters => {
                self.ribbon_tab = RibbonTab::Engineering;
                self.center_mode = CenterMode::Parameters;
            }
            RibbonAction::SaveNewConfiguration => {
                self.ctrl.push_undo_labeled("Konfiguration speichern");
                let next_n = self.ctrl.doc.configurations.len() + 1;
                let cname = format!("Konfig {next_n}");
                self.ctrl.doc.save_configuration(cname.clone());
                self.status_toast = format!("Konfiguration '{cname}' gespeichert");
            }
            RibbonAction::ActivateConfiguration(cname) => {
                if self.ctrl.activate_configuration_with_undo(&cname) {
                    self.ctrl.rebuild();
                    self.featureworks_report = None;
                    self.status_toast = format!("Konfiguration '{cname}' aktiviert");
                }
            }
            RibbonAction::ExportConfigCsv => {
                let csv = hainbuch_core::design_table::export_configurations_csv(&self.ctrl.doc);
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name(format!("{}_konfigurationen.csv", self.ctrl.doc.name))
                    .add_filter("CSV-Tabelle", &["csv"])
                    .save_file()
                {
                    match std::fs::write(&p, csv) {
                        Ok(()) => {
                            self.status_toast =
                                format!("CSV-Konfigurationstabelle exportiert: {}", p.display());
                        }
                        Err(e) => {
                            self.status_toast = format!("CSV-Export fehlgeschlagen: {e}");
                        }
                    }
                }
            }
            RibbonAction::ImportConfigCsv => {
                if let Some(p) = rfd::FileDialog::new()
                    .add_filter("CSV-Tabelle", &["csv"])
                    .pick_file()
                {
                    match std::fs::read_to_string(&p) {
                        Ok(csv_text) => {
                            let pre_snap = self.ctrl.doc.clone();
                            match hainbuch_core::design_table::import_configurations_csv(
                                &mut self.ctrl.doc,
                                &csv_text,
                            ) {
                                Ok(rep) => {
                                    self.ctrl.push_undo_snapshot_labeled(
                                        pre_snap,
                                        "CSV-Konfigurationstabelle importieren",
                                    );
                                    self.ctrl.rebuild();
                                    self.featureworks_report = None;
                                    self.status_toast = format!(
                                        "CSV importiert: {} Konfig., {} Parameter",
                                        rep.configs_imported, rep.parameters_mapped
                                    );
                                }
                                Err(e) => {
                                    self.status_toast = format!("CSV-Import fehlgeschlagen: {e}");
                                }
                            }
                        }
                        Err(e) => {
                            self.status_toast = format!("CSV konnte nicht gelesen werden: {e}");
                        }
                    }
                }
            }
            RibbonAction::OpenShortcutsDialog => self.show_shortcuts_modal = true,
            RibbonAction::OpenCommandPalette => self.command_palette.toggle(),
            RibbonAction::SetThemeMode(mode) => {
                self.panels.theme_mode = mode;
                apply_hainbuch_theme_mode(ctx, mode);
                self.applied_theme_mode = mode;
                self.status_toast = format!("Designmodus: {}", mode.label_de());
            }
            RibbonAction::OpenAboutDialog => self.show_about_modal = true,
            RibbonAction::Undo => {
                if self.center_mode == CenterMode::Sketch2D && self.active_sketch_id.is_some() {
                    self.undo_active_sketch();
                } else if self.center_mode == CenterMode::Assembly {
                    if self.workspaces.assembly.undo() {
                        self.bump_motion_job_generation_and_cancel_if_active(
                            "Hintergrund-Bewegungsstudie durch Rueckgaengig abgebrochen.",
                        );
                        let _ = self.workspaces.assembly.sync_motion_freshness();
                        self.status_toast = "Baugruppe: Rueckgaengig (Ctrl+Z)".into();
                    }
                } else {
                    self.cancel_pending_cmd(ctx);
                    if self.ctrl.undo_step() {
                        self.featureworks_report = None;
                        self.sync_pmi_from_part_to_drawing();
                        self.workspaces.parameters.sync_from_doc(&self.ctrl.doc);
                        self.workspaces.optimize.force_resync();
                        self.sync_fem_and_evidence_freshness();
                        self.status_toast = "Rueckgaengig (Ctrl+Z)".into();
                    }
                }
            }
            RibbonAction::UndoSteps(n) => {
                if self.center_mode == CenterMode::Sketch2D && self.active_sketch_id.is_some() {
                    self.undo_active_sketch_steps(n);
                } else if self.center_mode == CenterMode::Assembly {
                    let mut done = 0usize;
                    for _ in 0..n {
                        if self.workspaces.assembly.undo() {
                            done += 1;
                        } else {
                            break;
                        }
                    }
                    if done > 0 {
                        self.bump_motion_job_generation_and_cancel_if_active(
                            "Hintergrund-Bewegungsstudie durch Rueckgaengig abgebrochen.",
                        );
                        let _ = self.workspaces.assembly.sync_motion_freshness();
                        self.status_toast =
                            format!("Baugruppe: {done} Schritt(e) rueckgaengig gemacht");
                    }
                } else {
                    self.cancel_pending_cmd(ctx);
                    let done = self.ctrl.undo_steps(n);
                    if done > 0 {
                        self.featureworks_report = None;
                        self.sync_pmi_from_part_to_drawing();
                        self.workspaces.parameters.sync_from_doc(&self.ctrl.doc);
                        self.workspaces.optimize.force_resync();
                        self.sync_fem_and_evidence_freshness();
                        self.status_toast = format!("{done} Schritt(e) rueckgaengig gemacht");
                    }
                }
            }
            RibbonAction::Redo => {
                if self.center_mode == CenterMode::Sketch2D && self.active_sketch_id.is_some() {
                    self.redo_active_sketch();
                } else if self.center_mode == CenterMode::Assembly {
                    if self.workspaces.assembly.redo() {
                        self.bump_motion_job_generation_and_cancel_if_active(
                            "Hintergrund-Bewegungsstudie durch Wiederherstellen abgebrochen.",
                        );
                        let _ = self.workspaces.assembly.sync_motion_freshness();
                        self.status_toast = "Baugruppe: Wiederhergestellt (Ctrl+Y)".into();
                    }
                } else {
                    self.cancel_pending_cmd(ctx);
                    if self.ctrl.redo_step() {
                        self.featureworks_report = None;
                        self.sync_pmi_from_part_to_drawing();
                        self.workspaces.parameters.sync_from_doc(&self.ctrl.doc);
                        self.workspaces.optimize.force_resync();
                        self.sync_fem_and_evidence_freshness();
                        self.status_toast = "Wiederhergestellt (Ctrl+Y)".into();
                    }
                }
            }
            RibbonAction::Rebuild => {
                self.cancel_pending_cmd(ctx);
                self.ctrl.rebuild();
                self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
                self.featureworks_report = None;
                self.sync_pmi_from_part_to_drawing();
                self.workspaces.optimize.force_resync();
                self.sync_fem_and_evidence_freshness();
                self.status_toast = format!("Neu aufgebaut in {:.1} ms", self.ctrl.rebuild_ms);
            }
        }
    }

    fn cursor_ray_world_fallback(&self, u: f32, v: f32, aspect: f32) -> [f64; 3] {
        let Some((origin_shift, ro_rel, rd)) = self.camera.screen_ray_rel_f64(u, v, aspect) else {
            return self.camera.target_f64();
        };
        // Prefer ground plane Y = 0 when ray is not nearly parallel to it
        let ro_y_world = origin_shift[1] + ro_rel[1];
        if rd[1].abs() > 0.08 {
            let t = -ro_y_world / rd[1];
            if t.is_finite() && t > 0.0 && t < 20_000.0 {
                return [
                    origin_shift[0] + ro_rel[0] + rd[0] * t,
                    origin_shift[1] + ro_rel[1] + rd[1] * t,
                    origin_shift[2] + ro_rel[2] + rd[2] * t,
                ];
            }
        }
        // Fallback: view-facing plane through exact f64 camera target
        let target_f64 = self.camera.target_f64();
        let target_rel = [
            target_f64[0] - origin_shift[0],
            target_f64[1] - origin_shift[1],
            target_f64[2] - origin_shift[2],
        ];
        let fo = self.camera.floating_origin_frame(aspect);
        let vx = f64::from(fo.eye_rel.x) - target_rel[0];
        let vy = f64::from(fo.eye_rel.y) - target_rel[1];
        let vz = f64::from(fo.eye_rel.z) - target_rel[2];
        let vlen = (vx * vx + vy * vy + vz * vz).sqrt();
        if vlen > 1e-9 {
            let view_dir = [vx / vlen, vy / vlen, vz / vlen];
            let denom = rd[0] * view_dir[0] + rd[1] * view_dir[1] + rd[2] * view_dir[2];
            if denom.abs() > 1e-4 {
                let diff = [
                    target_rel[0] - ro_rel[0],
                    target_rel[1] - ro_rel[1],
                    target_rel[2] - ro_rel[2],
                ];
                let t =
                    (diff[0] * view_dir[0] + diff[1] * view_dir[1] + diff[2] * view_dir[2]) / denom;
                if t.is_finite() && t > 0.0 {
                    return [
                        origin_shift[0] + ro_rel[0] + rd[0] * t,
                        origin_shift[1] + ro_rel[1] + rd[1] * t,
                        origin_shift[2] + ro_rel[2] + rd[2] * t,
                    ];
                }
            }
        }
        target_f64
    }

    fn draw_viewport(&mut self, ctx: &egui::Context) {
        // Resolve active mesh (full part OR true watertight OpenCASCADE section solid with cap faces)
        let (display_mesh, display_rev, cap_faces) = self.section.resolve_display_mesh(
            self.ctrl.solid.as_ref(),
            &self.ctrl.mesh,
            self.ctrl.mesh_revision,
        );

        // Keep BVH synchronized with displayed mesh
        if self.bvh.revision != display_rev {
            self.bvh = MeshBvh::build(&display_mesh, display_rev);
        }

        // Update live Ghost Preview asynchronously on background worker (never blocks 60 FPS UI!)
        if let Some(ref mut cmd) = self.pending_cmd {
            let async_active = cmd.poll_or_dispatch_async_preview_with_tnp(
                &self.ctrl.doc,
                &self.ctrl.resolved_planes,
                self.ctrl.solid.as_ref(),
                Some(&self.ctrl.mesh),
                Some(&self.ctrl.tnp_registry),
            );
            if async_active {
                ctx.request_repaint_after(std::time::Duration::from_millis(16));
            }
        }

        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| {
                let rect = ui.max_rect();

                // Theme-aware studio vertical gradient backdrop (Light / Dark / High Contrast)
                let tk_vp = active_theme_tokens();
                let mut bg = egui::Mesh::default();
                let top_col = Color32::from_rgb(
                    tk_vp.viewport_bg_top[0],
                    tk_vp.viewport_bg_top[1],
                    tk_vp.viewport_bg_top[2],
                );
                let bot_col = Color32::from_rgb(
                    tk_vp.viewport_bg_bottom[0],
                    tk_vp.viewport_bg_bottom[1],
                    tk_vp.viewport_bg_bottom[2],
                );
                bg.colored_vertex(rect.left_top(), top_col);
                bg.colored_vertex(rect.right_top(), top_col);
                bg.colored_vertex(rect.right_bottom(), bot_col);
                bg.colored_vertex(rect.left_bottom(), bot_col);
                bg.add_triangle(0, 1, 2);
                bg.add_triangle(0, 2, 3);
                ui.painter().add(egui::Shape::mesh(bg));

                let response = ui.allocate_rect(rect, Sense::click_and_drag());

                // Full Hainbuch CAD mouse bindings alongside Mac Trackpad support:
                // - Middle Mouse Button drag = Orbit (Drehen)
                // - Left-Drag (non-marquee) = Orbit (Drehen)
                // - Shift + Middle Mouse Button drag = Pan (Verschieben)
                // - Shift + Left-Drag OR Right-Drag = Pan (Verschieben)
                // - Mouse wheel / 2-Finger Scroll / Trackpad Pinch = Zoom
                let shift = ui.input(|i| i.modifiers.shift);
                let alt_mod = ui.input(|i| i.modifiers.alt);
                let ctrl_mod = ui.input(|i| i.modifiers.command || i.modifiers.ctrl);
                let picking_plane_mode =
                    self.awaiting_sketch_plane || self.editing_sketch_plane_for.is_some();
                let active_hole_stage = if !picking_plane_mode && self.tool != ViewportTool::Measure
                {
                    self.pending_cmd.as_ref().and_then(|c| c.hole_pick_stage)
                } else {
                    None
                };
                if active_hole_stage.is_some() {
                    self.marquee_start = None;
                    self.marquee_current = None;
                }
                let wants_marquee = !picking_plane_mode
                    && active_hole_stage.is_none()
                    && self.tool == ViewportTool::Select
                    && (self.marquee_mode_active || alt_mod);

                let mut triggered_gesture: Option<GestureCommand> = None;
                if self.panels.mouse_gestures_enabled && !picking_plane_mode {
                    if response.drag_started_by(egui::PointerButton::Secondary) {
                        self.right_drag_accum = 0.0;
                        if let Some(pos) = response.interact_pointer_pos() {
                            self.mouse_gesture.begin(pos);
                        }
                    }
                    if response.dragged_by(egui::PointerButton::Secondary) {
                        let delta = response.drag_delta();
                        self.right_drag_accum += delta.length();
                        if let Some(pos) = response.interact_pointer_pos() {
                            self.mouse_gesture.update(pos);
                        }
                    }
                    if response.drag_stopped_by(egui::PointerButton::Secondary) {
                        triggered_gesture = self.mouse_gesture.resolve_and_reset();
                    }
                    if self.mouse_gesture.active && !ui.input(|i| i.pointer.secondary_down()) {
                        self.mouse_gesture.cancel();
                    }
                } else {
                    if self.mouse_gesture.active {
                        self.mouse_gesture.cancel();
                    }
                    if response.drag_started_by(egui::PointerButton::Secondary) {
                        self.right_drag_accum = 0.0;
                    }
                    if response.dragged_by(egui::PointerButton::Secondary) {
                        let delta = response.drag_delta();
                        self.right_drag_accum += delta.length();
                        if self.right_drag_accum >= 3.0 {
                            self.camera.pan(delta.x, delta.y, rect.height());
                        }
                    }
                }
                if let Some(gcmd) = triggered_gesture {
                    self.execute_gesture_command(gcmd);
                }

                let primary_drag = response.dragged_by(egui::PointerButton::Primary)
                    && !wants_marquee
                    && self.marquee_start.is_none();
                let middle_drag = response.dragged_by(egui::PointerButton::Middle);
                if middle_drag || primary_drag {
                    let delta = response.drag_delta();
                    if shift || (middle_drag && ctrl_mod) {
                        self.camera.pan(delta.x, delta.y, rect.height());
                    } else {
                        self.camera.orbit(delta.x, delta.y);
                    }
                }

                // Robust Scroll + Mac Trackpad Pinch-to-Zoom (works anywhere pointer is inside 3D rect)
                let pointer_in_viewport = ui
                    .input(|i| i.pointer.hover_pos().or(i.pointer.latest_pos()))
                    .map(|p| rect.contains(p))
                    .unwrap_or(false);
                if pointer_in_viewport || response.hovered() {
                    let (smooth_s, raw_s, pinch_zoom) = ui.input(|i| {
                        (i.smooth_scroll_delta, i.raw_scroll_delta, i.zoom_delta())
                    });
                    if (pinch_zoom - 1.0).abs() > 0.001 {
                        self.camera.zoom_by_factor(pinch_zoom);
                    }
                    let scroll_y = if smooth_s.y.abs() > 0.01 {
                        smooth_s.y
                    } else if raw_s.y.abs() > 0.01 {
                        raw_s.y * 24.0
                    } else {
                        0.0
                    };
                    if scroll_y.abs() > 0.01 {
                        if alt_mod {
                            self.camera.orbit(smooth_s.x * 1.4, scroll_y * 1.4);
                        } else {
                            self.camera.zoom(scroll_y);
                        }
                    }
                }

                // Left-drag Window (Blue, L->R) & Crossing (Green, R->L) Marquee Box Selection (Alt+Drag or HUD 'Rahmen')
                if wants_marquee || self.marquee_start.is_some() {
                    if wants_marquee && response.drag_started_by(egui::PointerButton::Primary) {
                        self.marquee_start = response.interact_pointer_pos();
                        self.marquee_current = self.marquee_start;
                    }
                    if response.dragged_by(egui::PointerButton::Primary)
                        && self.marquee_start.is_some()
                    {
                        self.marquee_current = response.interact_pointer_pos();
                    }
                    if response.drag_stopped_by(egui::PointerButton::Primary) {
                        if let (Some(p0), Some(p1)) = (self.marquee_start.take(), self.marquee_current.take()) {
                            if p0.distance(p1) > 8.0 {
                                let mode = if p1.x >= p0.x {
                                    MarqueeMode::Window
                                } else {
                                    MarqueeMode::Crossing
                                };
                                let bmin = glam::Vec2::new(
                                    p0.x.min(p1.x) - rect.left(),
                                    p0.y.min(p1.y) - rect.top(),
                                );
                                let bmax = glam::Vec2::new(
                                    p0.x.max(p1.x) - rect.left(),
                                    p0.y.max(p1.y) - rect.top(),
                                );
                                let (raw_faces, raw_edges) = pick_marquee(
                                    &display_mesh,
                                    &self.camera,
                                    rect.width(),
                                    rect.height(),
                                    bmin,
                                    bmax,
                                    mode,
                                );
                                let faces = self.section.map_marquee_faces(
                                    &display_mesh,
                                    &self.ctrl.mesh,
                                    &raw_faces,
                                );
                                let edges = self.section.map_marquee_edges(
                                    &display_mesh,
                                    &self.ctrl.mesh,
                                    &raw_edges,
                                );
                                self.selection.apply_marquee(faces, edges, ctrl_mod || shift);
                            }
                        }
                    }
                }

                // BVH-accelerated hover & click picking
                let prefer_edges = self
                    .pending_cmd
                    .as_ref()
                    .map(|c| c.cmd_type.wants_edges())
                    .unwrap_or(false)
                    || self.tool == ViewportTool::Measure;

                let plane_half_size = self.ctrl.auto_plane_half_size();
                let planes_only = self.selection.filter == SelectionFilter::PlanesOnly;
                let tab_cycle = ui.input(|i| i.key_pressed(egui::Key::Tab)) && !ctx.wants_keyboard_input();

                // Effective visible planes for this frame (temporary triad + RefPlanes in sketch-plane mode,
                // plus FeatureManager / banner hover preview even for hidden planes)
                let preview_hover_plane = self.tree_state.hovered_plane.or(self.banner_hover_plane);
                let effective_planes = effective_viewport_planes(
                    &self.ctrl.resolved_planes,
                    self.show_planes,
                    picking_plane_mode,
                    preview_hover_plane,
                );

                let mut sketch_cursor_hover: Option<(Pos2, SketchPlaneHover)> = None;
                let mut sketch_pick_plane: Option<PlaneTarget> = None;
                let mut sketch_pick_face: Option<u32> = None;
                let mut hole_cursor_badge: Option<(Pos2, String, Color32)> = None;

                if let Some(pos) = response.hover_pos() {
                    if rect.contains(pos) && self.marquee_start.is_none() {
                        let u = (pos.x - rect.left()) / rect.width().max(1.0);
                        let v = (pos.y - rect.top()) / rect.height().max(1.0);
                        let aspect_hover = rect.width() / rect.height().max(1.0);
                        self.cursor_world_pos =
                            Some(self.cursor_ray_world_fallback(u, v, aspect_hover));

                        if picking_plane_mode {
                            let (hover_res, plane_hit_cnt) = pick_sketch_plane_target(
                                &display_mesh,
                                &self.bvh,
                                &effective_planes,
                                plane_half_size,
                                &self.camera,
                                u,
                                v,
                                rect.width(),
                                rect.height(),
                                self.plane_cycle_idx,
                                planes_only,
                            );
                            if tab_cycle && plane_hit_cnt > 1 {
                                self.plane_cycle_idx = (self.plane_cycle_idx + 1) % plane_hit_cnt;
                            } else if plane_hit_cnt <= 1 {
                                self.plane_cycle_idx = 0;
                            }

                            let mut resolved_hover_res: Option<SketchPlaneHover> = None;
                            match hover_res {
                                Some(SketchPlaneHover::Plane(pt)) => {
                                    self.hover_plane = Some(pt);
                                    self.selection.hover_face = 0;
                                    self.selection.hover_edge = 0;
                                    if response.clicked_by(egui::PointerButton::Primary) {
                                        sketch_pick_plane = Some(pt);
                                    }
                                    resolved_hover_res = Some(SketchPlaneHover::Plane(pt));
                                }
                                Some(SketchPlaneHover::PlanarFace(dfid)) => {
                                    self.hover_plane = None;
                                    self.selection.hover_edge = 0;
                                    if let Some(bfid) = self.section.map_picked_face(
                                        &display_mesh,
                                        &self.ctrl.mesh,
                                        dfid,
                                        None,
                                    ) {
                                        self.selection.hover_face = bfid;
                                        if response.clicked_by(egui::PointerButton::Primary) {
                                            sketch_pick_face = Some(bfid);
                                        }
                                        resolved_hover_res =
                                            Some(SketchPlaneHover::PlanarFace(bfid));
                                    } else {
                                        self.selection.hover_face = 0;
                                        if response.clicked_by(egui::PointerButton::Primary) {
                                            self.status_toast =
                                                "Virtuelle Schnittebene kann nicht als Skizzenebene verwendet werden - bitte reale Planflaeche waehlen"
                                                    .into();
                                        }
                                    }
                                }
                                Some(SketchPlaneHover::NonPlanarFace(dfid)) => {
                                    self.hover_plane = None;
                                    self.selection.hover_face = 0;
                                    self.selection.hover_edge = 0;
                                    if !self.section.is_cap_face(dfid) {
                                        let bfid = self
                                            .section
                                            .map_picked_face(
                                                &display_mesh,
                                                &self.ctrl.mesh,
                                                dfid,
                                                None,
                                            )
                                            .unwrap_or(dfid);
                                        if response.clicked_by(egui::PointerButton::Primary) {
                                            self.status_toast = format!(
                                                "Flaeche #{bfid} ist nicht planar - bitte eine Ebene oder ebene 3D-Flaeche anklicken"
                                            );
                                        }
                                        resolved_hover_res =
                                            Some(SketchPlaneHover::NonPlanarFace(bfid));
                                    }
                                }
                                None => {
                                    self.hover_plane = None;
                                    self.selection.hover_face = 0;
                                    self.selection.hover_edge = 0;
                                }
                            }
                            sketch_cursor_hover = resolved_hover_res.map(|h| (pos, h));
                        } else if let Some(hole_stage) = active_hole_stage {
                            let alt_mod = ui.input(|i| i.modifiers.alt);
                            let mesh_hit = pick_mesh_bvh(
                                &display_mesh,
                                &self.bvh,
                                &self.camera,
                                u,
                                v,
                                rect.width(),
                                rect.height(),
                                false,
                                SelectionFilter::FacesOnly,
                            );
                            self.hover_plane = None;
                            self.selection.hover_edge = 0;

                            match hole_stage {
                                HolePickStage::SelectFace => {
                                    if let Some(ref mut cmd) = self.pending_cmd {
                                        cmd.hole_hover_world = None;
                                    }
                                    if let Some(hit) = mesh_hit {
                                        self.cursor_world_pos = Some(hit.hit_point_mm_f64);
                                        if let Some(dfid) = hit.face_id {
                                            if cap_faces.contains(&dfid)
                                                || self.section.is_cap_face(dfid)
                                            {
                                                self.selection.hover_face = 0;
                                                hole_cursor_badge = Some((
                                                    pos,
                                                    crate::ui::i18n::t(
                                                        "Schnittebene - reale Bauteilflaeche waehlen",
                                                        "Section cap - pick a real part face",
                                                    )
                                                    .to_string(),
                                                    CAD_AMBER,
                                                ));
                                                if response.clicked_by(egui::PointerButton::Primary)
                                                {
                                                    self.status_toast = crate::ui::i18n::t(
                                                        "Virtuelle Schnittebene kann nicht gebohrt werden - bitte reale Bauteilflaeche anklicken.",
                                                        "Cannot drill virtual section cap - please click a real part face.",
                                                    )
                                                    .into();
                                                }
                                            } else if let Some(resolved_face) = self
                                                .section
                                                .map_picked_face(
                                                    &display_mesh,
                                                    &self.ctrl.mesh,
                                                    dfid,
                                                    Some(hit.hit_point_mm_f64),
                                                )
                                                .and_then(|bfid| {
                                                    self.ctrl
                                                        .mesh
                                                        .faces
                                                        .iter()
                                                        .find(|f| f.id == bfid)
                                                        .cloned()
                                                })
                                            {
                                                let bfid = resolved_face.id;
                                                if resolved_face.is_planar {
                                                    match PendingFeatureCmd::try_hole_plane_from_face(&resolved_face) {
                                                        Ok(_) => {
                                                            self.selection.hover_face = bfid;
                                                            let badge_txt = if crate::ui::i18n::active_language()
                                                                == crate::ui::UiLanguage::En
                                                            {
                                                                format!(
                                                                    "Planar face F{} - Click to place hole",
                                                                    resolved_face.id
                                                                )
                                                            } else {
                                                                format!(
                                                                    "Planflaeche F{} - Klicken fuer Bohrung",
                                                                    resolved_face.id
                                                                )
                                                            };
                                                            hole_cursor_badge = Some((
                                                                pos,
                                                                badge_txt,
                                                                CAD_GREEN,
                                                            ));
                                                            if response.clicked_by(
                                                                egui::PointerButton::Primary,
                                                            ) {
                                                                let target_fid = resolved_face.id;
                                                                if let Some(ref mut cmd) =
                                                                    self.pending_cmd
                                                                {
                                                                    match cmd.select_hole_face(
                                                                        &resolved_face,
                                                                    ) {
                                                                        Ok(msg) => {
                                                                            self.selected_plane =
                                                                                None;
                                                                            self.selection
                                                                                .selected_faces =
                                                                                vec![target_fid];
                                                                            self.selection
                                                                                .selected_edges
                                                                                .clear();
                                                                            self.status_toast = msg;
                                                                        }
                                                                        Err(err) => {
                                                                            self.status_toast = err;
                                                                        }
                                                                    }
                                                                }
                                                            }
                                                        }
                                                        Err(tilt_err) => {
                                                            self.selection.hover_face = 0;
                                                            let badge_txt = if crate::ui::i18n::active_language()
                                                                == crate::ui::UiLanguage::En
                                                            {
                                                                format!(
                                                                    "F{}: compound tilt (use Sketch on Face + Cut)",
                                                                    resolved_face.id
                                                                )
                                                            } else {
                                                                format!(
                                                                    "F{}: mehrachsig geneigt (Skizze auf Flaeche + Schnitt nutzen)",
                                                                    resolved_face.id
                                                                )
                                                            };
                                                            hole_cursor_badge = Some((
                                                                pos,
                                                                badge_txt,
                                                                CAD_AMBER,
                                                            ));
                                                            if response.clicked_by(
                                                                egui::PointerButton::Primary,
                                                            ) {
                                                                self.status_toast = tilt_err;
                                                            }
                                                        }
                                                    }
                                                } else {
                                                    self.selection.hover_face = 0;
                                                    let badge_txt = if crate::ui::i18n::active_language()
                                                        == crate::ui::UiLanguage::En
                                                    {
                                                        format!("F{bfid} not planar - pick a planar face")
                                                    } else {
                                                        format!("F{bfid} nicht planar - ebene Flaeche waehlen")
                                                    };
                                                    hole_cursor_badge = Some((
                                                        pos,
                                                        badge_txt,
                                                        CAD_MUTED,
                                                    ));
                                                    if response
                                                        .clicked_by(egui::PointerButton::Primary)
                                                    {
                                                        self.status_toast = format!(
                                                            "Flaeche F{bfid} ist nicht planar - bitte eine ebene 3D-Flaeche anklicken."
                                                        );
                                                    }
                                                }
                                            } else {
                                                self.selection.hover_face = 0;
                                            }
                                        }
                                    } else {
                                        self.selection.hover_face = 0;
                                    }
                                }
                                HolePickStage::PlacePoint { face_id }
                                | HolePickStage::PointPlaced { face_id } => {
                                    let frame_opt = self
                                        .pending_cmd
                                        .as_ref()
                                        .and_then(|c| c.hole_plane_frame());
                                    let mapped_hit_fid = mesh_hit.and_then(|h| {
                                        h.face_id.and_then(|dfid| {
                                            self.section.map_picked_face(
                                                &display_mesh,
                                                &self.ctrl.mesh,
                                                dfid,
                                                Some(h.hit_point_mm_f64),
                                            )
                                        })
                                    });
                                    let hit_world: Option<[f64; 3]> =
                                        if let Some(hit) = mesh_hit {
                                            if mapped_hit_fid == Some(face_id) {
                                                Some(hit.hit_point_mm_f64)
                                            } else {
                                                frame_opt.and_then(|fr| {
                                                    intersect_plane_frame_f64(
                                                        &fr,
                                                        &self.camera,
                                                        u,
                                                        v,
                                                        aspect_hover,
                                                        1e-5,
                                                    )
                                                    .map(|(_, pt_f64, _)| pt_f64)
                                                })
                                            }
                                        } else {
                                            frame_opt.and_then(|fr| {
                                                intersect_plane_frame_f64(
                                                    &fr,
                                                    &self.camera,
                                                    u,
                                                    v,
                                                    aspect_hover,
                                                    1e-5,
                                                )
                                                .map(|(_, pt_f64, _)| pt_f64)
                                            })
                                        };

                                    self.selection.hover_face = match mapped_hit_fid {
                                        Some(hid) if face_id > 0 && hid == face_id => face_id,
                                        Some(hid) if face_id == 0 => hid,
                                        _ => 0,
                                    };
                                    if let Some(wpt) = hit_world {
                                        let snapped_local = self
                                            .pending_cmd
                                            .as_ref()
                                            .and_then(|c| c.project_hole_point_local(wpt, alt_mod));
                                        let snapped_world = match (frame_opt, snapped_local) {
                                            (Some(fr), Some((su, sv))) => [
                                                fr.origin[0]
                                                    + su * fr.u_axis[0]
                                                    + sv * fr.v_axis[0],
                                                fr.origin[1]
                                                    + su * fr.u_axis[1]
                                                    + sv * fr.v_axis[1],
                                                fr.origin[2]
                                                    + su * fr.u_axis[2]
                                                    + sv * fr.v_axis[2],
                                            ],
                                            _ => wpt,
                                        };
                                        self.cursor_world_pos = Some(snapped_world);
                                        if let Some(ref mut cmd) = self.pending_cmd {
                                            cmd.hole_hover_world = Some(snapped_world);
                                        }
                                        if let Some((su, sv)) = snapped_local {
                                            let unit = crate::ui::i18n::active_unit_system();
                                            let is_en = crate::ui::i18n::active_language()
                                                == crate::ui::UiLanguage::En;
                                            let step_mm = if alt_mod { 0.1 } else { 0.5 };
                                            let lbl_txt = match unit {
                                                crate::ui::i18n::UnitSystem::Mm => {
                                                    let snap_hint = if alt_mod { "0,1" } else { "0,5" };
                                                    if is_en {
                                                        format!("Hole X: {su:.1}  Y: {sv:.1} mm ({step_mm:.1} mm)")
                                                    } else {
                                                        format!("Bohrung X: {su:.1}  Y: {sv:.1} mm ({snap_hint} mm)")
                                                    }
                                                }
                                                crate::ui::i18n::UnitSystem::Inch => {
                                                    let xu = unit.display_from_mm(su);
                                                    let yu = unit.display_from_mm(sv);
                                                    let su_in = unit.display_from_mm(step_mm);
                                                    if is_en {
                                                        format!("Hole X: {xu:.3}  Y: {yu:.3} in ({su_in:.3} in)")
                                                    } else {
                                                        format!("Bohrung X: {xu:.3}  Y: {yu:.3} in ({su_in:.3} in)")
                                                    }
                                                }
                                            };
                                            hole_cursor_badge = Some((pos, lbl_txt, HAINBUCH_RED));
                                        }
                                        if response.clicked_by(egui::PointerButton::Primary) {
                                            if let Some(ref mut cmd) = self.pending_cmd {
                                                match cmd.place_hole_point(wpt, alt_mod) {
                                                    Ok((ux, vy)) => {
                                                        cmd.update_preview_if_needed_with_tnp(
                                                            &self.ctrl.doc,
                                                            &self.ctrl.resolved_planes,
                                                            self.ctrl.solid.as_ref(),
                                                            Some(&self.ctrl.mesh),
                                                            Some(&self.ctrl.tnp_registry),
                                                        );
                                                        let unit =
                                                            crate::ui::i18n::active_unit_system();
                                                        self.status_toast = format!(
                                                            "Bohrungspunkt auf F{face_id}: X = {}, Y = {} (Klick versetzt | OK bestaetigt)",
                                                            unit.format_length(ux),
                                                            unit.format_length(vy)
                                                        );
                                                    }
                                                    Err(err) => {
                                                        self.status_toast = err;
                                                    }
                                                }
                                            }
                                        }
                                    } else if let Some(ref mut cmd) = self.pending_cmd {
                                        cmd.hole_hover_world = None;
                                    }
                                }
                            }
                        } else {
                            let mesh_hit = if planes_only {
                                None
                            } else {
                                pick_mesh_bvh(
                                    &display_mesh,
                                    &self.bvh,
                                    &self.camera,
                                    u,
                                    v,
                                    rect.width(),
                                    rect.height(),
                                    prefer_edges,
                                    self.selection.filter,
                                )
                            };
                            let plane_hits = if !effective_planes.is_empty() {
                                pick_ref_planes_all(
                                    &effective_planes,
                                    plane_half_size,
                                    &self.camera,
                                    u,
                                    v,
                                    rect.width(),
                                    rect.height(),
                                    planes_only,
                                )
                            } else {
                                Vec::new()
                            };

                            if tab_cycle && plane_hits.len() > 1 {
                                self.plane_cycle_idx =
                                    (self.plane_cycle_idx + 1) % plane_hits.len();
                            } else if plane_hits.len() <= 1 {
                                self.plane_cycle_idx = 0;
                            }
                            let plane_hit = plane_hits
                                .get(self.plane_cycle_idx % plane_hits.len().max(1))
                                .copied();

                            // In PlanesOnly mode planes ALWAYS win (interior clicks included); otherwise solid wins unless border is closer
                            let plane_wins = if planes_only {
                                plane_hit.is_some()
                            } else {
                                match (mesh_hit, plane_hit) {
                                    (None, Some(_)) => true,
                                    (Some(mh), Some(ph)) => {
                                        let solid_t = mh
                                            .face_hit
                                            .map(|fh| fh.hit_t_mm)
                                            .unwrap_or(mh.hit_t_mm);
                                        ph.on_border && ph.t_mm <= solid_t + 0.25
                                    }
                                    _ => false,
                                }
                            };

                            if let Some(mut ph) = plane_hit.filter(|_| plane_wins) {
                                self.cursor_world_pos = Some(ph.hit_point_mm_f64);
                                self.selection.hover_face = 0;
                                self.selection.hover_edge = 0;
                                self.hover_plane = Some(ph.target);
                                if response.clicked_by(egui::PointerButton::Primary) {
                                    // Clicking again on an overlapping stack of planes cycles cleanly through them
                                    if self.selected_plane == Some(ph.target)
                                        && plane_hits.len() > 1
                                    {
                                        self.plane_cycle_idx =
                                            (self.plane_cycle_idx + 1) % plane_hits.len();
                                        ph = plane_hits[self.plane_cycle_idx];
                                    }
                                    self.selected_plane = Some(ph.target);
                                    let stack_hint = if plane_hits.len() > 1 {
                                        format!(
                                            " ({}/{} ueberlagert - Tab/Klick wechselt)",
                                            (self.plane_cycle_idx % plane_hits.len()) + 1,
                                            plane_hits.len()
                                        )
                                    } else {
                                        String::new()
                                    };
                                    match ph.target {
                                        PlaneTarget::Standard(bp) => {
                                            self.tree_state.selected_feature = None;
                                            self.status_toast = format!(
                                                "{} ausgewaehlt{stack_hint} (Mini-Leiste oder Rechtsklick fuer Skizze/Versatz)",
                                                bp.label()
                                            );
                                        }
                                        PlaneTarget::Feature(fid) => {
                                            self.tree_state.selected_feature = Some(fid);
                                            if let Some(f) = self.ctrl.doc.feature(fid) {
                                                self.status_toast = format!(
                                                    "Ref-Ebene '{}' (#{fid}) ausgewaehlt{stack_hint}",
                                                    f.name
                                                );
                                            }
                                        }
                                    }
                                }
                            } else if let Some(hit) = mesh_hit {
                                self.hover_plane = None;
                                // Use each entity's own exact `f64` hit point for section back-mapping
                                // so a nearby edge hit never contaminates face mapping or vice versa.
                                let mapped_face = hit.face_id.and_then(|dfid| {
                                    self.section.map_picked_face(
                                        &display_mesh,
                                        &self.ctrl.mesh,
                                        dfid,
                                        hit.face_hit.map(|fh| fh.hit_point_mm_f64),
                                    )
                                });
                                let mapped_edge = hit.edge_id.and_then(|deid| {
                                    self.section.map_picked_edge(
                                        &display_mesh,
                                        &self.ctrl.mesh,
                                        deid,
                                        hit.edge_hit.map(|eh| eh.hit_point_mm_f64),
                                    )
                                });
                                let primary_cursor_pt = match hit.primary_kind {
                                    PickEntityKind::Edge if mapped_edge.is_some() => hit
                                        .edge_hit
                                        .map(|eh| eh.hit_point_mm_f64)
                                        .unwrap_or(hit.hit_point_mm_f64),
                                    _ => hit
                                        .face_hit
                                        .map(|fh| fh.hit_point_mm_f64)
                                        .unwrap_or(hit.hit_point_mm_f64),
                                };
                                self.cursor_world_pos = Some(primary_cursor_pt);
                                self.selection.hover_face = mapped_face.unwrap_or(0);
                                self.selection.hover_edge = mapped_edge.unwrap_or(0);

                                if response.clicked_by(egui::PointerButton::Primary) {
                                    if let Some(dfid) = hit.face_id {
                                        if self.section.is_cap_face(dfid) && mapped_edge.is_none() {
                                            self.status_toast =
                                                "Virtuelle Schnittebene (Schnittkappe) ist nicht waehlbar - bitte reale Bauteilflaeche/-kante anklicken"
                                                    .into();
                                        }
                                    }
                                    if mapped_face.is_some() || mapped_edge.is_some() {
                                        self.selected_plane = None;
                                        self.selection.apply_click(
                                            mapped_face,
                                            mapped_edge,
                                            ctrl_mod,
                                            shift,
                                            prefer_edges,
                                        );
                                        if self.tool == ViewportTool::Measure {
                                            let base_mesh = self.ctrl.mesh.clone();
                                            // Keep exact provenance separation: if an edge survived
                                            // section mapping, measure with edge provenance; otherwise
                                            // measure the face using `face_hit`'s own point & precision.
                                            let (meas_pt, meas_prec) = if mapped_edge.is_some() {
                                                hit.edge_hit
                                                    .map(|eh| (eh.hit_point_mm_f64, eh.precision))
                                                    .unwrap_or((hit.hit_point_mm_f64, hit.precision))
                                            } else {
                                                hit.face_hit
                                                    .map(|fh| (fh.hit_point_mm_f64, fh.precision))
                                                    .unwrap_or((hit.hit_point_mm_f64, hit.precision))
                                            };
                                            self.record_measure_pick(
                                                &base_mesh,
                                                mapped_face,
                                                mapped_edge,
                                                meas_pt,
                                                meas_prec,
                                            );
                                        }
                                    }
                                }
                            } else {
                                self.hover_plane = None;
                                self.selection.hover_face = 0;
                                self.selection.hover_edge = 0;
                                if response.clicked_by(egui::PointerButton::Primary) {
                                    self.selected_plane = None;
                                    self.selection.apply_click(None, None, ctrl_mod, shift, false);
                                }
                            }
                        }
                    }
                } else {
                    self.cursor_world_pos = None;
                    self.hover_plane = None;
                    if let Some(ref mut cmd) = self.pending_cmd {
                        cmd.hole_hover_world = None;
                    }
                    if picking_plane_mode {
                        self.selection.hover_face = 0;
                        self.selection.hover_edge = 0;
                    }
                }

                // Dynamic Hainbuch CAD 3D Viewport Right-Click Context Menu:
                // adapts to hovered/selected Planar Face, Cylindrical Face, 3D Edge, or Reference Plane!
                let ctx_plane_target = self.hover_plane.or(self.selected_plane);
                let ctx_face_id = if self.selection.hover_face != 0 {
                    Some(self.selection.hover_face)
                } else if self.selection.primary_face() != 0 {
                    Some(self.selection.primary_face())
                } else {
                    None
                };
                let ctx_edge_id = if self.selection.hover_edge != 0 {
                    Some(self.selection.hover_edge)
                } else if !self.selection.selected_edges.is_empty() {
                    Some(self.selection.selected_edges[0])
                } else {
                    None
                };
                let ctx_face_meta = ctx_face_id
                    .and_then(|fid| self.ctrl.mesh.faces.iter().find(|f| f.id == fid).cloned());

                let mut ctx_new_sketch_std: Option<BasePlane> = None;
                let mut ctx_new_sketch_ref: Option<FeatureId> = None;
                let mut ctx_offset_target: Option<PlaneTarget> = None;
                let mut ctx_align_plane: Option<PlaneTarget> = None;
                let mut ctx_hide_plane: Option<PlaneTarget> = None;
                let mut ctx_sketch_on_face: Option<u32> = None;
                let mut ctx_align_face: Option<u32> = None;
                let mut ctx_parallel_plane_face: Option<u32> = None;
                let mut ctx_tangent_plane_face: Option<u32> = None;
                let mut ctx_open_featureworks = false;
                let mut ctx_start_face_cmd: Option<(u32, PendingFeatureType)> = None;
                let mut ctx_start_edge_cmd: Option<(u32, PendingFeatureType)> = None;
                let mut ctx_pivot_sel = false;

                if !picking_plane_mode
                    && self.right_drag_accum < 6.0
                    && !self.mouse_gesture.should_draw()
                {
                    response.context_menu(|ui| {
                        // 1. 3D Edge context menu (Fillet / Chamfer / Asymmetric Chamfer)
                        if let Some(eid) = ctx_edge_id {
                            ui.label(egui::RichText::new(format!("3D-Kante #{eid}")).strong().color(CAD_NAVY));
                            ui.separator();
                            if ui.button("Verrunden (Fillet)...").clicked() {
                                ctx_start_edge_cmd = Some((eid, PendingFeatureType::Fillet));
                                ui.close_menu();
                            }
                            if ui.button("Fasen (Chamfer)...").clicked() {
                                ctx_start_edge_cmd = Some((eid, PendingFeatureType::Chamfer));
                                ui.close_menu();
                            }
                            if ui.button("Asymmetrische Fase...").clicked() {
                                ctx_start_edge_cmd =
                                    Some((eid, PendingFeatureType::AsymmetricChamfer));
                                ui.close_menu();
                            }
                            ui.separator();
                        }

                        // 2. Planar or Cylindrical 3D Face context menu
                        if let Some(ref fm) = ctx_face_meta {
                            if fm.is_planar {
                                ui.label(
                                    egui::RichText::new(format!("Planare Flaeche #{}", fm.id))
                                        .strong()
                                        .color(CAD_NAVY),
                                );
                                ui.separator();
                                if ui.button("Skizze auf dieser Flaeche").clicked() {
                                    ctx_sketch_on_face = Some(fm.id);
                                    ui.close_menu();
                                }
                                if ui.button("Bohrung hier").clicked() {
                                    ctx_start_face_cmd = Some((fm.id, PendingFeatureType::HoleWizard));
                                    ui.close_menu();
                                }
                                if ui.button("Schale (Flaeche oeffnen)").clicked() {
                                    ctx_start_face_cmd = Some((fm.id, PendingFeatureType::Shell));
                                    ui.close_menu();
                                }
                                if ui.button("Parallele Ebene...").clicked() {
                                    ctx_parallel_plane_face = Some(fm.id);
                                    ui.close_menu();
                                }
                                if ui.button("Normal auf Flaeche").clicked() {
                                    ctx_align_face = Some(fm.id);
                                    ui.close_menu();
                                }
                                if ui.button("Geometrie pruefen & Feature-Erkennung").clicked() {
                                    ctx_open_featureworks = true;
                                    ui.close_menu();
                                }
                                ui.separator();
                                if ui.button("Flaeche verschieben...").clicked() {
                                    ctx_start_face_cmd = Some((fm.id, PendingFeatureType::MoveFace));
                                    ui.close_menu();
                                }
                                if ui.button("Flaeche loeschen & schliessen").clicked() {
                                    ctx_start_face_cmd =
                                        Some((fm.id, PendingFeatureType::DeleteFace));
                                    ui.close_menu();
                                }
                                if ui.button("Flaeche teilen...").clicked() {
                                    ctx_start_face_cmd =
                                        Some((fm.id, PendingFeatureType::SplitFace));
                                    ui.close_menu();
                                }
                                ui.separator();
                            } else if fm.is_cylindrical {
                                let unit = crate::ui::i18n::active_unit_system();
                                ui.label(
                                    egui::RichText::new(format!(
                                        "Zylinderflaeche #{} (Ø{})",
                                        fm.id,
                                        unit.format_length(fm.radius_mm * 2.0)
                                    ))
                                    .strong()
                                    .color(CAD_NAVY),
                                );
                                ui.separator();
                                if ui.button("Gewinde (ISO Innen/Aussen)...").clicked() {
                                    ctx_start_face_cmd = Some((fm.id, PendingFeatureType::Thread));
                                    ui.close_menu();
                                }
                                if ui.button("Raendeln (DIN 82)...").clicked() {
                                    ctx_start_face_cmd = Some((fm.id, PendingFeatureType::Knurl));
                                    ui.close_menu();
                                }
                                if ui.button("Einstich / Freistich...").clicked() {
                                    ctx_start_face_cmd = Some((fm.id, PendingFeatureType::Groove));
                                    ui.close_menu();
                                }
                                if ui.button("Tangentialebene...").clicked() {
                                    ctx_tangent_plane_face = Some(fm.id);
                                    ui.close_menu();
                                }
                                ui.separator();
                                if ui.button("Flaeche verschieben...").clicked() {
                                    ctx_start_face_cmd = Some((fm.id, PendingFeatureType::MoveFace));
                                    ui.close_menu();
                                }
                                if ui.button("Flaeche loeschen & schliessen").clicked() {
                                    ctx_start_face_cmd =
                                        Some((fm.id, PendingFeatureType::DeleteFace));
                                    ui.close_menu();
                                }
                                if ui.button("Flaeche teilen...").clicked() {
                                    ctx_start_face_cmd =
                                        Some((fm.id, PendingFeatureType::SplitFace));
                                    ui.close_menu();
                                }
                                ui.separator();
                            } else {
                                ui.label(
                                    egui::RichText::new(format!("3D-Flaeche #{}", fm.id))
                                        .strong()
                                        .color(CAD_NAVY),
                                );
                                ui.separator();
                                if ui.button("Flaeche loeschen & schliessen").clicked() {
                                    ctx_start_face_cmd =
                                        Some((fm.id, PendingFeatureType::DeleteFace));
                                    ui.close_menu();
                                }
                                if ui.button("Flaeche teilen...").clicked() {
                                    ctx_start_face_cmd =
                                        Some((fm.id, PendingFeatureType::SplitFace));
                                    ui.close_menu();
                                }
                                ui.separator();
                            }
                        }

                        // 3. Reference Plane context menu (preserved Hainbuch CAD plane actions)
                        if let Some(pt) = ctx_plane_target {
                            let pname = self.plane_display_name(pt);
                            ui.label(egui::RichText::new(pname).strong());
                            ui.separator();
                            if ui.button("Neue Skizze auf dieser Ebene").clicked() {
                                match pt {
                                    PlaneTarget::Standard(bp) => ctx_new_sketch_std = Some(bp),
                                    PlaneTarget::Feature(fid) => ctx_new_sketch_ref = Some(fid),
                                }
                                ui.close_menu();
                            }
                            if ui.button("Versatz-Ebene erstellen...").clicked() {
                                ctx_offset_target = Some(pt);
                                ui.close_menu();
                            }
                            if ui.button("Ansicht normal zur Ebene").clicked() {
                                ctx_align_plane = Some(pt);
                                ui.close_menu();
                            }
                            if ui.button("Ebene ausblenden").clicked() {
                                ctx_hide_plane = Some(pt);
                                ui.close_menu();
                            }
                            ui.separator();
                        }
                        if ui.button("Drehpunkt auf Auswahl setzen (P)").clicked() {
                            ctx_pivot_sel = true;
                            ui.close_menu();
                        }
                        if ui.button("Auf Modell einpassen (F)").clicked() {
                            self.camera.fit_bbox(
                                self.ctrl.mass_props.bbox_min,
                                self.ctrl.mass_props.bbox_max,
                            );
                            ui.close_menu();
                        }
                    });
                }

                if let Some((eid, cmd_ty)) = ctx_start_edge_cmd {
                    if !self.selection.selected_edges.contains(&eid) {
                        self.selection.selected_edges = vec![eid];
                    }
                    self.start_feature_command(cmd_ty);
                }
                if let Some((fid, cmd_ty)) = ctx_start_face_cmd {
                    if cmd_ty == PendingFeatureType::HoleWizard
                        || !self.selection.selected_faces.contains(&fid)
                    {
                        self.selection.selected_faces = vec![fid];
                    }
                    self.start_feature_command(cmd_ty);
                }
                if let Some(fid) = ctx_sketch_on_face {
                    self.create_sketch_on_face_id(fid);
                }
                if let Some(fid) = ctx_align_face {
                    if let Some(frame) = self.plane_frame_for_face(fid) {
                        self.camera.transition_to_frame(&frame);
                        self.status_toast = format!("Kamera normal zu Flaeche #{fid} ausgerichtet");
                    }
                }
                if let Some(fid) = ctx_parallel_plane_face {
                    let sig = self
                        .ctrl
                        .mesh
                        .faces
                        .iter()
                        .find(|f| f.id == fid)
                        .map(FaceSignature::from)
                        .unwrap_or_default();
                    self.selection.selected_faces = vec![fid];
                    self.start_feature_command(PendingFeatureType::RefPlane);
                    if let Some(ref mut cmd) = self.pending_cmd {
                        cmd.name = format!("Parallele Ebene (Fl. #{fid})");
                        cmd.kind = FeatureKind::RefPlane {
                            plane: PlaneRef::new(BasePlane::Top, 20.0),
                            definition: Some(RefPlaneDef::ParallelToFace {
                                face_id: fid,
                                face_signature: sig,
                                offset_mm: 20.0,
                            }),
                            visible: true,
                        };
                        cmd.mark_dirty();
                        cmd.update_preview_if_needed_with_tnp(
                            &self.ctrl.doc,
                            &self.ctrl.resolved_planes,
                            self.ctrl.solid.as_ref(),
                            Some(&self.ctrl.mesh),
                            Some(&self.ctrl.tnp_registry),
                        );
                    }
                }
                if let Some(fid) = ctx_tangent_plane_face {
                    let sig = self
                        .ctrl
                        .mesh
                        .faces
                        .iter()
                        .find(|f| f.id == fid)
                        .map(FaceSignature::from)
                        .unwrap_or_default();
                    self.selection.selected_faces = vec![fid];
                    self.start_feature_command(PendingFeatureType::RefPlane);
                    if let Some(ref mut cmd) = self.pending_cmd {
                        cmd.name = format!("Tangentialebene (Zyl. #{fid})");
                        cmd.kind = FeatureKind::RefPlane {
                            plane: PlaneRef::new(BasePlane::Top, 0.0),
                            definition: Some(RefPlaneDef::TangentToCylinder {
                                face_id: fid,
                                face_signature: sig,
                                angle_deg: 0.0,
                            }),
                            visible: true,
                        };
                        cmd.mark_dirty();
                        cmd.update_preview_if_needed_with_tnp(
                            &self.ctrl.doc,
                            &self.ctrl.resolved_planes,
                            self.ctrl.solid.as_ref(),
                            Some(&self.ctrl.mesh),
                            Some(&self.ctrl.tnp_registry),
                        );
                    }
                }
                if ctx_open_featureworks {
                    self.featureworks_report = None;
                    self.show_featureworks_modal = true;
                }
                if let Some(bp) = ctx_new_sketch_std {
                    self.create_new_sketch_on_plane(bp);
                }
                if let Some(fid) = ctx_new_sketch_ref {
                    self.create_new_sketch_on_ref_plane(fid);
                }
                if let Some(pt) = ctx_offset_target {
                    self.start_offset_plane_from_target(pt);
                }
                if let Some(pt) = ctx_align_plane {
                    self.align_camera_to_plane(pt);
                }
                if let Some(pt) = ctx_hide_plane {
                    self.set_plane_visibility(pt, false);
                    self.selected_plane = None;
                }
                if ctx_pivot_sel {
                    let base_mesh = self.ctrl.mesh.clone();
                    self.focus_pivot_on_selection(&base_mesh);
                }

                // Assemble dynamic GPU plane items from effective visible planes + live RefPlane preview
                let active_hover_plane = preview_hover_plane.or(self.hover_plane);
                let mut plane_items: Vec<PlaneRenderItem> = Vec::new();
                for rp in &effective_planes {
                    let tgt = plane_target_of(rp);
                    plane_items.push(PlaneRenderItem {
                        frame: rp.frame,
                        color: rp.color,
                        selected: !picking_plane_mode
                            && tgt.is_some()
                            && tgt == self.selected_plane,
                        hovered: tgt.is_some() && tgt == active_hover_plane,
                        is_preview: false,
                    });
                }
                if let Some(ref cmd) = self.pending_cmd {
                    if let Some(pf) = cmd.current_ref_plane_frame_if_fresh() {
                        plane_items.push(PlaneRenderItem {
                            frame: pf,
                            color: [0.96, 0.62, 0.04],
                            selected: false,
                            hovered: false,
                            is_preview: true,
                        });
                    }
                }
                let render_planes = !plane_items.is_empty();

                // Render 3D scene + dynamic planes + live Ghost Preview via native wgpu callback
                // STRICT: only strictly fresh preview meshes (`current_preview_mesh_if_fresh`) are
                // rendered as 3D ghosts; stale/debouncing/computing ghosts are never shown as current.
                let aspect = rect.width() / rect.height().max(1.0);
                let view_proj = self.camera.view_proj(aspect);
                let (ghost_mesh, ghost_rev, ghost_color) = self.viewport_ghost_preview();
                if self.visual_diff.is_some()
                    && self.visual_diff_mesh_rev != self.ctrl.mesh_revision
                {
                    self.visual_diff = None;
                }
                let (diff_batches, diff_instanced_rev) = if let Some(ref diff) = self.visual_diff {
                    (
                        Some(std::sync::Arc::new(diff.build_gpu_batches())),
                        diff.revision,
                    )
                } else {
                    (None, 0)
                };

                // Resolve optional 3D FEM Von-Mises Heatmap OR 3D Modal Amplitude Overlay
                // (strictly disabled while 3D Visual Revision Diff is active so Added/Removed/Unchanged
                // instanced diff volumes render Green/Red/Gray instead of jet(0.0) dark blue!)
                let (fem_vertex_stress, fem_max_stress_mpa, fem_overlay_revision) =
                    if diff_batches.is_none()
                        && self.workspaces.fem.show_3d_heatmap
                        && self
                            .workspaces
                            .fem
                            .is_overlay_fresh_for_viewport(self.ctrl.mesh_revision)
                        && !self.section.enabled
                    {
                        if let Some(ref stress) = self.workspaces.fem.cached_vertex_stress {
                            (
                                Some(stress.clone()),
                                self.workspaces.fem.cached_overlay_max.max(1e-3),
                                self.workspaces.fem.overlay_revision,
                            )
                        } else {
                            (None, 0.0, 0)
                        }
                    } else {
                        (None, 0.0, 0)
                    };
                let cam_overlay_lines = self.workspaces.cam.build_3d_overlay_lines();
                let cam_overlay_revision = if cam_overlay_lines.is_empty() {
                    0
                } else {
                    self.workspaces.cam.overlay_revision
                };
                let thread_overlay_lines = if self.show_cosmetic_threads {
                    build_cosmetic_thread_rings(&self.ctrl.detected_threads)
                } else {
                    Vec::new()
                };
                let thread_overlay_revision = if thread_overlay_lines.is_empty() {
                    0
                } else {
                    self.ctrl.mesh_revision
                };
                let fem_legend_max = if fem_vertex_stress
                    .as_deref()
                    .map(|s| s.len() == display_mesh.positions.len())
                    .unwrap_or(false)
                {
                    Some(fem_max_stress_mpa)
                } else {
                    None
                };
                let cam_overlay_active = !cam_overlay_lines.is_empty();

                let gpu_hover_face = self
                    .section
                    .base_face_to_display(
                        (self.selection.hover_face != 0).then_some(self.selection.hover_face),
                    )
                    .unwrap_or(0);
                let gpu_hover_edge = self
                    .section
                    .base_edge_to_display(
                        (self.selection.hover_edge != 0).then_some(self.selection.hover_edge),
                    )
                    .unwrap_or(0);
                let gpu_selected_faces = self
                    .section
                    .base_faces_to_display(&self.selection.selected_faces);
                let gpu_selected_edges = self
                    .section
                    .base_edges_to_display(&self.selection.selected_edges);

                let pbr = resolve_pbr_params(self.ctrl.doc.material, self.appearance_override_pbr);
                let cb = CadViewportCallback {
                    mesh: display_mesh.clone(),
                    revision: display_rev,
                    ghost_mesh,
                    ghost_revision: ghost_rev,
                    ghost_color,
                    view_proj,
                    eye_pos: self.camera.eye().to_array(),
                    base_color: self
                        .appearance_override_rgb
                        .unwrap_or_else(|| self.ctrl.doc.material.base_color()),
                    pbr_metalness: pbr[0],
                    pbr_roughness: pbr[1],
                    vertex_colors: None,
                    instanced_batches: diff_batches,
                    instanced_revision: diff_instanced_rev,
                    cap_color: self.section.cap_color,
                    display_mode: self.display_mode,
                    show_mesh_wireframe: self.show_mesh_wireframe,
                    show_grid: self.show_grid,
                    show_planes: render_planes,
                    plane_items,
                    plane_half_size,
                    hover_face: gpu_hover_face,
                    hover_edge: gpu_hover_edge,
                    selected_faces: gpu_selected_faces,
                    selected_edges: gpu_selected_edges,
                    cap_faces,
                    body_selected: self.selection.body_selected,
                    fem_vertex_stress,
                    fem_max_stress_mpa,
                    fem_overlay_revision,
                    cam_overlay_lines,
                    cam_overlay_revision,
                    thread_overlay_lines,
                    thread_overlay_revision,
                };
                ui.painter()
                    .add(egui_wgpu::Callback::new_paint_callback(rect, cb));

                // Floating Visual 3D Revision Diff HUD (Added=Green, Removed=Red, Unchanged=Gray)
                let mut close_visual_diff = false;
                if let Some(ref mut diff) = self.visual_diff {
                    egui::Area::new(egui::Id::new("visual_3d_diff_hud_v10"))
                        .fixed_pos(Pos2::new(rect.left() + 12.0, rect.bottom() - 88.0))
                        .order(egui::Order::Foreground)
                        .show(ctx, |ui| {
                            egui::Frame::window(ui.style())
                                .fill(Color32::from_rgba_unmultiplied(248, 250, 253, 242))
                                .stroke(Stroke::new(1.2_f32, CAD_BLUE))
                                .inner_margin(egui::Margin::symmetric(10, 6))
                                .show(ui, |ui| {
                                    let unit = self.panels.unit_system;
                                    ui.horizontal(|ui| {
                                        ui.strong(
                                            egui::RichText::new(format!(
                                                "3D-Revisionsvergleich vs. {}",
                                                diff.baseline_label
                                            ))
                                            .color(CAD_NAVY),
                                        );
                                        ui.separator();
                                        ui.colored_label(
                                            CAD_GREEN,
                                            format!(
                                                "+{}",
                                                unit.format_volume_mm3(diff.added_volume_mm3)
                                            ),
                                        );
                                        ui.colored_label(
                                            HAINBUCH_RED,
                                            format!(
                                                "-{}",
                                                unit.format_volume_mm3(diff.removed_volume_mm3)
                                            ),
                                        );
                                        let sign_vol =
                                            if diff.delta_volume_mm3 >= 0.0 { "+" } else { "" };
                                        let sign_mass =
                                            if diff.delta_mass_grams >= 0.0 { "+" } else { "" };
                                        ui.label(format!(
                                            "Kern: {} | Delta: {}{} ({}{})",
                                            unit.format_volume_mm3(diff.unchanged_volume_mm3),
                                            sign_vol,
                                            unit.format_volume_mm3(diff.delta_volume_mm3),
                                            sign_mass,
                                            unit.format_mass_grams(diff.delta_mass_grams)
                                        ));
                                        if ui.small_button("Diff schliessen").clicked() {
                                            close_visual_diff = true;
                                        }
                                    });
                                    ui.horizontal(|ui| {
                                        let mut changed_vis = false;
                                        changed_vis |= ui
                                            .checkbox(&mut diff.show_added, "Hinzugefuegt (Gruen)")
                                            .changed();
                                        changed_vis |= ui
                                            .checkbox(&mut diff.show_removed, "Entfernt (Rot)")
                                            .changed();
                                        changed_vis |= ui
                                            .checkbox(
                                                &mut diff.show_unchanged,
                                                "Unveraendert (Grau)",
                                            )
                                            .changed();
                                        if changed_vis {
                                            diff.revision = diff.revision.wrapping_add(1);
                                        }
                                        if let Some(ref rep) = diff.part_diff_report {
                                            ui.separator();
                                            ui.label(
                                                egui::RichText::new(format!(
                                                    "Feature-Aenderungen: {} | Delta-Fl.: {:+}",
                                                    rep.feature_changes.len(),
                                                    rep.face_count_delta
                                                ))
                                                .small()
                                                .color(CAD_MUTED),
                                            );
                                        }
                                    });
                                });
                        });
                }
                if close_visual_diff {
                    self.visual_diff = None;
                    self.status_toast = "3D-Revisionsvergleich beendet".into();
                }

                // Interactive 3D Direct-Manipulation Drag-Handle Gizmos (Extrude depth, RefPlane offset, Section offset)
                let gizmo_unit = crate::ui::i18n::active_unit_system();
                let gizmo_spec = if let Some(ref cmd) = self.pending_cmd {
                    match &cmd.kind {
                        FeatureKind::ExtrudeBoss {
                            sketch_id,
                            depth_mm,
                            symmetric,
                            reverse,
                            ..
                        }
                        | FeatureKind::ExtrudeCut {
                            sketch_id,
                            depth_mm,
                            symmetric,
                            reverse,
                            ..
                        } => {
                            let f = self.resolve_sketch_plane_frame(*sketch_id);
                            let sign = if *reverse { -1.0 } else { 1.0 };
                            let axis_world = Vec3::new(
                                (f.normal[0] * sign) as f32,
                                (f.normal[1] * sign) as f32,
                                (f.normal[2] * sign) as f32,
                            )
                            .normalize_or_zero();
                            let origin = Vec3::new(
                                f.origin[0] as f32,
                                f.origin[1] as f32,
                                f.origin[2] as f32,
                            );
                            // For symmetric extrusions, seat the base on the lower cap (-depth/2)
                            // so `base_world + axis_world * depth_mm` sits flush on the upper cap (+depth/2)!
                            let base_world = if *symmetric {
                                origin - axis_world * ((*depth_mm * 0.5) as f32)
                            } else {
                                origin
                            };
                            Some((
                                0u8,
                                DragGizmoSpec {
                                    base_world,
                                    axis_world,
                                    value_mm: *depth_mm,
                                    label: format!("Tiefe: {}", gizmo_unit.format_length(*depth_mm)),
                                    color: if cmd.cmd_type.is_subtractive() {
                                        HAINBUCH_RED
                                    } else {
                                        CAD_GREEN
                                    },
                                },
                            ))
                        }
                        FeatureKind::RefPlane {
                            definition:
                                Some(RefPlaneDef::OffsetAngle {
                                    parent_plane_id,
                                    base,
                                    offset_mm,
                                    ..
                                }),
                            ..
                        } => {
                            let pf = parent_plane_id
                                .and_then(|pid| {
                                    self.ctrl
                                        .resolved_planes
                                        .iter()
                                        .find(|p| p.feature_id == Some(pid))
                                        .map(|p| p.frame)
                                })
                                .unwrap_or_else(|| base.frame());
                            Some((
                                1u8,
                                DragGizmoSpec {
                                    base_world: Vec3::new(
                                        pf.origin[0] as f32,
                                        pf.origin[1] as f32,
                                        pf.origin[2] as f32,
                                    ),
                                    axis_world: Vec3::new(
                                        pf.normal[0] as f32,
                                        pf.normal[1] as f32,
                                        pf.normal[2] as f32,
                                    ),
                                    value_mm: *offset_mm,
                                    label: format!(
                                        "Versatz: {}",
                                        gizmo_unit.format_length(*offset_mm)
                                    ),
                                    color: CAD_AMBER,
                                },
                            ))
                        }
                        FeatureKind::RefPlane {
                            definition:
                                Some(RefPlaneDef::ParallelToFace {
                                    face_id, offset_mm, ..
                                }),
                            ..
                        } => self.plane_frame_for_face(*face_id).map(|pf| {
                            (
                                1u8,
                                DragGizmoSpec {
                                    base_world: Vec3::new(
                                        pf.origin[0] as f32,
                                        pf.origin[1] as f32,
                                        pf.origin[2] as f32,
                                    ),
                                    axis_world: Vec3::new(
                                        pf.normal[0] as f32,
                                        pf.normal[1] as f32,
                                        pf.normal[2] as f32,
                                    ),
                                    value_mm: *offset_mm,
                                    label: format!(
                                        "Versatz: {}",
                                        gizmo_unit.format_length(*offset_mm)
                                    ),
                                    color: CAD_AMBER,
                                },
                            )
                        }),
                        FeatureKind::MoveFace {
                            face_id, offset_mm, ..
                        } => self
                            .ctrl
                            .mesh
                            .faces
                            .iter()
                            .find(|f| f.id == *face_id && f.is_planar)
                            .map(|fm| {
                                let sign_p = if *offset_mm >= 0.0 { "+" } else { "" };
                                (
                                    3u8,
                                    DragGizmoSpec {
                                        base_world: Vec3::new(
                                            fm.centroid[0],
                                            fm.centroid[1],
                                            fm.centroid[2],
                                        ),
                                        axis_world: Vec3::new(
                                            fm.normal[0],
                                            fm.normal[1],
                                            fm.normal[2],
                                        ),
                                        value_mm: *offset_mm,
                                        label: format!(
                                            "Versatz: {sign_p}{}",
                                            gizmo_unit.format_length(*offset_mm)
                                        ),
                                        color: CAD_BLUE,
                                    },
                                )
                            }),
                        FeatureKind::Fillet {
                            edge_ids,
                            radius_mm,
                            ..
                        } => self
                            .edge_handle_anchor_and_axis(edge_ids.first().copied())
                            .map(|(base_world, axis_world)| {
                                (
                                    4u8,
                                    DragGizmoSpec {
                                        base_world,
                                        axis_world,
                                        value_mm: *radius_mm,
                                        label: format!(
                                            "Radius: {}",
                                            gizmo_unit.format_length(*radius_mm)
                                        ),
                                        color: HAINBUCH_RED,
                                    },
                                )
                            }),
                        FeatureKind::Chamfer {
                            edge_ids,
                            distance_mm,
                            ..
                        } => self
                            .edge_handle_anchor_and_axis(edge_ids.first().copied())
                            .map(|(base_world, axis_world)| {
                                (
                                    5u8,
                                    DragGizmoSpec {
                                        base_world,
                                        axis_world,
                                        value_mm: *distance_mm,
                                        label: format!(
                                            "Fase: {}",
                                            gizmo_unit.format_length(*distance_mm)
                                        ),
                                        color: CAD_AMBER,
                                    },
                                )
                            }),
                        FeatureKind::AsymmetricChamfer {
                            edge_ids,
                            dist1_mm,
                            ..
                        } => self
                            .edge_handle_anchor_and_axis(edge_ids.first().copied())
                            .map(|(base_world, axis_world)| {
                                (
                                    6u8,
                                    DragGizmoSpec {
                                        base_world,
                                        axis_world,
                                        value_mm: *dist1_mm,
                                        label: format!(
                                            "Fase D1: {}",
                                            gizmo_unit.format_length(*dist1_mm)
                                        ),
                                        color: CAD_AMBER,
                                    },
                                )
                            }),
                        FeatureKind::Shell {
                            remove_face_ids,
                            thickness_mm,
                            ..
                        } => remove_face_ids.first().and_then(|&rfid| {
                            self.ctrl
                                .mesh
                                .faces
                                .iter()
                                .find(|f| f.id == rfid)
                                .map(|fm| {
                                    (
                                        7u8,
                                        DragGizmoSpec {
                                            base_world: Vec3::new(
                                                fm.centroid[0],
                                                fm.centroid[1],
                                                fm.centroid[2],
                                            ),
                                            axis_world: Vec3::new(
                                                -fm.normal[0],
                                                -fm.normal[1],
                                                -fm.normal[2],
                                            ),
                                            value_mm: *thickness_mm,
                                            label: format!(
                                                "Wandstaerke: {}",
                                                gizmo_unit.format_length(*thickness_mm)
                                            ),
                                            color: CAD_BLUE,
                                        },
                                    )
                                })
                        }),
                        _ => None,
                    }
                } else if self.section.enabled
                    && self.section.plane1.enabled
                    && !picking_plane_mode
                {
                    // SectionPlane always satisfies `u · p = offset_mm` along the unflipped axis `u`,
                    // so projecting `mc` orthogonal to `u` seats `base_world + u * offset_mm`
                    // directly on the live cutting plane and keeps drag direction consistent even when `flip == true`.
                    let u_arr = self.section.plane1.axis.normal(false);
                    let u_vec = Vec3::new(u_arr[0] as f32, u_arr[1] as f32, u_arr[2] as f32);
                    let mc = Vec3::new(
                        ((self.ctrl.mass_props.bbox_min[0] + self.ctrl.mass_props.bbox_max[0]) * 0.5)
                            as f32,
                        ((self.ctrl.mass_props.bbox_min[1] + self.ctrl.mass_props.bbox_max[1]) * 0.5)
                            as f32,
                        ((self.ctrl.mass_props.bbox_min[2] + self.ctrl.mass_props.bbox_max[2]) * 0.5)
                            as f32,
                    );
                    let plane_base = mc - u_vec * mc.dot(u_vec);
                    Some((
                        2u8,
                        DragGizmoSpec {
                            base_world: plane_base,
                            axis_world: u_vec,
                            value_mm: self.section.plane1.offset_mm,
                            label: format!(
                                "Schnitt: {}",
                                gizmo_unit.format_length(self.section.plane1.offset_mm)
                            ),
                            color: HAINBUCH_RED,
                        },
                    ))
                } else {
                    None
                };

                if let Some((gizmo_kind, spec)) = gizmo_spec {
                    let gizmo_id = format!(
                        "cad_active_gizmo_v4_{gizmo_kind}_{}",
                        self.pending_cmd
                            .as_ref()
                            .map(|c| c.name.as_str())
                            .unwrap_or("section")
                    );
                    if let Some(edit) = draw_drag_gizmo(ui, rect, view_proj, &spec, &gizmo_id) {
                        let delta_mm = edit.delta_mm;
                        // Preserve exact snap granularity from `draw_drag_gizmo` (Alt=0.1mm, Default=1mm,
                        // Shift=5mm) and exact typed values without coercing back to a coarse 0.5mm grid.
                        let clean_val = |val: f64| -> f64 {
                            if edit.exact_typed {
                                val
                            } else {
                                (val * 1000.0).round() / 1000.0
                            }
                        };
                        match gizmo_kind {
                            0 => {
                                if let Some(ref mut cmd) = self.pending_cmd {
                                    match &mut cmd.kind {
                                        FeatureKind::ExtrudeBoss { depth_mm, .. }
                                        | FeatureKind::ExtrudeCut { depth_mm, .. } => {
                                            *depth_mm =
                                                clean_val(*depth_mm + delta_mm).clamp(0.1, 2000.0);
                                            cmd.mark_dirty();
                                        }
                                        _ => {}
                                    }
                                }
                            }
                            1 => {
                                if let Some(ref mut cmd) = self.pending_cmd {
                                    if let FeatureKind::RefPlane {
                                        plane, definition, ..
                                    } = &mut cmd.kind
                                    {
                                        match definition {
                                            Some(RefPlaneDef::OffsetAngle { offset_mm, .. }) => {
                                                *offset_mm = clean_val(*offset_mm + delta_mm)
                                                    .clamp(-2000.0, 2000.0);
                                                plane.offset_mm = *offset_mm;
                                                cmd.mark_dirty();
                                            }
                                            Some(RefPlaneDef::ParallelToFace { offset_mm, .. }) => {
                                                *offset_mm = clean_val(*offset_mm + delta_mm)
                                                    .clamp(-2000.0, 2000.0);
                                                cmd.mark_dirty();
                                            }
                                            _ => {}
                                        }
                                    }
                                }
                            }
                            2 => {
                                self.section.plane1.offset_mm =
                                    clean_val(self.section.plane1.offset_mm + delta_mm)
                                        .clamp(-1_000_000.0, 1_000_000.0);
                            }
                            3 => {
                                if let Some(ref mut cmd) = self.pending_cmd {
                                    if let FeatureKind::MoveFace { offset_mm, .. } = &mut cmd.kind {
                                        *offset_mm =
                                            clean_val(*offset_mm + delta_mm).clamp(-500.0, 500.0);
                                        cmd.mark_dirty();
                                    }
                                }
                            }
                            4 => {
                                if let Some(ref mut cmd) = self.pending_cmd {
                                    if let FeatureKind::Fillet { radius_mm, .. } = &mut cmd.kind {
                                        *radius_mm =
                                            clean_val(*radius_mm + delta_mm).clamp(0.01, 250.0);
                                        cmd.mark_dirty();
                                    }
                                }
                            }
                            5 => {
                                if let Some(ref mut cmd) = self.pending_cmd {
                                    if let FeatureKind::Chamfer { distance_mm, .. } = &mut cmd.kind
                                    {
                                        *distance_mm =
                                            clean_val(*distance_mm + delta_mm).clamp(0.01, 250.0);
                                        cmd.mark_dirty();
                                    }
                                }
                            }
                            6 => {
                                if let Some(ref mut cmd) = self.pending_cmd {
                                    if let FeatureKind::AsymmetricChamfer { dist1_mm, .. } =
                                        &mut cmd.kind
                                    {
                                        *dist1_mm =
                                            clean_val(*dist1_mm + delta_mm).clamp(0.01, 250.0);
                                        cmd.mark_dirty();
                                    }
                                }
                            }
                            7 => {
                                if let Some(ref mut cmd) = self.pending_cmd {
                                    if let FeatureKind::Shell { thickness_mm, .. } = &mut cmd.kind {
                                        *thickness_mm =
                                            clean_val(*thickness_mm + delta_mm).clamp(0.05, 250.0);
                                        cmd.mark_dirty();
                                    }
                                }
                            }
                            _ => {}
                        }
                    }
                } else if !picking_plane_mode && self.tool == ViewportTool::Select {
                    // Direct-3D 3-Axis XYZ Triad Gizmo for RefPoint creation/editing or selected Solid Body
                    let triad_target: Option<(u8, Option<FeatureId>, TriadGizmoSpec)> =
                        if let Some(ref cmd) = self.pending_cmd {
                            if let FeatureKind::RefPoint { position } = cmd.kind {
                                Some((
                                    0u8,
                                    None,
                                    TriadGizmoSpec {
                                        origin_world: Vec3::new(
                                            position[0] as f32,
                                            position[1] as f32,
                                            position[2] as f32,
                                        ),
                                        axis_length_mm: (plane_half_size * 0.45).max(18.0),
                                        label: Some(format!(
                                            "Ref-Punkt ({}, {}, {})",
                                            gizmo_unit.format_length(position[0]),
                                            gizmo_unit.format_length(position[1]),
                                            gizmo_unit.format_length(position[2]),
                                        )),
                                    },
                                ))
                            } else {
                                None
                            }
                        } else if let Some(sel_fid) = self.tree_state.selected_feature {
                            self.ctrl.doc.feature(sel_fid).and_then(|f| {
                                if let FeatureKind::RefPoint { position } = f.kind {
                                    Some((
                                        1u8,
                                        Some(sel_fid),
                                        TriadGizmoSpec {
                                            origin_world: Vec3::new(
                                                position[0] as f32,
                                                position[1] as f32,
                                                position[2] as f32,
                                            ),
                                            axis_length_mm: (plane_half_size * 0.45).max(18.0),
                                            label: Some(f.name.clone()),
                                        },
                                    ))
                                } else {
                                    None
                                }
                            })
                        } else if self.selection.body_selected && self.ctrl.solid.is_some() {
                            let mc = Vec3::new(
                                ((self.ctrl.mass_props.bbox_min[0]
                                    + self.ctrl.mass_props.bbox_max[0])
                                    * 0.5) as f32,
                                ((self.ctrl.mass_props.bbox_min[1]
                                    + self.ctrl.mass_props.bbox_max[1])
                                    * 0.5) as f32,
                                ((self.ctrl.mass_props.bbox_min[2]
                                    + self.ctrl.mass_props.bbox_max[2])
                                    * 0.5) as f32,
                            );
                            Some((
                                2u8,
                                None,
                                TriadGizmoSpec {
                                    origin_world: mc,
                                    axis_length_mm: (plane_half_size * 0.5).max(20.0),
                                    label: Some("Triade".to_string()),
                                },
                            ))
                        } else {
                            None
                        };

                    if let Some((triad_mode, feat_opt, triad_spec)) = triad_target {
                        if let Some(delta) =
                            draw_triad_gizmo(ui, rect, view_proj, &triad_spec, "cad_triad_v43")
                        {
                            let d = delta.delta_world_mm;
                            match triad_mode {
                                0 => {
                                    if let Some(ref mut cmd) = self.pending_cmd {
                                        let mut updated_pos: Option<[f64; 3]> = None;
                                        if let FeatureKind::RefPoint { position } = &mut cmd.kind {
                                            position[0] += d.x as f64;
                                            position[1] += d.y as f64;
                                            position[2] += d.z as f64;
                                            updated_pos = Some(*position);
                                        }
                                        if let Some(pos) = updated_pos {
                                            cmd.mark_dirty();
                                            self.status_toast = format!(
                                                "Ref-Punkt Triade {}: ({}, {}, {}) (Raster {})",
                                                delta.axis.short_label(),
                                                gizmo_unit.format_length(pos[0]),
                                                gizmo_unit.format_length(pos[1]),
                                                gizmo_unit.format_length(pos[2]),
                                                gizmo_unit.format_length(delta.snap_step_mm)
                                            );
                                        }
                                    }
                                }
                                1 => {
                                    if let Some(fid) = feat_opt {
                                        self.ctrl
                                            .begin_transaction("Ref-Punkt verschieben", Some(fid));
                                        if let Some(node) = self.ctrl.doc.feature_mut(fid) {
                                            if let FeatureKind::RefPoint { position } = &mut node.kind
                                            {
                                                position[0] += d.x as f64;
                                                position[1] += d.y as f64;
                                                position[2] += d.z as f64;
                                                self.status_toast = format!(
                                                    "Ref-Punkt #{fid} {}: ({}, {}, {})",
                                                    delta.axis.short_label(),
                                                    gizmo_unit.format_length(position[0]),
                                                    gizmo_unit.format_length(position[1]),
                                                    gizmo_unit.format_length(position[2])
                                                );
                                            }
                                        }
                                        self.ctrl.mark_tx_modified_and_rebuild();
                                        self.triad_dragging_refpoint = true;
                                    }
                                }
                                _ => {
                                    self.camera.target += d;
                                    self.status_toast = format!(
                                        "Triade {} Fokus: ({}, {}, {}) (Raster {})",
                                        delta.axis.short_label(),
                                        gizmo_unit.format_length(d.x as f64),
                                        gizmo_unit.format_length(d.y as f64),
                                        gizmo_unit.format_length(d.z as f64),
                                        gizmo_unit.format_length(delta.snap_step_mm)
                                    );
                                }
                            }
                        }
                    }
                }

                // Async / stale 3D preview status pill (clearly indicates computing or pending/stale
                // state whenever a ghost preview is not strictly fresh — never presenting an old
                // ghost as current).
                let preview_pill = self.pending_cmd.as_ref().and_then(|cmd| {
                    if cmd.preview_is_stale_or_computing() {
                        Some((cmd.is_preview_computing(), cmd.preview_status_summary()))
                    } else {
                        None
                    }
                });
                if let Some((preview_busy, status_summary)) = preview_pill {
                    let mut cancel_preview_clicked = false;
                    egui::Area::new(egui::Id::new("async_preview_busy_pill"))
                        .order(egui::Order::Foreground)
                        .fixed_pos(egui::pos2(rect.center().x - 135.0, rect.top() + 44.0))
                        .constrain_to(rect)
                        .show(ui.ctx(), |ui| {
                            egui::Frame::new()
                                .fill(tk_vp.info_bg)
                                .stroke(Stroke::new(1.2_f32, tk_vp.accent_info))
                                .corner_radius(5.0)
                                .inner_margin(egui::Margin::symmetric(8, 4))
                                .show(ui, |ui| {
                                    ui.horizontal(|ui| {
                                        if preview_busy {
                                            ui.spinner();
                                        }
                                        ui.label(
                                            egui::RichText::new(status_summary)
                                                .small()
                                                .strong()
                                                .color(tk_vp.text_primary),
                                        );
                                        if ui.small_button("Abbrechen").clicked() {
                                            cancel_preview_clicked = true;
                                        }
                                    });
                                });
                        });
                    if cancel_preview_clicked {
                        if let Some(ref mut cmd) = self.pending_cmd {
                            cmd.cancel_preview();
                        }
                        self.status_toast = "3D-Vorschau abgebrochen".into();
                    }
                }

                // Visual 3D On-Canvas Error Recovery Callout (anchored directly to failing edge/face;
                // rendered outside the gizmo_spec/Select branch so it stays visible during live edits,
                // gated on non-stale preview state so superseded failure callouts never linger)
                let active_callout: Option<(
                    Option<FeatureId>,
                    hainbuch_core::failure::GeometryFit,
                    Option<hainbuch_core::failure::RepairProvenance>,
                    ViewportErrorCallout,
                )> = if let Some(ref cmd) = self.pending_cmd {
                    let failure_is_fresh = cmd.is_preview_current()
                        || (!cmd.preview_is_stale_or_computing() && cmd.preview_error.is_some());
                    if failure_is_fresh {
                        cmd.preview_failure_report.as_ref().and_then(|rep| {
                            let fit = rep.fit?;
                            let anchor = self.anchor_for_geometry_fit(&fit)?;
                            let repair_button_label = fit.suggested_repair_value().map(|v| {
                                format!(
                                    "Uebernehmen ({} {})",
                                    hainbuch_core::failure::GeometryFit::format_size_value(v),
                                    fit.measure.unit()
                                )
                            });
                            Some((
                                None,
                                fit,
                                rep.provenance.clone(),
                                ViewportErrorCallout {
                                    anchor_world: anchor,
                                    title: format!("Geometrie-Grenze: {}", rep.code.call),
                                    detail: fit.format_bound_de(),
                                    repair_button_label,
                                },
                            ))
                        })
                    } else {
                        None
                    }
                } else if let Some(sel_fid) = self.tree_state.selected_feature {
                    self.ctrl
                        .diagnostics
                        .iter()
                        .find(|d| d.feature_id == sel_fid && d.failure_report.is_some())
                        .and_then(|d| {
                            let rep = d.failure_report.as_ref()?;
                            let fit = rep.fit?;
                            let anchor = self.anchor_for_geometry_fit(&fit)?;
                            let repair_button_label = if rep.provenance.is_some() {
                                fit.suggested_repair_value().map(|v| {
                                    format!(
                                        "Uebernehmen ({} {})",
                                        hainbuch_core::failure::GeometryFit::format_size_value(v),
                                        fit.measure.unit()
                                    )
                                })
                            } else {
                                None
                            };
                            Some((
                                Some(sel_fid),
                                fit,
                                rep.provenance.clone(),
                                ViewportErrorCallout {
                                    anchor_world: anchor,
                                    title: format!("Feature #{sel_fid}: Geometrie-Grenze"),
                                    detail: fit.format_bound_de(),
                                    repair_button_label,
                                },
                            ))
                        })
                } else {
                    None
                };
                if let Some((target_fid_opt, fit, provenance, callout)) = active_callout {
                    if draw_viewport_error_callout(
                        ui,
                        rect,
                        view_proj,
                        &callout,
                        "cad_3d_error_callout_v19",
                    ) {
                        if let Some(target_fid) = target_fid_opt {
                            let cmd = hainbuch_core::command_engine::DomainCommand::RepairFeatureGeometryFit {
                                feature_id: target_fid,
                                fit,
                                provenance,
                            };
                            let repair_opts =
                                hainbuch_core::command_engine::CommandExecutionOptions {
                                    deflection_mm: self.ctrl.mesh_quality_preset.deflection_mm(),
                                    ..Default::default()
                                };
                            match self.ctrl.apply_domain_command(&cmd, &repair_opts) {
                                Ok(receipt) => {
                                    let badge = match receipt.repair_verification {
                                        Some(hainbuch_core::failure::RepairVerificationStatus::GeometricallyVerified { .. }) => {
                                            "On-Canvas geometrisch verifiziert"
                                        }
                                        _ => "On-Canvas repariert",
                                    };
                                    self.status_toast =
                                        format!("{badge}: {}", receipt.command_summary);
                                }
                                Err(err) => {
                                    self.status_toast = format!("Reparatur fehlgeschlagen: {err}");
                                }
                            }
                        } else if let Some(ref mut cmd) = self.pending_cmd {
                            let preview_label = cmd.name.clone();
                            match PartDocument::apply_geometry_fit_to_kind(
                                &mut cmd.kind,
                                &preview_label,
                                &fit,
                            ) {
                                Ok(summary) => {
                                    cmd.preview_failure_report = None;
                                    cmd.preview_error = None;
                                    cmd.mark_dirty();
                                    self.status_toast = format!("Vorschau angepasst: {summary}");
                                }
                                Err(err) => {
                                    self.status_toast =
                                        format!("Vorschau-Anpassung abgelehnt: {err}");
                                }
                            }
                        }
                    }
                }

                // Draw 3D-Skizze curves (committed & live pending preview) directly in the 3D viewport
                {
                    let vp_painter = ui.painter_at(rect);
                    let active_limit = self
                        .ctrl
                        .doc
                        .rollback_count
                        .unwrap_or(self.ctrl.doc.features.len());
                    let draw_sketch_3d = |sk3: &hainbuch_core::Sketch3D, col: Color32, width: f32| {
                        for poly in sk3.sample_spine_polylines(28) {
                            let mut seg_pts: Vec<Pos2> = Vec::with_capacity(poly.len());
                            for p in &poly {
                                let wpt = Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32);
                                if let Some(px) = project_world_to_viewport(
                                    view_proj,
                                    wpt,
                                    rect.width(),
                                    rect.height(),
                                ) {
                                    seg_pts.push(Pos2::new(rect.left() + px.x, rect.top() + px.y));
                                } else if seg_pts.len() >= 2 {
                                    vp_painter.add(egui::Shape::line(
                                        std::mem::take(&mut seg_pts),
                                        Stroke::new(width, col),
                                    ));
                                } else {
                                    seg_pts.clear();
                                }
                            }
                            if seg_pts.len() >= 2 {
                                if let (Some(&first), Some(&last)) =
                                    (seg_pts.first(), seg_pts.last())
                                {
                                    vp_painter
                                        .add(egui::Shape::line(seg_pts, Stroke::new(width, col)));
                                    vp_painter.circle_filled(first, 3.5_f32, col);
                                    vp_painter.circle_filled(last, 3.0_f32, col);
                                }
                            }
                        }
                    };

                    for (fidx, feat) in self.ctrl.doc.features.iter().enumerate() {
                        if fidx >= active_limit || feat.suppressed {
                            continue;
                        }
                        if let FeatureKind::Sketch3D { ref sketch } = feat.kind {
                            let is_sel = self.tree_state.selected_feature == Some(feat.id);
                            let col = if is_sel {
                                Color32::from_rgb(20, 152, 74)
                            } else {
                                Color32::from_rgb(24, 108, 212)
                            };
                            draw_sketch_3d(sketch, col, if is_sel { 2.6 } else { 1.8 });
                        }
                    }

                    if let Some(ref cmd) = self.pending_cmd {
                        if cmd.preview_enabled {
                            if let FeatureKind::Sketch3D { ref sketch } = cmd.kind {
                                draw_sketch_3d(sketch, Color32::from_rgb(209, 18, 26), 2.4);
                            }
                        }
                    }
                }

                // Draw non-overlapping smart 2D plane labels (outermost corner away from model + anti-collision layout)
                let show_labels_now = !effective_planes.is_empty()
                    && ((self.show_planes && self.show_plane_labels)
                        || picking_plane_mode
                        || preview_hover_plane.is_some());
                if show_labels_now {
                    let s64 = plane_half_size as f64;
                    let top_inset = if picking_plane_mode {
                        108.0
                    } else if self.selected_plane.is_some() && self.pending_cmd.is_none() {
                        84.0
                    } else {
                        48.0
                    };
                    let safe_rect = Rect::from_min_max(
                        Pos2::new(rect.left() + 14.0, (rect.top() + top_inset).min(rect.bottom() - 40.0)),
                        Pos2::new(rect.right() - 134.0, rect.bottom() - 28.0),
                    );
                    let model_center_3d = Vec3::new(
                        ((self.ctrl.mass_props.bbox_min[0] + self.ctrl.mass_props.bbox_max[0]) * 0.5)
                            as f32,
                        ((self.ctrl.mass_props.bbox_min[1] + self.ctrl.mass_props.bbox_max[1]) * 0.5)
                            as f32,
                        ((self.ctrl.mass_props.bbox_min[2] + self.ctrl.mass_props.bbox_max[2]) * 0.5)
                            as f32,
                    );
                    let model_center_2d = project_world_to_viewport(
                        view_proj,
                        model_center_3d,
                        rect.width(),
                        rect.height(),
                    )
                    .map(|p| Pos2::new(rect.left() + p.x, rect.top() + p.y))
                    .unwrap_or(rect.center());

                    let mut placed_pills: Vec<Rect> = Vec::new();
                    let corners_uv = [
                        (-s64 * 0.94, s64 * 0.94),
                        (s64 * 0.94, s64 * 0.94),
                        (-s64 * 0.94, -s64 * 0.94),
                        (s64 * 0.94, -s64 * 0.94),
                    ];

                    for rp in &effective_planes {
                        // Pick the visible corner farthest from model center so labels stay cleanly outside the solid
                        let mut best_anchor: Option<Pos2> = None;
                        let mut best_dist = -1.0_f32;
                        for (cu, cv) in corners_uv {
                            let corner = rp.frame.to_world(cu, cv);
                            let wpt = Vec3::new(corner.x as f32, corner.y as f32, corner.z as f32);
                            if let Some(local_px) = project_world_to_viewport(
                                view_proj,
                                wpt,
                                rect.width(),
                                rect.height(),
                            ) {
                                let sp = Pos2::new(rect.left() + local_px.x, rect.top() + local_px.y);
                                if safe_rect.contains(sp) {
                                    let d = sp.distance(model_center_2d);
                                    if d > best_dist {
                                        best_dist = d;
                                        best_anchor = Some(sp);
                                    }
                                }
                            }
                        }

                        if let Some(anchor) = best_anchor {
                            let tgt = plane_target_of(rp);
                            let is_sel = !picking_plane_mode
                                && tgt.is_some()
                                && tgt == self.selected_plane;
                            let is_hov = tgt.is_some() && tgt == active_hover_plane;
                            let display_text = if rp.is_standard {
                                rp.name.clone()
                            } else {
                                format!("[REF] {}", rp.name)
                            };
                            let text_col = if is_sel {
                                Color32::from_rgb(209, 18, 26)
                            } else if is_hov {
                                Color32::from_rgb(220, 108, 12)
                            } else if !rp.is_standard {
                                Color32::from_rgb(148, 86, 8)
                            } else {
                                Color32::from_rgb(
                                    (rp.color[0] * 175.0) as u8,
                                    (rp.color[1] * 175.0) as u8,
                                    (rp.color[2] * 175.0) as u8,
                                )
                            };
                            let fill_col = if is_hov {
                                Color32::from_rgba_unmultiplied(255, 245, 228, 242)
                            } else if !rp.is_standard {
                                Color32::from_rgba_unmultiplied(255, 249, 232, 232)
                            } else {
                                Color32::from_rgba_unmultiplied(255, 255, 255, 218)
                            };
                            let galley = ui.painter().layout_no_wrap(
                                display_text,
                                FontId::proportional(9.8),
                                text_col,
                            );
                            let pad = Vec2::new(4.5, 1.5);
                            let sz = galley.size() + pad * 2.0;

                            // Clamp inside safe_rect & resolve overlaps with previously placed labels
                            let mut min_x = (anchor.x - sz.x * 0.5)
                                .clamp(safe_rect.left(), (safe_rect.right() - sz.x).max(safe_rect.left()));
                            let mut min_y = (anchor.y - sz.y - 3.0)
                                .clamp(safe_rect.top(), (safe_rect.bottom() - sz.y).max(safe_rect.top()));
                            let mut pill = Rect::from_min_size(Pos2::new(min_x, min_y), sz);
                            let mut nudged = false;
                            for _ in 0..8 {
                                if !placed_pills.iter().any(|r| r.expand(2.0).intersects(pill)) {
                                    break;
                                }
                                nudged = true;
                                min_y += sz.y + 4.0;
                                if min_y + sz.y > safe_rect.bottom() {
                                    min_y = safe_rect.top();
                                    min_x = (min_x + sz.x * 0.5).min(safe_rect.right() - sz.x);
                                }
                                pill = Rect::from_min_size(Pos2::new(min_x, min_y), sz);
                            }
                            placed_pills.push(pill);

                            if nudged {
                                ui.painter().line_segment(
                                    [anchor, pill.center()],
                                    Stroke::new(0.8_f32, text_col),
                                );
                            }
                            ui.painter().rect_filled(pill, 3.0, fill_col);
                            ui.painter().rect_stroke(
                                pill,
                                3.0_f32,
                                Stroke::new(if is_sel || is_hov { 1.3_f32 } else { 0.8_f32 }, text_col),
                                egui::StrokeKind::Inside,
                            );
                            ui.painter().galley(pill.min + pad, galley, text_col);
                        }
                    }
                }

                // Crisp near-cursor hover badge during interactive 3D plane-picking modes
                if picking_plane_mode {
                    if let Some((cursor_pos, hover_item)) = sketch_cursor_hover {
                        let (badge_text, border_col, fill_col, text_col) = match hover_item {
                            SketchPlaneHover::Plane(pt) => (
                                self.plane_hover_badge_text(pt),
                                CAD_AMBER,
                                Color32::from_rgba_unmultiplied(255, 250, 240, 246),
                                CAD_NAVY,
                            ),
                            SketchPlaneHover::PlanarFace(fid) => (
                                format!("Planflaeche #{fid}"),
                                CAD_GREEN,
                                Color32::from_rgba_unmultiplied(240, 252, 245, 246),
                                CAD_NAVY,
                            ),
                            SketchPlaneHover::NonPlanarFace(fid) => (
                                format!("Nicht planar (Flaeche #{fid})"),
                                CAD_MUTED,
                                Color32::from_rgba_unmultiplied(248, 249, 252, 236),
                                CAD_MUTED,
                            ),
                        };
                        let galley = ui.painter().layout_no_wrap(
                            badge_text,
                            FontId::proportional(11.5),
                            text_col,
                        );
                        let pad = Vec2::new(7.0, 3.5);
                        let sz = galley.size() + pad * 2.0;
                        let bx = (cursor_pos.x + 16.0)
                            .clamp(rect.left() + 8.0, (rect.right() - sz.x - 8.0).max(rect.left() + 8.0));
                        let by = (cursor_pos.y - sz.y - 10.0)
                            .clamp(rect.top() + 8.0, (rect.bottom() - sz.y - 8.0).max(rect.top() + 8.0));
                        let pill = Rect::from_min_size(Pos2::new(bx, by), sz);
                        ui.painter().rect_filled(pill, 4.0, fill_col);
                        ui.painter().rect_stroke(
                            pill,
                            4.0_f32,
                            Stroke::new(1.3_f32, border_col),
                            egui::StrokeKind::Inside,
                        );
                        ui.painter().galley(pill.min + pad, galley, text_col);
                    }
                }

                // Interactive 2-Step HoleWizard 3D Crosshair + Target Circle + Cursor Coordinate Pill
                if let Some(ref cmd) = self.pending_cmd {
                    if let (Some(stage), Some(fr), Some((bore_d, outer_d))) = (
                        cmd.hole_pick_stage,
                        cmd.hole_plane_frame(),
                        cmd.hole_preview_diameters_mm(),
                    ) {
                        if matches!(
                            stage,
                            HolePickStage::PlacePoint { .. } | HolePickStage::PointPlaced { .. }
                        ) {
                            let vp_painter = ui.painter_at(rect);
                            let fo_hole = self
                                .camera
                                .floating_origin_frame(rect.width() / rect.height().max(1.0));
                            let draw_hole_target =
                                |center_w: [f64; 3], col: Color32, draw_outer: bool| {
                                    let draw_ring = |radius_mm: f64, width: f32| {
                                        if radius_mm <= 0.1 {
                                            return;
                                        }
                                        let segs = 32usize;
                                        let mut pts: Vec<Pos2> = Vec::with_capacity(segs + 1);
                                        for i in 0..=segs {
                                            let ang =
                                                (i as f64 / segs as f64) * std::f64::consts::TAU;
                                            let ca = ang.cos() * radius_mm;
                                            let sa = ang.sin() * radius_mm;
                                            let wpt = [
                                                center_w[0]
                                                    + ca * fr.u_axis[0]
                                                    + sa * fr.v_axis[0],
                                                center_w[1]
                                                    + ca * fr.u_axis[1]
                                                    + sa * fr.v_axis[1],
                                                center_w[2]
                                                    + ca * fr.u_axis[2]
                                                    + sa * fr.v_axis[2],
                                            ];
                                            if let Some(px) = project_world_f64_to_viewport(
                                                &fo_hole,
                                                wpt,
                                                rect.width(),
                                                rect.height(),
                                            ) {
                                                pts.push(Pos2::new(
                                                    rect.left() + px.x,
                                                    rect.top() + px.y,
                                                ));
                                            }
                                        }
                                        if pts.len() >= 3 {
                                            vp_painter
                                                .add(egui::Shape::line(pts, Stroke::new(width, col)));
                                        }
                                    };

                                    draw_ring(bore_d * 0.5, 1.8_f32);
                                    if draw_outer && outer_d > bore_d + 0.5 {
                                        draw_ring(outer_d * 0.5, 1.1_f32);
                                    }

                                    // 3D crosshair aligned with hole plane U/V axes
                                    let arm = (outer_d * 0.65).max(6.0);
                                    for axis in [fr.u_axis, fr.v_axis] {
                                        let a = [
                                            center_w[0] - arm * axis[0],
                                            center_w[1] - arm * axis[1],
                                            center_w[2] - arm * axis[2],
                                        ];
                                        let b = [
                                            center_w[0] + arm * axis[0],
                                            center_w[1] + arm * axis[1],
                                            center_w[2] + arm * axis[2],
                                        ];
                                        if let (Some(pa), Some(pb)) = (
                                            project_world_f64_to_viewport(
                                                &fo_hole,
                                                a,
                                                rect.width(),
                                                rect.height(),
                                            ),
                                            project_world_f64_to_viewport(
                                                &fo_hole,
                                                b,
                                                rect.width(),
                                                rect.height(),
                                            ),
                                        ) {
                                            vp_painter.line_segment(
                                                [
                                                    Pos2::new(rect.left() + pa.x, rect.top() + pa.y),
                                                    Pos2::new(rect.left() + pb.x, rect.top() + pb.y),
                                                ],
                                                Stroke::new(1.3_f32, col),
                                            );
                                        }
                                    }
                                    if let Some(pc) = project_world_f64_to_viewport(
                                        &fo_hole,
                                        center_w,
                                        rect.width(),
                                        rect.height(),
                                    ) {
                                        vp_painter.circle_filled(
                                            Pos2::new(rect.left() + pc.x, rect.top() + pc.y),
                                            3.5_f32,
                                            col,
                                        );
                                    }
                                };

                            if matches!(stage, HolePickStage::PointPlaced { .. }) {
                                if let Some(placed_w) = cmd.hole_center_world() {
                                    draw_hole_target(placed_w, CAD_GREEN, true);
                                }
                            }
                            if let Some(hover_w) = cmd.hole_hover_world {
                                draw_hole_target(hover_w, HAINBUCH_RED, true);
                            }
                        }
                    }
                }
                if let Some((cursor_pos, badge_text, border_col)) = hole_cursor_badge {
                    let galley = ui.painter().layout_no_wrap(
                        badge_text,
                        FontId::proportional(11.5),
                        CAD_NAVY,
                    );
                    let pad = Vec2::new(7.0, 3.5);
                    let sz = galley.size() + pad * 2.0;
                    let bx = (cursor_pos.x + 16.0).clamp(
                        rect.left() + 8.0,
                        (rect.right() - sz.x - 8.0).max(rect.left() + 8.0),
                    );
                    let by = (cursor_pos.y - sz.y - 10.0).clamp(
                        rect.top() + 8.0,
                        (rect.bottom() - sz.y - 8.0).max(rect.top() + 8.0),
                    );
                    let pill = Rect::from_min_size(Pos2::new(bx, by), sz);
                    ui.painter().rect_filled(
                        pill,
                        4.0,
                        Color32::from_rgba_unmultiplied(255, 250, 245, 246),
                    );
                    ui.painter().rect_stroke(
                        pill,
                        4.0_f32,
                        Stroke::new(1.3_f32, border_col),
                        egui::StrokeKind::Inside,
                    );
                    ui.painter().galley(pill.min + pad, galley, CAD_NAVY);
                }

                // Draw Marquee Box overlay when dragging
                if let (Some(p0), Some(p1)) = (self.marquee_start, self.marquee_current) {
                    if p0.distance(p1) > 4.0 {
                        let mrect = Rect::from_two_pos(p0, p1);
                        let is_window = p1.x >= p0.x;
                        let (fill, stroke_col) = if is_window {
                            (Color32::from_rgba_unmultiplied(22, 101, 216, 36), CAD_BLUE)
                        } else {
                            (Color32::from_rgba_unmultiplied(16, 124, 65, 36), CAD_GREEN)
                        };
                        ui.painter().rect_filled(mrect, 0.0, fill);
                        ui.painter().rect_stroke(
                            mrect,
                            0.0_f32,
                            Stroke::new(1.3_f32, stroke_col),
                            egui::StrokeKind::Inside,
                        );
                    }
                }

                // Live 3D MBD / PMI Viewport Overlay (ISO Datums & GD&T Feature Control Frames)
                // Always driven by single source of truth `self.ctrl.doc.{pmi_datums, pmi_gdt}`!
                if self.panels.show_3d_pmi
                    && self.active_sketch_id.is_none()
                    && (!self.ctrl.doc.pmi_datums.is_empty() || !self.ctrl.doc.pmi_gdt.is_empty())
                {
                    let mut pmi_drw = self.workspaces.drawing.drawing_cfg.clone();
                    pmi_drw.datum_tags = self.ctrl.doc.pmi_datums.clone();
                    pmi_drw.gdt_callouts = self.ctrl.doc.pmi_gdt.clone();
                    let datum_hints = self.dimxpert.datum_face_hints();
                    let pmi_callouts = crate::viewport::build_3d_pmi_anchors_with_hints(
                        &self.ctrl.mesh,
                        &pmi_drw,
                        &datum_hints,
                    );
                    crate::viewport::draw_3d_pmi_overlay(
                        &ui.painter_at(rect),
                        rect,
                        &self.camera,
                        &pmi_callouts,
                    );
                }

                // Interactive 3D View Cube + XYZ Triad (top-right corner, safely below Heads-Up toolbar)
                draw_view_cube(ui, rect, &mut self.camera);

                // Hainbuch CAD Heads-Up View Toolbar (top-center inside 3D viewport)
                let has_normal_target = self.selected_plane.is_some()
                    || {
                        let pf = self.selection.primary_face();
                        pf != 0
                            && self
                                .ctrl
                                .mesh
                                .faces
                                .iter()
                                .any(|f| f.id == pf && f.is_planar)
                    };
                let heads_up_state = HeadsUpState {
                    can_go_back: self.camera.can_go_back(),
                    section_active: self.section.enabled,
                    display_mode: self.display_mode,
                    projection: self.camera.projection,
                    show_planes: self.show_planes,
                    show_plane_labels: self.show_plane_labels,
                    show_grid: self.show_grid,
                    show_cosmetic_threads: self.show_cosmetic_threads,
                    show_mesh_wireframe: self.show_mesh_wireframe,
                    mesh_quality: self.ctrl.mesh_quality_preset,
                    has_normal_target,
                    in_sketch_mode: self.active_sketch_id.is_some(),
                    mouse_gestures_enabled: self.panels.mouse_gestures_enabled,
                };
                match draw_heads_up_toolbar(ctx, rect, &heads_up_state) {
                    HeadsUpAction::None => {}
                    HeadsUpAction::ZoomToFit => {
                        Self::frame_camera_for_doc(&mut self.camera, &self.ctrl);
                    }
                    HeadsUpAction::PreviousView => {
                        if self.camera.pop_previous_view() {
                            self.status_toast = "Vorherige Ansicht wiederhergestellt".into();
                        }
                    }
                    HeadsUpAction::ToggleSection => {
                        self.section.enabled = !self.section.enabled;
                    }
                    HeadsUpAction::SetStandardView(v) => {
                        self.camera.transition_to_standard_view(v);
                    }
                    HeadsUpAction::AlignNormalToTarget => {
                        self.align_normal_to_active_target();
                    }
                    HeadsUpAction::SetDisplayMode(m) => {
                        self.display_mode = m;
                        self.status_toast = format!("Darstellungsart: {}", m.label());
                    }
                    HeadsUpAction::ToggleProjection => {
                        self.camera.projection = self.camera.projection.toggle();
                        self.status_toast = format!(
                            "Projektion: {}",
                            self.camera.projection.short_label()
                        );
                    }
                    HeadsUpAction::TogglePlanes => {
                        self.show_planes = !self.show_planes;
                    }
                    HeadsUpAction::TogglePlaneLabels => {
                        self.show_plane_labels = !self.show_plane_labels;
                    }
                    HeadsUpAction::ToggleGrid => {
                        self.show_grid = !self.show_grid;
                    }
                    HeadsUpAction::ToggleCosmeticThreads => {
                        self.show_cosmetic_threads = !self.show_cosmetic_threads;
                    }
                    HeadsUpAction::ToggleMeshWireframe => {
                        self.show_mesh_wireframe = !self.show_mesh_wireframe;
                        self.status_toast = if self.show_mesh_wireframe {
                            format!(
                                "Dreiecks-Netz (Wireframe) aktiv ({} Dreiecke)",
                                self.ctrl.mesh.indices.len() / 3
                            )
                        } else {
                            "Dreiecks-Netz (Wireframe) ausgeblendet".into()
                        };
                    }
                    HeadsUpAction::SetMeshQuality(preset) => {
                        if self.ctrl.set_mesh_quality_preset(preset) {
                            let tris = self.ctrl.mesh.indices.len() / 3;
                            self.status_toast = format!(
                                "Mesh-Qualitaet: {} ({tris} Dreiecke)",
                                preset.label_de()
                            );
                        }
                    }
                    HeadsUpAction::ToggleMouseGestures => {
                        self.panels.mouse_gestures_enabled = !self.panels.mouse_gestures_enabled;
                        self.status_toast = if self.panels.mouse_gestures_enabled {
                            "Mausgesten-Rad (Rechtsklick-Ziehen) aktiviert".into()
                        } else {
                            "Mausgesten deaktiviert (Rechtsklick-Ziehen = Pan)".into()
                        };
                    }
                }

                // Hainbuch CAD Selection Breadcrumbs (top-left inside 3D viewport)
                let sel_feat_pair = self.tree_state.selected_feature.and_then(|fid| {
                    self.ctrl
                        .doc
                        .feature(fid)
                        .map(|f| (fid, f.name.as_str()))
                });
                let sel_plane_pair = self
                    .selected_plane
                    .map(|pt| (pt, self.plane_display_name(pt)));
                let breadcrumbs = build_selection_breadcrumbs(
                    &self.ctrl.doc.name,
                    self.ctrl.solid.is_some(),
                    sel_feat_pair,
                    sel_plane_pair,
                    &self.selection.selected_faces,
                    &self.selection.selected_edges,
                    self.selection.body_selected,
                );
                match draw_selection_breadcrumbs(ctx, rect, &breadcrumbs) {
                    BreadcrumbAction::None => {}
                    BreadcrumbAction::SelectPart => {
                        self.selection.clear();
                        self.selected_plane = None;
                        self.tree_state.selected_feature = None;
                        self.status_toast = format!("Bauteil '{}' ausgewaehlt", self.ctrl.doc.name);
                    }
                    BreadcrumbAction::SelectBody => {
                        self.selection.clear();
                        self.selected_plane = None;
                        self.selection.body_selected = true;
                        self.status_toast = "Volumenkoerper ausgewaehlt".into();
                    }
                    BreadcrumbAction::SelectFeature(fid) => {
                        self.tree_state.selected_feature = Some(fid);
                        if self.panels.unified_left_tabs {
                            self.panels.select_left_tab(LeftManagerTab::PropertyManager);
                        }
                    }
                    BreadcrumbAction::SelectPlane(pt) => {
                        self.selection.clear();
                        self.selected_plane = Some(pt);
                        match pt {
                            PlaneTarget::Standard(_) => {
                                self.tree_state.selected_feature = None;
                            }
                            PlaneTarget::Feature(fid) => {
                                self.tree_state.selected_feature = Some(fid);
                            }
                        }
                    }
                    BreadcrumbAction::SelectFace(fid) => {
                        self.selection.clear();
                        self.selected_plane = None;
                        self.selection.selected_faces.push(fid);
                        self.status_toast = format!("Flaeche #{fid} ausgewaehlt");
                    }
                    BreadcrumbAction::SelectEdge(eid) => {
                        self.selection.clear();
                        self.selected_plane = None;
                        self.selection.selected_edges.push(eid);
                        self.status_toast = format!("Kante #{eid} ausgewaehlt");
                    }
                }

                // Hainbuch CAD Radial Mouse Gesture Wheel overlay (foreground when active)
                draw_mouse_gesture_wheel(ui, &self.mouse_gesture);

                // Floating top-center HUD Banner during awaiting_sketch_plane OR editing_sketch_plane_for mode
                let mut banner_cancel = false;
                let mut new_banner_hover: Option<PlaneTarget> = None;
                if picking_plane_mode {
                    let edit_fid_opt = self.editing_sketch_plane_for;
                    let banner_title = if let Some(edit_fid) = edit_fid_opt {
                        format!(
                            "Skizzenebene aendern fuer Skizze #{edit_fid}: Klicke Ebene (Vorne/Oben/Rechts/Hinten/Unten/Links), Ref-Ebene oder 3D-Planflaeche"
                        )
                    } else if let Some(pending_tool) = self.pending_sketch_tool {
                        format!(
                            "Ebene oder Planflaeche fuer Skizze mit '{}' anklicken (Vorne / Oben / Rechts oder 3D-Flaeche) - [Esc] Abbrechen",
                            pending_tool.label_de()
                        )
                    } else if self.ctrl.doc.features.is_empty() {
                        "Start: Bitte zuerst eine Ebene waehlen (direkt im 3D-Fenster oder hier klicken)"
                            .to_string()
                    } else {
                        "Ebene oder Planflaeche fuer neue Skizze anklicken (Vorne / Oben / Rechts oder 3D-Flaeche) - [Esc] Abbrechen"
                            .to_string()
                    };
                    let banner_ref_planes: Vec<(FeatureId, String)> = if let Some(edit_fid) =
                        edit_fid_opt
                    {
                        self.ctrl
                            .doc
                            .features
                            .iter()
                            .take_while(|f| f.id != edit_fid)
                            .filter(|f| !f.suppressed && matches!(f.kind, FeatureKind::RefPlane { .. }))
                            .map(|f| (f.id, f.name.clone()))
                            .collect()
                    } else {
                        self.ctrl
                            .doc
                            .features
                            .iter()
                            .filter(|f| !f.suppressed && matches!(f.kind, FeatureKind::RefPlane { .. }))
                            .map(|f| (f.id, f.name.clone()))
                            .collect()
                    };
                    let banner_max_w = (rect.width() - 28.0).clamp(280.0, 740.0);
                    egui::Area::new(egui::Id::new("sketch_plane_select_banner_v3"))
                        .anchor(
                            egui::Align2::CENTER_TOP,
                            Vec2::new(
                                rect.center().x - ctx.screen_rect().center().x,
                                rect.top() + 46.0 - ctx.screen_rect().top(),
                            ),
                        )
                        .constrain_to(rect)
                        .show(ctx, |ui| {
                            ui.set_max_width(banner_max_w);
                            egui::Frame::popup(ui.style())
                                .fill(Color32::from_rgba_unmultiplied(255, 250, 242, 246))
                                .stroke(Stroke::new(
                                    1.5_f32,
                                    if edit_fid_opt.is_some() {
                                        CAD_BLUE
                                    } else {
                                        HAINBUCH_RED
                                    },
                                ))
                                .show(ui, |ui| {
                                    ui.vertical_centered(|ui| {
                                        ui.label(
                                            egui::RichText::new(banner_title)
                                                .strong()
                                                .size(11.8)
                                                .color(CAD_NAVY),
                                        );
                                        ui.add_space(3.0);
                                        ui.horizontal_wrapped(|ui| {
                                            ui.label(
                                                egui::RichText::new("Schnellwahl:")
                                                    .small()
                                                    .color(CAD_MUTED),
                                            );
                                            for bp in [
                                                BasePlane::Front,
                                                BasePlane::Top,
                                                BasePlane::Right,
                                                BasePlane::Back,
                                                BasePlane::Bottom,
                                                BasePlane::Left,
                                            ] {
                                                let col = bp.color();
                                                let btn_col = Color32::from_rgb(
                                                    (col[0] * 185.0) as u8,
                                                    (col[1] * 185.0) as u8,
                                                    (col[2] * 185.0) as u8,
                                                );
                                                let btn = ui.small_button(
                                                    egui::RichText::new(bp.short_label())
                                                        .strong()
                                                        .color(btn_col),
                                                );
                                                if btn.hovered() {
                                                    new_banner_hover =
                                                        Some(PlaneTarget::Standard(bp));
                                                }
                                                if btn.clicked() {
                                                    sketch_pick_plane =
                                                        Some(PlaneTarget::Standard(bp));
                                                }
                                            }
                                            for (rfid, rname) in &banner_ref_planes {
                                                let btn = ui.small_button(
                                                    egui::RichText::new(rname)
                                                        .strong()
                                                        .color(CAD_AMBER),
                                                );
                                                if btn.hovered() {
                                                    new_banner_hover =
                                                        Some(PlaneTarget::Feature(*rfid));
                                                }
                                                if btn.clicked() {
                                                    sketch_pick_plane =
                                                        Some(PlaneTarget::Feature(*rfid));
                                                }
                                            }
                                            ui.separator();
                                            if ui
                                                .small_button(
                                                    egui::RichText::new("Abbrechen")
                                                        .color(HAINBUCH_RED),
                                                )
                                                .clicked()
                                            {
                                                banner_cancel = true;
                                            }
                                        });
                                    });
                                });
                        });
                }
                if new_banner_hover != self.banner_hover_plane {
                    self.banner_hover_plane = new_banner_hover;
                    ctx.request_repaint();
                }

                // Floating top-center HUD Banner during 2-step interactive HoleWizard placement
                let mut hole_banner_reset_face = false;
                let mut hole_banner_commit = false;
                let mut hole_banner_cancel = false;
                if !picking_plane_mode && self.tool != ViewportTool::Measure {
                    if let Some(ref cmd) = self.pending_cmd {
                        if let Some(stage) = cmd.hole_pick_stage {
                            let is_en =
                                crate::ui::i18n::active_language() == crate::ui::UiLanguage::En;
                            let unit = crate::ui::i18n::active_unit_system();
                            let (title_txt, border_col, show_ok, show_change_face) = match stage {
                                HolePickStage::SelectFace => (
                                    if is_en {
                                        "Hole (Step 1/2): Click a planar target face in the 3D viewport".to_string()
                                    } else {
                                        "Bohrung (Schritt 1/2): Bitte zuerst eine ebene Ziel-Flaeche im 3D-Viewport anklicken".to_string()
                                    },
                                    HAINBUCH_RED,
                                    false,
                                    false,
                                ),
                                HolePickStage::PlacePoint { face_id } => {
                                    let fine_str = match unit {
                                        crate::ui::i18n::UnitSystem::Mm => {
                                            if is_en { "0.1 mm" } else { "0,1 mm" }
                                        }
                                        crate::ui::i18n::UnitSystem::Inch => "0.004 in",
                                    };
                                    (
                                        if is_en {
                                            format!(
                                                "Hole (Step 2/2): Click center point on face F{face_id} (Alt = {fine_str} grid)"
                                            )
                                        } else {
                                            format!(
                                                "Bohrung (Schritt 2/2): Jetzt Punkt auf Flaeche F{face_id} anklicken (Alt = {fine_str} Raster)"
                                            )
                                        },
                                        CAD_BLUE,
                                        false,
                                        true,
                                    )
                                }
                                HolePickStage::PointPlaced { face_id } => {
                                    let (hx, hy) =
                                        if let FeatureKind::HoleWizard { x_mm, y_mm, .. } = &cmd.kind
                                        {
                                            (*x_mm, *y_mm)
                                        } else {
                                            (0.0, 0.0)
                                        };
                                    let xy_txt = format!(
                                        "X = {}, Y = {}",
                                        unit.format_length(hx),
                                        unit.format_length(hy)
                                    );
                                    let target_de = if face_id > 0 {
                                        format!("F{face_id}")
                                    } else {
                                        "Ebene".to_string()
                                    };
                                    let target_en = if face_id > 0 {
                                        format!("F{face_id}")
                                    } else {
                                        "plane".to_string()
                                    };
                                    (
                                        if is_en {
                                            format!(
                                                "Hole placed on {target_en} ({xy_txt}) - click face to reposition"
                                            )
                                        } else {
                                            format!(
                                                "Bohrung auf {target_de} gesetzt ({xy_txt}) - Klick auf Flaeche versetzt"
                                            )
                                        },
                                        CAD_GREEN,
                                        true,
                                        true,
                                    )
                                }
                            };
                            let banner_max_w = (rect.width() - 28.0).clamp(280.0, 740.0);
                            egui::Area::new(egui::Id::new("hole_wizard_two_step_banner_v11"))
                                .anchor(
                                    egui::Align2::CENTER_TOP,
                                    Vec2::new(
                                        rect.center().x - ctx.screen_rect().center().x,
                                        rect.top() + 46.0 - ctx.screen_rect().top(),
                                    ),
                                )
                                .constrain_to(rect)
                                .show(ctx, |ui| {
                                    ui.set_max_width(banner_max_w);
                                    egui::Frame::popup(ui.style())
                                        .fill(Color32::from_rgba_unmultiplied(248, 251, 255, 246))
                                        .stroke(Stroke::new(1.5_f32, border_col))
                                        .show(ui, |ui| {
                                            ui.horizontal_wrapped(|ui| {
                                                ui.label(
                                                    egui::RichText::new(title_txt)
                                                        .strong()
                                                        .size(11.8)
                                                        .color(CAD_NAVY),
                                                );
                                                if show_ok
                                                    && ui
                                                        .small_button(
                                                            egui::RichText::new("OK")
                                                                .strong()
                                                                .color(CAD_GREEN),
                                                        )
                                                        .clicked()
                                                {
                                                    hole_banner_commit = true;
                                                }
                                                if show_change_face
                                                    && ui
                                                        .small_button(
                                                            egui::RichText::new("Andere Flaeche")
                                                                .color(CAD_BLUE),
                                                        )
                                                        .clicked()
                                                {
                                                    hole_banner_reset_face = true;
                                                }
                                                if ui
                                                    .small_button(
                                                        egui::RichText::new("Abbrechen")
                                                            .color(HAINBUCH_RED),
                                                    )
                                                    .clicked()
                                                {
                                                    hole_banner_cancel = true;
                                                }
                                            });
                                        });
                                });
                        }
                    }
                }
                if hole_banner_reset_face {
                    if let Some(ref mut cmd) = self.pending_cmd {
                        cmd.reset_hole_face_selection();
                    }
                    self.selection.selected_faces.clear();
                    self.status_toast =
                        "Bohrung Schritt 1/2: Bitte eine neue ebene 3D-Flaeche anklicken".into();
                } else if hole_banner_commit {
                    self.commit_pending_feature();
                } else if hole_banner_cancel {
                    self.cancel_pending_cmd(ctx);
                    self.status_toast = "Bohrungsassistent abgebrochen".into();
                }

                // Compact Hainbuch CAD floating mini action bar when any plane is selected
                let mut mini_sketch: Option<PlaneTarget> = None;
                let mut mini_normal: Option<PlaneTarget> = None;
                let mut mini_offset: Option<PlaneTarget> = None;
                let mut mini_toggle_vis: Option<PlaneTarget> = None;
                if !picking_plane_mode && self.pending_cmd.is_none() {
                    if let Some(sel_pt) = self.selected_plane {
                        let pname = self.plane_display_name(sel_pt);
                        let is_vis = self.is_plane_persistently_visible(sel_pt);
                        let mini_max_w = (rect.width() - 28.0).clamp(240.0, 560.0);
                        egui::Area::new(egui::Id::new("plane_mini_toolbar_v3"))
                            .anchor(
                                egui::Align2::CENTER_TOP,
                                Vec2::new(
                                    rect.center().x - ctx.screen_rect().center().x,
                                    rect.top() + 46.0 - ctx.screen_rect().top(),
                                ),
                            )
                            .constrain_to(rect)
                            .show(ctx, |ui| {
                                ui.set_max_width(mini_max_w);
                                egui::Frame::popup(ui.style())
                                    .fill(Color32::from_rgba_unmultiplied(250, 252, 255, 244))
                                    .stroke(Stroke::new(1.2_f32, CAD_BLUE))
                                    .show(ui, |ui| {
                                        ui.horizontal_wrapped(|ui| {
                                            ui.label(
                                                egui::RichText::new(&pname)
                                                    .strong()
                                                    .size(11.5)
                                                    .color(CAD_NAVY),
                                            );
                                            if !is_vis {
                                                ui.label(
                                                    egui::RichText::new("(aus)")
                                                        .small()
                                                        .color(CAD_MUTED),
                                                );
                                            }
                                            ui.separator();
                                            if ui
                                                .small_button(
                                                    egui::RichText::new("Skizze")
                                                        .strong()
                                                        .color(HAINBUCH_RED),
                                                )
                                                .on_hover_text(
                                                    "Neue Skizze auf dieser Ebene starten",
                                                )
                                                .clicked()
                                            {
                                                mini_sketch = Some(sel_pt);
                                            }
                                            if ui
                                                .small_button("Normal auf")
                                                .on_hover_text("Kamera normal zur Ebene ausrichten")
                                                .clicked()
                                            {
                                                mini_normal = Some(sel_pt);
                                            }
                                            if ui
                                                .small_button("Versetzte Ebene")
                                                .on_hover_text(
                                                    "Neue parallele Versatz-Ebene erstellen",
                                                )
                                                .clicked()
                                            {
                                                mini_offset = Some(sel_pt);
                                            }
                                            if ui
                                                .small_button("Ein/Aus")
                                                .on_hover_text(if is_vis {
                                                    "Ebene im 3D-Viewport ausblenden"
                                                } else {
                                                    "Ebene im 3D-Viewport einblenden"
                                                })
                                                .clicked()
                                            {
                                                mini_toggle_vis = Some(sel_pt);
                                            }
                                        });
                                    });
                            });
                    }
                }

                // Execute deferred sketch-plane / edit-sketch-plane / mini-toolbar actions cleanly
                if banner_cancel {
                    let was_edit = self.editing_sketch_plane_for.is_some();
                    self.awaiting_sketch_plane = false;
                    self.editing_sketch_plane_for = None;
                    self.pending_sketch_tool = None;
                    self.banner_hover_plane = None;
                    self.status_toast = if was_edit {
                        "Skizzenebene aendern abgebrochen".into()
                    } else {
                        "Skizzen-Ebenenauswahl abgebrochen".into()
                    };
                } else if let Some(edit_fid) = self.editing_sketch_plane_for {
                    if let Some(pt) = sketch_pick_plane {
                        let target = match pt {
                            PlaneTarget::Standard(bp) => SketchPlaneTarget::Base(bp),
                            PlaneTarget::Feature(rf) => SketchPlaneTarget::RefPlane(rf),
                        };
                        self.change_sketch_plane(edit_fid, target);
                    } else if let Some(fid) = sketch_pick_face {
                        self.change_sketch_plane(edit_fid, SketchPlaneTarget::PlanarFace(fid));
                    }
                } else if let Some(pt) = sketch_pick_plane.or(mini_sketch) {
                    match pt {
                        PlaneTarget::Standard(bp) => self.create_new_sketch_on_plane(bp),
                        PlaneTarget::Feature(fid) => self.create_new_sketch_on_ref_plane(fid),
                    }
                } else if let Some(fid) = sketch_pick_face {
                    self.create_sketch_on_face_id(fid);
                }
                if let Some(pt) = mini_normal {
                    self.align_camera_to_plane(pt);
                }
                if let Some(pt) = mini_offset {
                    self.start_offset_plane_from_target(pt);
                }
                if let Some(pt) = mini_toggle_vis {
                    self.toggle_plane_visibility(pt);
                }

                // Unified 3D Overlays Legend / Quick-Close Chips (bottom-right of 3D viewport)
                if fem_legend_max.is_some() || cam_overlay_active {
                    egui::Area::new(egui::Id::new("viewport_3d_overlays_legend_v3"))
                        .anchor(
                            egui::Align2::RIGHT_BOTTOM,
                            Vec2::new(
                                rect.right() - 10.0 - ctx.screen_rect().right(),
                                rect.bottom() - 10.0 - ctx.screen_rect().bottom(),
                            ),
                        )
                        .constrain_to(rect)
                        .show(ctx, |ui| {
                            egui::Frame::popup(ui.style())
                                .fill(Color32::from_rgba_unmultiplied(250, 252, 255, 240))
                                .show(ui, |ui| {
                                    if let Some(max_mpa) = fem_legend_max {
                                        ui.horizontal(|ui| {
                                            ui.label(
                                                egui::RichText::new(format!(
                                                    "FEM Von-Mises: 0 .. {max_mpa:.1} MPa"
                                                ))
                                                .small()
                                                .strong()
                                                .color(CAD_NAVY),
                                            );
                                            if ui.small_button("Heatmap Aus").clicked() {
                                                self.workspaces.fem.show_3d_heatmap = false;
                                            }
                                        });
                                        let (bar_rect, _) = ui.allocate_exact_size(
                                            Vec2::new(190.0, 10.0),
                                            Sense::hover(),
                                        );
                                        let cols = [
                                            Color32::from_rgb(20, 61, 199),
                                            Color32::from_rgb(15, 184, 224),
                                            Color32::from_rgb(36, 199, 87),
                                            Color32::from_rgb(250, 209, 26),
                                            Color32::from_rgb(230, 31, 36),
                                        ];
                                        let seg_w = bar_rect.width() / (cols.len() as f32);
                                        for (i, &c) in cols.iter().enumerate() {
                                            let r = Rect::from_min_size(
                                                Pos2::new(
                                                    bar_rect.left() + i as f32 * seg_w,
                                                    bar_rect.top(),
                                                ),
                                                Vec2::new(seg_w + 0.5, bar_rect.height()),
                                            );
                                            ui.painter().rect_filled(r, 0.0, c);
                                        }
                                    }
                                    if cam_overlay_active {
                                        ui.horizontal(|ui| {
                                            ui.label(
                                                egui::RichText::new(
                                                    "CAM 3D-Wege (Blau=G1, Gelb=G0, Rot=Spannmittel)",
                                                )
                                                .small()
                                                .color(CAD_BLUE),
                                            );
                                            if ui.small_button("CAM-Wege Aus").clicked() {
                                                self.workspaces.cam.show_3d_toolpath = false;
                                            }
                                        });
                                    }
                                });
                        });
                }

                // Hover/selection geometry summary chip (bottom-left of viewport)
                if let Some(info) = self.selection_summary(&self.ctrl.mesh) {
                    ui.painter().text(
                        rect.left_bottom() + Vec2::new(12.0, -12.0),
                        egui::Align2::LEFT_BOTTOM,
                        info,
                        FontId::proportional(12.0),
                        CAD_NAVY,
                    );
                }
            });
    }

    pub(crate) fn build_measure_pick(
        mesh: &hainbuch_kernel::RenderMesh,
        face_id: Option<u32>,
        edge_id: Option<u32>,
        pt_mm_f64: [f64; 3],
        precision: PickPrecision,
    ) -> Option<MeasurePick> {
        let unit = crate::ui::i18n::active_unit_system();
        if let Some(eid) = edge_id {
            if let Some(e) = mesh.edges.iter().find(|e| e.id == eid) {
                let extra = if e.is_circular {
                    format!(
                        "Kreis Ø{} (R{}) - L={}",
                        unit.format_length(e.radius_mm * 2.0),
                        unit.format_length(e.radius_mm),
                        unit.format_length(e.length_mm)
                    )
                } else {
                    format!("Laenge {}", unit.format_length(e.length_mm))
                };
                let edge_prec = if e.has_exact_midpoint_f64() {
                    PickPrecision::FloatingOriginF64
                } else {
                    PickPrecision::LegacyWorldF32
                };
                return Some(MeasurePick {
                    label: format!("Kante #{eid}"),
                    point_mm_f64: e.midpoint_world_f64(),
                    precision: edge_prec,
                    extra,
                });
            }
        }
        if let Some(fid) = face_id {
            if let Some(f) = mesh.faces.iter().find(|f| f.id == fid) {
                let extra = if f.is_cylindrical {
                    format!(
                        "Zylinder Ø{} - Flaeche {}",
                        unit.format_length(f.radius_mm * 2.0),
                        unit.format_area_mm2(f.area_mm2)
                    )
                } else if f.is_planar {
                    format!("Planflaeche - {}", unit.format_area_mm2(f.area_mm2))
                } else {
                    format!("B-Rep Flaeche - {}", unit.format_area_mm2(f.area_mm2))
                };
                return Some(MeasurePick {
                    label: format!("Flaeche #{fid}"),
                    point_mm_f64: pt_mm_f64,
                    precision,
                    extra,
                });
            }
        }
        None
    }

    fn record_measure_pick(
        &mut self,
        mesh: &hainbuch_kernel::RenderMesh,
        face_id: Option<u32>,
        edge_id: Option<u32>,
        pt_mm_f64: [f64; 3],
        precision: PickPrecision,
    ) {
        if self.measure_picks.len() >= 2 {
            self.measure_picks.clear();
        }
        if let Some(pick) = Self::build_measure_pick(mesh, face_id, edge_id, pt_mm_f64, precision) {
            self.measure_picks.push(pick);
        }
    }

    fn selection_summary(&self, mesh: &hainbuch_kernel::RenderMesh) -> Option<String> {
        let unit = crate::ui::i18n::active_unit_system();
        let eid = if self.selection.hover_edge != 0 {
            self.selection.hover_edge
        } else {
            self.selection.primary_edge()
        };
        if eid != 0 {
            if let Some(e) = mesh.edges.iter().find(|e| e.id == eid) {
                return Some(if e.is_circular {
                    format!(
                        "Kante #{} - Kreis Ø{} (R{}) - L={}",
                        e.id,
                        unit.format_length(e.radius_mm * 2.0),
                        unit.format_length(e.radius_mm),
                        unit.format_length(e.length_mm)
                    )
                } else {
                    format!(
                        "Kante #{} - Laenge {}",
                        e.id,
                        unit.format_length(e.length_mm)
                    )
                });
            }
        }
        let fid = if self.selection.hover_face != 0 {
            self.selection.hover_face
        } else {
            self.selection.primary_face()
        };
        if fid != 0 {
            if let Some(f) = mesh.faces.iter().find(|f| f.id == fid) {
                return Some(if f.is_cylindrical {
                    format!(
                        "Flaeche #{} - Zylindrisch Ø{} - {}",
                        f.id,
                        unit.format_length(f.radius_mm * 2.0),
                        unit.format_area_mm2(f.area_mm2)
                    )
                } else if f.is_planar {
                    format!(
                        "Flaeche #{} - Planar - {}",
                        f.id,
                        unit.format_area_mm2(f.area_mm2)
                    )
                } else {
                    format!(
                        "Flaeche #{} - B-Rep - {}",
                        f.id,
                        unit.format_area_mm2(f.area_mm2)
                    )
                });
            }
        }
        if let Some(pt) = self
            .tree_state
            .hovered_plane
            .or(self.banner_hover_plane)
            .or(self.hover_plane)
            .or(self.selected_plane)
        {
            return Some(self.plane_hover_badge_text(pt));
        }
        None
    }

    pub(crate) fn delete_selected_tree_features(&mut self) {
        let mut targets: Vec<FeatureId> = self.tree_state.multi_selected.clone();
        if let Some(sel) = self.tree_state.selected_feature {
            if !targets.contains(&sel) {
                targets.push(sel);
            }
        }
        if targets.is_empty() {
            return;
        }
        match self.ctrl.delete_features_checked_with_undo(&targets) {
            Ok((deleted, errors)) => {
                self.tree_state
                    .multi_selected
                    .retain(|id| !deleted.contains(id));
                if let Some(sel) = self.tree_state.selected_feature {
                    if deleted.contains(&sel) {
                        self.tree_state.selected_feature = None;
                    }
                }
                self.cancel_pending_cmd_headless();
                self.ctrl.rebuild();
                self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
                self.featureworks_report = None;
                self.sync_pmi_from_part_to_drawing();
                self.workspaces.optimize.force_resync();
                self.sync_fem_and_evidence_freshness();
                self.status_toast = if deleted.len() == 1 && errors.is_empty() {
                    format!("Feature #{} geloescht", deleted[0])
                } else if errors.is_empty() {
                    format!("{} Features geloescht", deleted.len())
                } else {
                    format!("{} Feature(s) geloescht ({})", deleted.len(), errors[0])
                };
            }
            Err(msg) => {
                self.status_toast = msg;
            }
        }
    }

    fn edge_handle_anchor_and_axis(&self, edge_id: Option<u32>) -> Option<(Vec3, Vec3)> {
        let eid = edge_id?;
        let edge = self.ctrl.mesh.edges.iter().find(|e| e.id == eid)?;
        let mid = Vec3::new(edge.midpoint[0], edge.midpoint[1], edge.midpoint[2]);
        let mc = Vec3::new(
            ((self.ctrl.mass_props.bbox_min[0] + self.ctrl.mass_props.bbox_max[0]) * 0.5) as f32,
            ((self.ctrl.mass_props.bbox_min[1] + self.ctrl.mass_props.bbox_max[1]) * 0.5) as f32,
            ((self.ctrl.mass_props.bbox_min[2] + self.ctrl.mass_props.bbox_max[2]) * 0.5) as f32,
        );
        let dir = (mid - mc).normalize_or_zero();
        let axis = if dir.length_squared() > 0.25 {
            dir
        } else {
            Vec3::Y
        };
        Some((mid, axis))
    }

    fn anchor_for_geometry_fit(&self, fit: &hainbuch_core::failure::GeometryFit) -> Option<Vec3> {
        let eid = fit.entity_id.filter(|&id| id > 0)?;
        if matches!(
            fit.measure,
            hainbuch_core::failure::FitMeasure::Radius
                | hainbuch_core::failure::FitMeasure::ChamferDistance
        ) {
            self.ctrl
                .mesh
                .edges
                .iter()
                .find(|e| e.id == eid)
                .map(|e| Vec3::new(e.midpoint[0], e.midpoint[1], e.midpoint[2]))
        } else {
            self.ctrl
                .mesh
                .faces
                .iter()
                .find(|f| f.id == eid)
                .map(|f| Vec3::new(f.centroid[0], f.centroid[1], f.centroid[2]))
        }
    }

    fn execute_command_target(&mut self, ctx: &egui::Context, target: CommandTarget) {
        match target {
            CommandTarget::Ribbon(act) => self.handle_ribbon_action(ctx, act),
            CommandTarget::SwitchCenter(mode) => {
                // Commit/close any active 2D sketch transaction cleanly before switching workspaces via Ctrl+K
                if self.center_mode == CenterMode::Sketch2D
                    && mode != CenterMode::Sketch2D
                    && self.active_sketch_id.is_some()
                {
                    self.finish_active_sketch();
                }
                self.center_mode = mode;
                self.ribbon_tab = match mode {
                    CenterMode::Viewport3D => RibbonTab::Features,
                    CenterMode::Sketch2D => RibbonTab::Sketch,
                    CenterMode::Assembly => RibbonTab::Assembly,
                    CenterMode::Drawing => RibbonTab::Drawing,
                    CenterMode::Parameters
                    | CenterMode::Fem
                    | CenterMode::Metrology
                    | CenterMode::CalculixLab
                    | CenterMode::OpenFoamLab
                    | CenterMode::Optimize
                    | CenterMode::Cam => RibbonTab::Engineering,
                };
            }
            CommandTarget::SetTheme(mode) => {
                self.panels.theme_mode = mode;
                apply_hainbuch_theme_mode(ctx, mode);
                self.applied_theme_mode = mode;
                self.status_toast = format!("Designmodus: {}", mode.label_de());
            }
            CommandTarget::ToggleUnits => {
                self.panels.unit_system = match self.panels.unit_system {
                    crate::ui::UnitSystem::Mm => crate::ui::UnitSystem::Inch,
                    crate::ui::UnitSystem::Inch => crate::ui::UnitSystem::Mm,
                };
                crate::ui::i18n::set_active_unit_system(self.panels.unit_system);
                self.status_toast = format!("Einheitensystem: {:?}", self.panels.unit_system);
            }
            CommandTarget::ToggleLanguage => {
                self.panels.ui_lang = match self.panels.ui_lang {
                    crate::ui::UiLanguage::De => crate::ui::UiLanguage::En,
                    crate::ui::UiLanguage::En => crate::ui::UiLanguage::De,
                };
                crate::ui::i18n::set_active_language(self.panels.ui_lang);
            }
            CommandTarget::TogglePanel(t) => match t {
                PanelToggleTarget::FeatureManager => self.panels.toggle_feature_manager(),
                PanelToggleTarget::PropertyManager => self.panels.toggle_property_manager(),
                PanelToggleTarget::TaskPane => {
                    self.panels.show_task_pane = !self.panels.show_task_pane;
                }
                PanelToggleTarget::ShowAll => self.panels.show_all(),
                PanelToggleTarget::Toggle3dPmi => {
                    self.panels.show_3d_pmi = !self.panels.show_3d_pmi;
                }
                PanelToggleTarget::ToggleMouseGestures => {
                    self.panels.mouse_gestures_enabled = !self.panels.mouse_gestures_enabled;
                }
            },
        }
    }

    fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        // Global Ctrl+K / Cmd+K opens/toggles Command Palette from anywhere in the app
        let open_palette_pressed =
            ctx.input(|i| (i.modifiers.command || i.modifiers.ctrl) && i.key_pressed(egui::Key::K));
        if open_palette_pressed {
            self.command_palette.toggle();
            return;
        }
        if self.command_palette.open || ctx.wants_keyboard_input() {
            return;
        }
        let mut do_undo = false;
        let mut do_redo = false;
        let mut do_save = false;
        let mut do_delete = false;
        let mut do_esc = false;
        let mut do_rebuild_shortcut = false;
        let mut do_pivot = false;
        let mut do_toggle_plane_filter = false;
        let mut do_prev_view = false;

        ctx.input(|i| {
            if i.key_pressed(egui::Key::Space) && self.center_mode == CenterMode::Viewport3D {
                self.show_view_popup = !self.show_view_popup;
            }
            if i.modifiers.alt
                && i.key_pressed(egui::Key::ArrowLeft)
                && self.center_mode == CenterMode::Viewport3D
            {
                do_prev_view = true;
            }
            if i.key_pressed(egui::Key::X)
                && !i.modifiers.command
                && !i.modifiers.ctrl
                && !i.modifiers.alt
                && self.center_mode == CenterMode::Viewport3D
            {
                self.section.enabled = !self.section.enabled;
            }
            if i.key_pressed(egui::Key::F) && self.center_mode == CenterMode::Viewport3D {
                Self::frame_camera_for_doc(&mut self.camera, &self.ctrl);
            }
            if i.key_pressed(egui::Key::O) && self.center_mode == CenterMode::Viewport3D {
                self.camera.projection = self.camera.projection.toggle();
            }
            if i.key_pressed(egui::Key::P) && self.center_mode == CenterMode::Viewport3D {
                do_pivot = true;
            }
            if i.key_pressed(egui::Key::E) && self.center_mode == CenterMode::Viewport3D {
                do_toggle_plane_filter = true;
            }
            if self.center_mode == CenterMode::Viewport3D
                && !i.modifiers.command
                && !i.modifiers.ctrl
                && !i.modifiers.alt
            {
                if i.key_pressed(egui::Key::Num1) {
                    self.camera.transition_to_standard_view(StandardView::Front);
                }
                if i.key_pressed(egui::Key::Num2) {
                    self.camera.transition_to_standard_view(StandardView::Back);
                }
                if i.key_pressed(egui::Key::Num3) {
                    self.camera.transition_to_standard_view(StandardView::Top);
                }
                if i.key_pressed(egui::Key::Num4) {
                    self.camera
                        .transition_to_standard_view(StandardView::Bottom);
                }
                if i.key_pressed(egui::Key::Num5) {
                    self.camera.transition_to_standard_view(StandardView::Right);
                }
                if i.key_pressed(egui::Key::Num6) {
                    self.camera.transition_to_standard_view(StandardView::Left);
                }
                if i.key_pressed(egui::Key::Num7) {
                    self.camera
                        .transition_to_standard_view(StandardView::Isometric);
                }
            }
            if i.key_pressed(egui::Key::Escape) {
                do_esc = true;
            }
            if i.modifiers.command && i.key_pressed(egui::Key::B) {
                do_rebuild_shortcut = true;
            }
            if i.modifiers.command && i.key_pressed(egui::Key::Z) {
                if i.modifiers.shift {
                    do_redo = true;
                } else {
                    do_undo = true;
                }
            }
            if i.modifiers.command && i.key_pressed(egui::Key::Y) {
                do_redo = true;
            }
            if i.modifiers.command && i.key_pressed(egui::Key::S) {
                do_save = true;
            }
            if (i.key_pressed(egui::Key::Delete) || i.key_pressed(egui::Key::Backspace))
                && self.center_mode == CenterMode::Viewport3D
            {
                do_delete = true;
            }
        });

        if do_prev_view && self.camera.pop_previous_view() {
            self.status_toast = "Vorherige Ansicht wiederhergestellt (Alt+Links)".into();
        }
        if do_toggle_plane_filter {
            self.selection.filter = if self.selection.filter == SelectionFilter::PlanesOnly {
                self.status_toast = "Auswahlfilter: Alle (Flaechen/Kanten/Ebenen)".into();
                SelectionFilter::All
            } else {
                self.show_planes = true;
                self.status_toast =
                    "Auswahlfilter: Nur Ebenen aktiv (Innenflaeche klickbar, Tab wechselt bei Ueberlagerung)"
                        .into();
                SelectionFilter::PlanesOnly
            };
        }
        if do_pivot {
            let mesh_arc = self.ctrl.mesh.clone();
            self.focus_pivot_on_selection(&mesh_arc);
        }
        if do_esc {
            if self.editing_sketch_plane_for.is_some() {
                self.editing_sketch_plane_for = None;
                self.banner_hover_plane = None;
                self.status_toast = "Skizzenebene aendern abgebrochen".into();
            } else if self.awaiting_sketch_plane {
                self.awaiting_sketch_plane = false;
                self.pending_sketch_tool = None;
                self.banner_hover_plane = None;
                self.status_toast = "Skizzen-Ebenenauswahl abgebrochen".into();
            } else if self.pending_cmd.is_some() {
                self.cancel_pending_cmd(ctx);
                self.status_toast = "Befehl abgebrochen".into();
            } else {
                self.tool = ViewportTool::Select;
                self.show_view_popup = false;
                self.selection.clear();
                self.selected_plane = None;
            }
        }
        if do_rebuild_shortcut {
            self.cancel_pending_cmd(ctx);
            self.ctrl.rebuild();
            self.sync_fem_and_evidence_freshness();
        }
        if do_undo {
            if self.center_mode == CenterMode::Sketch2D && self.active_sketch_id.is_some() {
                self.undo_active_sketch();
            } else if self.center_mode == CenterMode::Assembly {
                if self.workspaces.assembly.undo() {
                    self.bump_motion_job_generation_and_cancel_if_active(
                        "Hintergrund-Bewegungsstudie durch Rueckgaengig abgebrochen.",
                    );
                    let _ = self.workspaces.assembly.sync_motion_freshness();
                    self.status_toast = "Baugruppe: Rueckgaengig (Ctrl+Z)".into();
                }
            } else {
                self.cancel_pending_cmd(ctx);
                if self.ctrl.undo_step() {
                    self.featureworks_report = None;
                    self.sync_pmi_from_part_to_drawing();
                    self.workspaces.parameters.sync_from_doc(&self.ctrl.doc);
                    self.workspaces.optimize.force_resync();
                    self.sync_fem_and_evidence_freshness();
                    self.status_toast = "Rueckgaengig (Ctrl+Z)".into();
                }
            }
        }
        if do_redo {
            if self.center_mode == CenterMode::Sketch2D && self.active_sketch_id.is_some() {
                self.redo_active_sketch();
            } else if self.center_mode == CenterMode::Assembly {
                if self.workspaces.assembly.redo() {
                    self.bump_motion_job_generation_and_cancel_if_active(
                        "Hintergrund-Bewegungsstudie durch Wiederherstellen abgebrochen.",
                    );
                    let _ = self.workspaces.assembly.sync_motion_freshness();
                    self.status_toast = "Baugruppe: Wiederhergestellt (Ctrl+Y)".into();
                }
            } else {
                self.cancel_pending_cmd(ctx);
                if self.ctrl.redo_step() {
                    self.featureworks_report = None;
                    self.sync_pmi_from_part_to_drawing();
                    self.workspaces.parameters.sync_from_doc(&self.ctrl.doc);
                    self.workspaces.optimize.force_resync();
                    self.sync_fem_and_evidence_freshness();
                    self.status_toast = "Wiederhergestellt (Ctrl+Y)".into();
                }
            }
        }
        if do_save {
            self.handle_ribbon_action(ctx, RibbonAction::SaveHcad);
        }
        if do_delete {
            self.delete_selected_tree_features();
        }
    }
    fn apply_live_sync_envelope(&mut self, env: hainbuch_core::live_sync::LiveSyncEnvelope) {
        self.clear_analysis_overlays_keep_temp_dir();
        self.selection.clear();
        self.selected_plane = None;

        if let Some(asm_doc) = env.assembly {
            self.dimxpert.sync_from_part_doc(&self.ctrl.doc);
            let asm_name = asm_doc.name.clone();
            let comp_count = asm_doc.components.len();
            self.workspaces.assembly.load_assembly(asm_doc);
            self.bump_motion_job_generation_and_cancel_if_active(
                "Bewegungsstudie bei Live-Sync-Baugruppenwechsel zurueckgesetzt.",
            );
            let _ = self.workspaces.assembly.sync_motion_freshness();
            self.last_published_asm_rev = self.workspaces.assembly.revision;
            self.cleanup_project_temp_dir();
            self.center_mode = CenterMode::Assembly;
            self.ribbon_tab = RibbonTab::Assembly;
            self.status_toast = format!(
                "MCP Live-Sync Baugruppe: {asm_name} ({comp_count} Komp.) [{}]",
                env.event
            );
        } else {
            let had_solid = self.ctrl.solid.is_some();
            if matches!(
                self.center_mode,
                CenterMode::Sketch2D | CenterMode::Assembly
            ) {
                self.center_mode = CenterMode::Viewport3D;
                self.ribbon_tab = RibbonTab::Features;
            }
            let cur_file = self.ctrl.current_file.clone();
            let cur_proj = self.ctrl.current_project_file.clone();
            let had_unsaved = self.ctrl.dirty || self.ctrl.has_modified_transaction();
            self.ctrl
                .replace_document_live_sync(env.doc, cur_file, cur_proj);
            self.sync_pmi_from_part_to_drawing();
            self.cleanup_project_temp_dir();
            self.bvh = MeshBvh::build(&self.ctrl.mesh, self.ctrl.mesh_revision);
            self.last_published_mesh_rev = self.ctrl.mesh_revision;
            if env.fit_camera || (!had_solid && self.ctrl.solid.is_some()) {
                self.camera
                    .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
            }
            self.status_toast = if had_unsaved {
                format!(
                    "MCP Live-Sync: {} [{}] (Vorherige lokale Aenderungen per Strg+Z wiederherstellbar)",
                    self.ctrl.doc.name, env.event
                )
            } else {
                format!(
                    "MCP Live-Sync: {} [{}] ({} Features)",
                    self.ctrl.doc.name,
                    env.event,
                    self.ctrl.doc.features.len()
                )
            };
        }
    }
    fn show_status_bar(&mut self, ctx: &egui::Context) {
        let selected_plane_label = self.selected_plane.map(|pt| self.plane_display_name(pt));
        let worker_threads = self.worker.active_thread_count();
        let worker_status_owned: Option<String> = match self.worker.active_label() {
            Some(lbl) => Some(format!("{lbl} ({worker_threads}T)")),
            None if worker_threads > 0 => Some(format!("Abbruch ({worker_threads}T)...")),
            None => None,
        };
        draw_status_bar(
            ctx,
            &self.ctrl,
            &mut self.panels,
            self.pending_cmd.as_ref(),
            self.awaiting_sketch_plane || self.editing_sketch_plane_for.is_some(),
            worker_status_owned.as_deref(),
            self.tool,
            &self.selection,
            self.selected_plane,
            selected_plane_label.as_deref(),
            self.cursor_world_pos,
            &self.bvh,
            &self.status_toast,
            &self.gpu_backend_name,
            self.live_sync.sync_count,
        );
    }

    fn show_project_open_notice_banner(&mut self, ctx: &egui::Context) {
        if let Some(notice) = self.project_open_notice.clone() {
            let mut dismiss = false;
            let (accent, bg) = match notice.kind {
                ProjectOpenNoticeKind::RecoveredFromBackup => {
                    (CAD_AMBER, Color32::from_rgb(255, 248, 225))
                }
                ProjectOpenNoticeKind::IntegrityOrOpenError => {
                    (HAINBUCH_RED, Color32::from_rgb(254, 236, 236))
                }
            };
            let banner_frame = egui::Frame::NONE
                .fill(bg)
                .stroke(Stroke::new(1.5_f32, accent))
                .inner_margin(egui::Margin::symmetric(10, 6));
            egui::TopBottomPanel::top("hcproj_recovery_notice_banner_v1")
                .frame(banner_frame)
                .show(ctx, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            egui::RichText::new(format!("[{}] {}", notice.title, notice.detail))
                                .strong()
                                .color(accent),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("Schliessen").clicked() {
                                dismiss = true;
                            }
                        });
                    });
                });
            if dismiss {
                self.project_open_notice = None;
            }
        }
    }

    fn show_invalid_sketch_banner(&mut self, ctx: &egui::Context) {
        if self.center_mode == CenterMode::Sketch2D {
            return;
        }
        let Some(reason) = self.active_invalid_sketch_gate_reason() else {
            return;
        };
        let accent = HAINBUCH_RED;
        let bg = Color32::from_rgb(254, 236, 236);
        let banner_frame = egui::Frame::NONE
            .fill(bg)
            .stroke(Stroke::new(1.5_f32, accent))
            .inner_margin(egui::Margin::symmetric(10, 6));
        egui::TopBottomPanel::top("invalid_sketch_downstream_gate_banner_v1")
            .frame(banner_frame)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(
                        egui::RichText::new(format!(
                            "[Skizzen-Fehler — FEM / 2D-Zeichnung / Export blockiert] {reason}"
                        ))
                        .strong()
                        .color(accent),
                    );
                });
            });
    }
}

impl eframe::App for HainbuchCadApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Synchronize active unit system (MMGS / IPS Inch) & language (DE / EN) for all panels & DragValues
        crate::ui::i18n::set_active_unit_system(self.panels.unit_system);
        crate::ui::i18n::set_active_language(self.panels.ui_lang);

        if self.triad_dragging_refpoint && !ctx.input(|i| i.pointer.any_down()) {
            self.triad_dragging_refpoint = false;
            self.ctrl.commit_transaction();
        }

        // Intercept window close when there are unsaved changes (crash-safe confirmation)
        if ctx.input(|i| i.viewport().close_requested()) {
            if (self.ctrl.dirty || self.ctrl.has_modified_transaction())
                && !self.allow_close_without_save
            {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                self.show_unsaved_close_confirm = true;
            } else {
                autosave::clear_autosave();
            }
        }

        // Handle files dragged & dropped onto the window (and macOS Finder open events forwarded as dropped files)
        let dropped_files = ctx.input(|i| i.raw.dropped_files.clone());
        if !dropped_files.is_empty() {
            self.handle_dropped_files(&dropped_files);
        }

        // Poll live MCP-to-GUI synchronization bridge
        if let Some(env) = self.live_sync.poll_latest() {
            self.apply_live_sync_envelope(env);
            ctx.request_repaint();
        }

        // Advance smooth ease-in-out camera transitions
        let dt_s = ctx.input(|i| i.unstable_dt);
        if self.camera.tick(dt_s) {
            ctx.request_repaint();
        }
        self.ctrl.tick_autosave_session(
            Some(&self.workspaces.assembly.assembly),
            Some(&self.workspaces.drawing.drawing_cfg),
        );

        // Poll non-blocking background engineering worker (FEM / Drawing / Evidence / Workholding)
        let _ = self.poll_background_worker_once();
        if self.worker.is_busy() {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
        }

        // Clear stale RefPlane selection if the plane was deleted, suppressed, or rolled back
        if let Some(PlaneTarget::Feature(fid)) = self.selected_plane {
            let still_active = self
                .ctrl
                .resolved_planes
                .iter()
                .any(|p| p.feature_id == Some(fid));
            if !still_active {
                self.selected_plane = None;
            }
        }

        if self.panels.theme_mode != self.applied_theme_mode {
            apply_hainbuch_theme_mode(ctx, self.panels.theme_mode);
            self.applied_theme_mode = self.panels.theme_mode;
        }

        self.handle_shortcuts(ctx);

        // Global Ctrl+K Command Palette modal
        if self.command_palette.open {
            let rctx = RibbonContext::from_document_state(
                &self.ctrl,
                self.center_mode,
                self.active_sketch_id,
                self.selected_plane,
                &self.selection,
                self.pending_cmd.is_some(),
            );
            if let Some(cmd_target) =
                draw_command_palette(ctx, &mut self.command_palette, &rctx, self.panels.ui_lang)
            {
                self.execute_command_target(ctx, cmd_target);
            }
        }

        // 1. Top Hainbuch CAD Menu Bar + CommandManager Ribbon
        let was_in_sketch2d = self.center_mode == CenterMode::Sketch2D;
        let rib_act = draw_command_ribbon(
            ctx,
            &mut self.ctrl,
            &mut self.ribbon_tab,
            &mut self.center_mode,
            &mut self.panels,
            &self.camera,
            &mut self.display_mode,
            &mut self.show_mesh_wireframe,
            &mut self.show_planes,
            &mut self.show_plane_labels,
            &mut self.show_grid,
            self.active_sketch_id,
            self.workspaces.sketch.tool,
            self.pending_sketch_tool,
            self.tree_state.selected_feature,
            self.awaiting_sketch_plane,
            self.selected_plane,
            self.tool,
            &mut self.selection,
            &mut self.section,
            self.workspaces.sketch.can_undo(),
            self.workspaces.sketch.can_redo(),
        );
        self.handle_ribbon_action(ctx, rib_act);
        if was_in_sketch2d
            && self.center_mode != CenterMode::Sketch2D
            && self.active_sketch_id.is_some()
        {
            let target_mode = self.center_mode;
            let target_tab = self.ribbon_tab;
            self.finish_active_sketch();
            self.center_mode = target_mode;
            self.ribbon_tab = target_tab;
        }
        if self.center_mode != CenterMode::Viewport3D {
            self.awaiting_sketch_plane = false;
            self.editing_sketch_plane_for = None;
            self.banner_hover_plane = None;
            self.cursor_world_pos = None;
        }

        // 2. Bottom Hainbuch CAD Status Bar
        self.show_status_bar(ctx);

        // 2b. Visible file/project crash-recovery / integrity-rejection banner (never silently hidden)
        self.show_project_open_notice_banner(ctx);
        // 2c. Visible invalid-sketch downstream gate banner (blocks FEM / 2D Drawing / Export)
        self.show_invalid_sketch_banner(ctx);

        // Auto-switch unified left Manager tab when pending_cmd transitions None <-> Some
        let pending_now = self.pending_cmd.is_some();
        if self.panels.unified_left_tabs {
            if pending_now && !self.last_pending_active {
                self.panels.select_left_tab(LeftManagerTab::PropertyManager);
            } else if !pending_now && self.last_pending_active {
                self.panels.active_left_tab = LeftManagerTab::FeatureManager;
            }
        }
        self.last_pending_active = pending_now;

        // 3 & 4. Left Manager & Right Panels (Unified Hainbuch CAD 4-Tab Mode vs Classic Split Mode)
        if self.panels.unified_left_tabs {
            let mgr_out = draw_left_manager_panel(
                ctx,
                &mut self.ctrl,
                &mut self.panels,
                &mut self.tree_state,
                &mut self.pending_cmd,
                &self.selection,
                &mut self.section,
                &mut self.config_state,
                &mut self.dimxpert,
            );
            self.handle_tree_action(mgr_out.tree_action);
            self.handle_property_action(ctx, mgr_out.prop_action);
            match mgr_out.config_action {
                ConfigManagerAction::None => {}
                ConfigManagerAction::Activated(name) => {
                    self.featureworks_report = None;
                    self.status_toast = format!("Konfiguration '{name}' aktiviert");
                }
                ConfigManagerAction::Created(name) => {
                    self.status_toast = format!("Konfiguration '{name}' erstellt");
                }
                ConfigManagerAction::Duplicated(name) => {
                    self.status_toast = format!("Konfiguration '{name}' dupliziert");
                }
                ConfigManagerAction::Deleted(name) => {
                    self.status_toast = format!("Konfiguration '{name}' geloescht");
                }
                ConfigManagerAction::ExportCsv => {
                    self.handle_ribbon_action(ctx, RibbonAction::ExportConfigCsv);
                }
                ConfigManagerAction::ImportCsv => {
                    self.handle_ribbon_action(ctx, RibbonAction::ImportConfigCsv);
                }
            }
            match mgr_out.dimxpert_action {
                DimXpertAction::None => {}
                DimXpertAction::FocusFace(fid) => {
                    self.center_mode = CenterMode::Viewport3D;
                    self.selection.clear();
                    self.selected_plane = None;
                    self.selection.selected_faces.push(fid);
                    self.status_toast =
                        format!("Toleranz-Manager: Flaeche #{fid} im 3D-Viewport markiert");
                }
                DimXpertAction::Toast(msg) => self.status_toast = msg,
            }
            if self.dimxpert.take_pmi_changed() {
                self.sync_pmi_from_part_to_drawing();
            }
            self.last_pending_active = self.pending_cmd.is_some();
        } else {
            // Classic split left FeatureManager + right PropertyManager
            let tree_act = draw_feature_manager(
                ctx,
                &mut self.ctrl,
                &mut self.tree_state,
                &mut self.panels.show_feature_manager,
                self.selection.body_selected,
                &self.selection.selected_faces,
            );
            self.handle_tree_action(tree_act);
        }

        // Re-validate selected RefPlane after tree actions (e.g. delete / suppress / rollback this frame)
        if let Some(PlaneTarget::Feature(fid)) = self.selected_plane {
            if !self
                .ctrl
                .resolved_planes
                .iter()
                .any(|p| p.feature_id == Some(fid))
            {
                self.selected_plane = None;
            }
        }

        // Right-Edge Hainbuch CAD Collapsible Task Pane (permanent 28px rail + docked drawer)
        self.task_pane.has_saved_file = self.ctrl.current_file.is_some();
        match draw_task_pane(ctx, &mut self.panels, &mut self.task_pane) {
            TaskPaneAction::None => {}
            TaskPaneAction::InsertLibraryItem(item_id) => {
                self.insert_library_item_by_id(&item_id);
            }
            TaskPaneAction::CreateToolboxPart(spec) => {
                match hainbuch_core::generate_toolbox_part_document(&spec) {
                    Ok(part_doc) => {
                        let label = spec.display_name();
                        self.clear_analysis_overlays_keep_temp_dir();
                        self.center_mode = CenterMode::Viewport3D;
                        self.ribbon_tab = RibbonTab::Features;
                        self.selection.clear();
                        self.selected_plane = None;
                        self.appearance_override_rgb = None;
                        self.appearance_override_pbr = None;
                        self.ctrl.replace_document(part_doc, None, None, true);
                        self.reset_workspaces_for_standalone_part();
                        self.cleanup_project_temp_dir();
                        self.camera
                            .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
                        self.status_toast =
                            format!("Normteil '{label}' als aktives 3D-Bauteil erzeugt");
                    }
                    Err(e) => {
                        self.status_toast = format!("Normteil-Erzeugung fehlgeschlagen: {e}");
                    }
                }
            }
            TaskPaneAction::InsertToolboxIntoAssembly(spec) => {
                let label = spec.display_name();
                match self.workspaces.assembly.insert_toolbox_component(&spec) {
                    Ok(cid) => {
                        let _ = self.sync_motion_study_freshness();
                        self.center_mode = CenterMode::Assembly;
                        self.ribbon_tab = RibbonTab::Assembly;
                        self.status_toast = format!(
                            "Normteil '{label}' als Komponente #{cid} in Baugruppe eingefuegt"
                        );
                    }
                    Err(e) => {
                        self.status_toast =
                            format!("Normteil-Einfuegen in Baugruppe fehlgeschlagen: {e}");
                    }
                }
            }
            TaskPaneAction::OpenPartFile(path) => {
                self.open_part_or_project_path(&path);
            }
            TaskPaneAction::ImportStepFile(path) => {
                self.import_step_path(path);
            }
            TaskPaneAction::ApplyAppearance(preset) => {
                self.appearance_override_rgb = Some(preset.rgb);
                self.appearance_override_pbr = Some((
                    preset.metallic.clamp(0.0, 1.0),
                    preset.roughness.clamp(0.04, 1.0),
                ));
                if let Some(mat) = preset.material_hint {
                    if self.ctrl.doc.material != mat {
                        self.ctrl
                            .push_undo_labeled(format!("Erscheinungsbild: {}", preset.name));
                        self.ctrl.doc.material = mat;
                        self.ctrl.mass_grams = (self.ctrl.mass_props.volume_mm3 / 1000.0)
                            * self.ctrl.doc.material.density_g_cm3();
                        self.ctrl.refresh_provenance_hashes_after_visual_edit();
                        self.ctrl.dirty = true;
                        self.workspaces.optimize.force_resync();
                        self.sync_fem_and_evidence_freshness();
                    }
                    self.status_toast = format!(
                        "Erscheinungsbild '{}' zugewiesen (Werkstoff: {})",
                        preset.name,
                        mat.name()
                    );
                } else {
                    self.status_toast = format!("Erscheinungsbild '{}' zugewiesen", preset.name);
                }
            }
            TaskPaneAction::PdmInitRepo => {
                if let Some(ref cur_file) = self.ctrl.current_file {
                    let dir = cur_file
                        .parent()
                        .map(|p| p.to_path_buf())
                        .unwrap_or_else(|| self.task_pane.current_dir.clone());
                    match init_pdm_repo(&dir) {
                        Ok(msg) => {
                            self.status_toast = msg;
                            self.task_pane.pdm_status = inspect_pdm_for_optional_file(
                                self.ctrl.current_file.as_deref(),
                                25,
                            );
                        }
                        Err(e) => {
                            self.task_pane.pdm_status.last_error = Some(e.clone());
                            self.status_toast = format!("Git-PDM Fehler: {e}");
                        }
                    }
                } else {
                    self.task_pane.pdm_status = inspect_pdm_for_optional_file(None, 25);
                    self.status_toast = "Bitte Bauteil zuerst speichern".into();
                }
            }
            TaskPaneAction::PdmRefresh => {
                self.task_pane.pdm_status =
                    inspect_pdm_for_optional_file(self.ctrl.current_file.as_deref(), 25);
                if self.ctrl.current_file.is_none() {
                    self.status_toast = "Bitte Bauteil zuerst speichern".into();
                }
            }
            TaskPaneAction::PdmSaveRevision { message, tag } => {
                if let Some(path) = self.ctrl.current_file.clone() {
                    let envelope = self.active_evidence_envelope();
                    if let Err(e) = self
                        .ctrl
                        .doc
                        .save_to_file_with_evidence(&path, envelope.as_ref())
                    {
                        self.status_toast = format!("Speichern fehlgeschlagen: {e}");
                    } else {
                        self.ctrl.commit_transaction();
                        self.ctrl.dirty = false;
                        let tag_opt = if tag.trim().is_empty() {
                            None
                        } else {
                            Some(tag.as_str())
                        };
                        match commit_pdm_revision(&path, &message, tag_opt) {
                            Ok(msg) => {
                                self.status_toast = msg;
                                self.task_pane.pdm_tag_name.clear();
                                self.task_pane.pdm_status = inspect_pdm_for_file(&path, 25);
                            }
                            Err(e) => {
                                self.task_pane.pdm_status.last_error = Some(e.clone());
                                self.status_toast = format!("Git-PDM Commit-Fehler: {e}");
                            }
                        }
                    }
                } else {
                    self.status_toast =
                        "Bitte Bauteil zuerst als .hcad speichern (Datei -> Speichern unter)"
                            .into();
                }
            }
            TaskPaneAction::PdmDiffAgainstCommit { commit_hash, label } => {
                if let (Some(ref path), Some(ref cur_solid)) =
                    (&self.ctrl.current_file, &self.ctrl.solid)
                {
                    match extract_pdm_revision_to_temp(path, &commit_hash) {
                        Ok(tmp_path) => {
                            self.visual_diff_rev_counter =
                                self.visual_diff_rev_counter.wrapping_add(1);
                            let baseline_label = format!("Git {label}");
                            match self.worker.submit_visual_3d_diff(
                                self.ctrl.doc.clone(),
                                self.ctrl.mesh_revision,
                                cur_solid,
                                tmp_path.clone(),
                                baseline_label.clone(),
                                self.visual_diff_rev_counter,
                                Some(tmp_path),
                            ) {
                                Ok(()) => {
                                    self.center_mode = CenterMode::Viewport3D;
                                    self.status_toast = format!(
                                        "3D-Revisionsvergleich vs. {baseline_label} wird im Hintergrund berechnet..."
                                    );
                                }
                                Err(e) => {
                                    self.status_toast = format!("3D-Diff Fehler: {e}");
                                }
                            }
                        }
                        Err(e) => {
                            self.status_toast = format!("Git-PDM Extraktions-Fehler: {e}");
                        }
                    }
                } else {
                    self.status_toast =
                        "3D-Diff erfordert eine gespeicherte .hcad Datei mit aktivem 3D-Koerper"
                            .into();
                }
            }
        }

        // Classic Right PropertyManager only when split mode is active
        if !self.panels.unified_left_tabs
            && matches!(
                self.center_mode,
                CenterMode::Viewport3D | CenterMode::Sketch2D
            )
        {
            let prop_act = draw_property_manager_panel(
                ctx,
                &mut self.ctrl,
                &mut self.pending_cmd,
                self.tree_state.selected_feature,
                &self.selection,
                &mut self.section,
                &mut self.panels.show_property_manager,
            );
            self.handle_property_action(ctx, prop_act);
        }

        // 5. Center Workspace / 3D Viewport
        match self.center_mode {
            CenterMode::Viewport3D => self.draw_viewport(ctx),
            CenterMode::Sketch2D => {
                let mut changed = false;
                egui::CentralPanel::default().show(ctx, |ui| {
                    changed = crate::workspaces::sketch_2d::ui_sketch_canvas(
                        &mut self.workspaces.sketch,
                        ui,
                        &mut self.ctrl.doc,
                        self.active_sketch_id,
                        self.ctrl.solid.as_ref(),
                        &self.ctrl.resolved_planes,
                        &self.ctrl.mesh,
                        &self.selection.selected_faces,
                        &self.selection.selected_edges,
                    );
                });
                if changed {
                    if self.ctrl.in_transaction() {
                        self.ctrl.mark_tx_modified_and_rebuild();
                    } else {
                        self.ctrl.dirty = true;
                        self.ctrl.rebuild();
                    }
                    self.sync_fem_and_evidence_freshness();
                }
            }
            CenterMode::Parameters => {
                self.show_parameters_panel(ctx);
            }
            CenterMode::Assembly => {
                self.show_assembly_panel(ctx);
            }
            CenterMode::Drawing => {
                self.show_drawing_panel(ctx);
            }
            CenterMode::Fem => {
                self.show_fem_panel(ctx);
            }
            CenterMode::Metrology => {
                let datum_a_hint = self
                    .dimxpert
                    .datums
                    .iter()
                    .find(|d| d.label.eq_ignore_ascii_case("A"))
                    .and_then(|d| d.face_id);
                let mut met_act = MetrologyAction::None;
                egui::CentralPanel::default().show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        met_act = crate::workspaces::metrology::ui_metrology_lab(
                            &mut self.workspaces.metrology,
                            ui,
                            &self.ctrl,
                            datum_a_hint,
                            self.show_mesh_wireframe,
                            &mut self.status_toast,
                        );
                    });
                });
                match met_act {
                    MetrologyAction::None => {}
                    MetrologyAction::BackTo3D => {
                        self.center_mode = CenterMode::Viewport3D;
                        self.ribbon_tab = RibbonTab::Features;
                    }
                    MetrologyAction::SwitchMode(m) => {
                        self.center_mode = m;
                        self.ribbon_tab = RibbonTab::Engineering;
                    }
                    MetrologyAction::OpenOptimizeForBalance { axis, rpm, grade } => {
                        self.workspaces.optimize.balance_cfg.axis = axis;
                        self.workspaces.optimize.balance_cfg.rpm = rpm;
                        self.workspaces.optimize.balance_cfg.target_grade = grade;
                        self.center_mode = CenterMode::Optimize;
                        self.ribbon_tab = RibbonTab::Engineering;
                        self.status_toast = format!(
                            "Bauteil-Optimierer bereit fuer Auto-Auswuchten ({}, {:.0} 1/min, Achse {})",
                            grade.label(),
                            rpm,
                            axis.label()
                        );
                    }
                    MetrologyAction::HighlightFace(fid) => {
                        self.center_mode = CenterMode::Viewport3D;
                        self.ribbon_tab = RibbonTab::Features;
                        self.selection.clear();
                        self.selected_plane = None;
                        self.selection.selected_faces.push(fid);
                        self.status_toast =
                            format!("Messlabor: Flaeche #{fid} im 3D-Viewport markiert");
                    }
                    MetrologyAction::SetMeshQuality(preset) => {
                        self.handle_ribbon_action(ctx, RibbonAction::SetMeshQuality(preset));
                    }
                    MetrologyAction::ToggleMeshWireframe => {
                        self.handle_ribbon_action(ctx, RibbonAction::ToggleMeshWireframe);
                    }
                }
            }
            CenterMode::CalculixLab => {
                let asm_ctx =
                    (!self.workspaces.assembly.assembly.components.is_empty()).then_some((
                        &self.workspaces.assembly.assembly,
                        self.workspaces.assembly.assembly_out(),
                    ));
                let mut ccx_act = CalculixLabAction::None;
                egui::CentralPanel::default().show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        ccx_act = crate::workspaces::calculix_lab::ui_calculix_lab(
                            &mut self.workspaces.calculix_lab,
                            ui,
                            &self.ctrl.doc,
                            self.ctrl.solid.is_some(),
                            asm_ctx,
                            &mut self.status_toast,
                        );
                    });
                });
                match ccx_act {
                    CalculixLabAction::None => {}
                    CalculixLabAction::BackTo3D => {
                        self.center_mode = CenterMode::Viewport3D;
                        self.ribbon_tab = RibbonTab::Features;
                    }
                    CalculixLabAction::SwitchMode(m) => {
                        self.center_mode = m;
                        self.ribbon_tab = RibbonTab::Engineering;
                    }
                    CalculixLabAction::ApplyTolerancesInOptimizer => {
                        self.center_mode = CenterMode::Optimize;
                        self.ribbon_tab = RibbonTab::Engineering;
                        self.status_toast =
                            "Toleranz-Empfehlungen bereit im Bauteil-Optimierer (Karte 2)".into();
                    }
                }
            }
            CenterMode::OpenFoamLab => {
                let linked_gap = self.workspaces.calculix_lab.latest_joint_gap_um();
                let mut of_act = OpenFoamLabAction::None;
                egui::CentralPanel::default().show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        of_act = crate::workspaces::openfoam_lab::ui_openfoam_lab(
                            &mut self.workspaces.openfoam_lab,
                            ui,
                            &self.ctrl.doc,
                            self.ctrl.solid.is_some(),
                            linked_gap,
                            &mut self.status_toast,
                        );
                    });
                });
                match of_act {
                    OpenFoamLabAction::None => {}
                    OpenFoamLabAction::BackTo3D => {
                        self.center_mode = CenterMode::Viewport3D;
                        self.ribbon_tab = RibbonTab::Features;
                    }
                    OpenFoamLabAction::SwitchMode(m) => {
                        self.center_mode = m;
                        self.ribbon_tab = RibbonTab::Engineering;
                    }
                    OpenFoamLabAction::OpenOptimizeForKss {
                        count,
                        dia_mm,
                        depth_mm,
                        outer_dia_mm,
                    } => {
                        // Sync current document BEFORE applying handoff values so next-frame sync
                        // does not overwrite kss_bcd_mm / kss_depth_mm with default bbox heuristics.
                        self.workspaces.optimize.sync_from_controller(&self.ctrl);
                        self.workspaces.optimize.kss_count = count;
                        self.workspaces.optimize.kss_dia_mm = dia_mm;
                        self.workspaces.optimize.kss_depth_mm = depth_mm;
                        if outer_dia_mm.is_finite() && outer_dia_mm > 20.0 {
                            let max_bcd = (outer_dia_mm - 12.0).max(12.0);
                            self.workspaces.optimize.kss_bcd_mm =
                                (outer_dia_mm * 0.68).clamp(12.0, max_bcd).round();
                        }
                        self.center_mode = CenterMode::Optimize;
                        self.ribbon_tab = RibbonTab::Engineering;
                        self.status_toast = format!(
                            "Bauteil-Optimierer bereit fuer {count}x D{dia_mm:.1} mm KSS-Spuelkanaele"
                        );
                    }
                }
            }
            CenterMode::Optimize => {
                self.show_optimize_panel(ctx);
            }
            CenterMode::Cam => {
                let mut open_3d_cam = false;
                egui::CentralPanel::default().show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        open_3d_cam = crate::workspaces::cam::ui_cam(
                            &mut self.workspaces.cam,
                            ui,
                            &self.ctrl.doc,
                            &self.ctrl.mesh,
                            &self.ctrl.mass_props,
                            &mut self.status_toast,
                        );
                    });
                });
                if open_3d_cam {
                    self.center_mode = CenterMode::Viewport3D;
                    self.ribbon_tab = RibbonTab::Features;
                    self.status_toast = "3D CAM-Werkzeugwege im Viewport aktiviert".into();
                }
            }
        }

        // 6. Floating CAD Dialogs, Help Modals, Startup Crash Recovery & Unsaved-Changes Close Confirmation
        let dlg_act = draw_dialogs(
            ctx,
            &mut self.ctrl,
            &mut self.camera,
            &mut self.new_view_name,
            self.tool,
            &mut self.measure_picks,
            &mut self.show_mass_modal,
            &mut self.mass_dialog_state,
            &mut self.show_profiler_modal,
            &mut self.show_featureworks_modal,
            &mut self.featureworks_report,
            &mut self.show_library_modal,
            &mut self.show_view_popup,
            &mut self.show_shortcuts_modal,
            &mut self.show_about_modal,
            &mut self.show_recovery_prompt,
            &mut self.show_unsaved_close_confirm,
        );
        match dlg_act {
            DialogAction::None => {}
            DialogAction::RecoverAutosave => {
                self.handle_ribbon_action(ctx, RibbonAction::RestoreAutosave);
            }
            DialogAction::DiscardAutosave => {
                autosave::clear_all_recovery_autosaves();
                self.status_toast = "Fruehere Autosave-Sicherungen verworfen".into();
            }
            DialogAction::SaveAndClose => {
                self.handle_ribbon_action(ctx, RibbonAction::SaveHcad);
                if !self.ctrl.dirty {
                    self.allow_close_without_save = true;
                    autosave::clear_autosave();
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
            }
            DialogAction::DiscardAndClose => {
                self.allow_close_without_save = true;
                autosave::clear_autosave();
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
            DialogAction::HighlightFace(fid) => {
                self.center_mode = CenterMode::Viewport3D;
                self.selection.clear();
                self.selected_plane = None;
                self.selection.selected_faces.push(fid);
                self.status_toast =
                    format!("Feature-Erkennung: Flaeche #{fid} im 3D-Viewport markiert");
            }
            DialogAction::InsertLibraryItem(item_id) => {
                self.insert_library_item_by_id(&item_id);
            }
            DialogAction::RunDeepHeal => {
                if self.ctrl.solid.is_none() {
                    self.status_toast =
                        "Geometrie heilen benoetigt einen 3D-Volumenkoerper.".into();
                } else {
                    self.ctrl.push_undo_labeled("Geometrie heilen (Deep Heal)");
                    let fid = self.ctrl.doc.add_deep_heal("Geometrie heilen");
                    self.tree_state.selected_feature = Some(fid);
                    self.ctrl.rebuild();
                    self.featureworks_report = self.ctrl.solid.as_ref().map(|s| {
                        hainbuch_core::featureworks::recognize_brep_features(
                            s,
                            &self.ctrl.mesh,
                            &self.ctrl.detected_threads,
                        )
                    });
                    if let Some(ref hr) = self.ctrl.last_heal_report {
                        self.status_toast = format!(
                            "Geometrie geheilt: {} -> {} Flaechen, {} -> {} Kanten",
                            hr.before_faces, hr.after_faces, hr.before_edges, hr.after_edges
                        );
                    } else {
                        self.status_toast =
                            format!("Geometrie geheilt (#{fid}, {:.1} ms)", self.ctrl.rebuild_ms);
                    }
                }
            }
        }

        // Guarantee FEM freshness & Evidence Graph sync after ANY document/material/feature edit
        // from any panel, dialog, gizmo, sketch, or repair path on this frame.
        let effective_geom_stale =
            self.ctrl.geometry_stale || self.active_invalid_sketch_gate_reason().is_some();
        let current_watermark = (
            self.ctrl.mesh_revision,
            self.ctrl.doc.material,
            effective_geom_stale,
        );
        if current_watermark != self.last_fem_sync_watermark {
            self.sync_fem_and_evidence_freshness();
        } else if self.in_flight_evidence_job.is_some() || self.in_flight_workholding_job.is_some()
        {
            self.sync_optimize_freshness();
        }
        if self.in_flight_motion_job.is_some() {
            let _ = self.sync_motion_study_freshness();
        }

        // Publish committed GUI edits back to the live sync bridge so hainbuch-mcp stays in sync
        if self.ctrl.mesh_revision != self.last_published_mesh_rev
            && !self.ctrl.has_modified_transaction()
        {
            self.last_published_mesh_rev = self.ctrl.mesh_revision;
            self.live_sync.publish_gui("gui_edit", &self.ctrl.doc);
        }
        // Debounce continuous assembly slider drags (>= 250 ms or on pointer release)
        // to avoid writing multi-MB live_sync.json at 60 Hz on the UI thread
        if self.workspaces.assembly.revision != self.last_published_asm_rev {
            let pointer_down = ctx.input(|i| i.pointer.any_down());
            let elapsed_ok = self
                .last_asm_publish_at
                .map(|t| t.elapsed() >= std::time::Duration::from_millis(250))
                .unwrap_or(true);
            if !pointer_down || elapsed_ok {
                self.last_published_asm_rev = self.workspaces.assembly.revision;
                self.last_asm_publish_at = Some(std::time::Instant::now());
                self.live_sync.publish_gui_assembly(
                    "gui_assembly_edit",
                    &self.ctrl.doc,
                    &self.workspaces.assembly.assembly,
                );
            } else {
                ctx.request_repaint_after(std::time::Duration::from_millis(60));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commands::{SketchEditorState, SketchTool};
    use hainbuch_sketch::SolveStatus;

    /// End-to-end professional CAD workflow regression test:
    /// New Part -> Interactive 2D Sketch -> Smart Dimensions -> Fully Defined (0 DOF) ->
    /// PropertyManager ExtrudeBoss (Preview + OK) -> HoleWizard (Preview + OK) ->
    /// Fillet (Preview + OK) -> Save .hcproj -> Reopen .hcproj -> Exact identical B-Rep volume!
    #[test]
    fn e2e_new_part_sketch_constrain_extrude_hole_fillet_hcproj_roundtrip() {
        // 1. New Empty Part
        let mut ctrl = DocumentController::new(PartDocument::empty("E2E_Spannplatte"));
        assert!(ctrl.solid.is_none());

        // 2. Create empty 2D sketch on Top plane and draw a 80x50 mm rectangle interactively
        let sk_id = ctrl.doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: Sketch2D::new(),
            },
        );
        let mut sk_ed = SketchEditorState::default();
        sk_ed.set_tool(SketchTool::Rectangle2Pt);
        if let FeatureKind::Sketch { sketch, .. } = &mut ctrl.doc.feature_mut(sk_id).unwrap().kind {
            sk_ed.handle_click(sketch, 0.0, 0.0, 2.0, false);
            assert!(sk_ed.handle_click(sketch, 60.0, 40.0, 2.0, false));

            // Smart Dimension bottom -> 80 mm, right -> 50 mm -> Fully Defined!
            sk_ed.set_tool(SketchTool::SmartDimension);
            sk_ed.handle_click(sketch, 30.0, 0.0, 2.5, false);
            sk_ed.dim_prompt.as_mut().unwrap().value_mm = 80.0;
            sk_ed.apply_dim_prompt(sketch);

            sk_ed.handle_click(sketch, 80.0, 20.0, 2.5, false);
            sk_ed.dim_prompt.as_mut().unwrap().value_mm = 50.0;
            sk_ed.apply_dim_prompt(sketch);

            let rep = sketch.solve();
            assert_eq!(rep.status, SolveStatus::FullyDefined);
            assert_eq!(rep.degrees_of_freedom, 0);
        }

        // 3. Interactive PropertyManager ExtrudeBoss (Depth = 20 mm) -> Live Preview -> OK!
        let mut boss_cmd =
            PendingFeatureCmd::start(PendingFeatureType::ExtrudeBoss, Some(sk_id), &[], &[]);
        boss_cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(boss_cmd.preview_error.is_none());
        assert!(boss_cmd.preview_mesh.is_some());
        ctrl.push_undo_atomic();
        ctrl.doc.push_feature(boss_cmd.name, boss_cmd.kind);
        ctrl.rebuild_no_autosave();
        assert!((ctrl.mass_props.volume_mm3 - 80_000.0).abs() < 10.0);

        // 4. Interactive PropertyManager HoleWizard at center (40, 25) -> Preview -> OK!
        let mut hole_cmd = PendingFeatureCmd::start(PendingFeatureType::HoleWizard, None, &[], &[]);
        if let FeatureKind::HoleWizard {
            x_mm,
            y_mm,
            counterbore_dia_mm,
            ..
        } = &mut hole_cmd.kind
        {
            *x_mm = 40.0;
            *y_mm = 25.0;
            *counterbore_dia_mm = 0.0;
        }
        hole_cmd.preview_dirty = true;
        hole_cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(hole_cmd.preview_error.is_none());
        ctrl.push_undo_atomic();
        ctrl.doc.push_feature(hole_cmd.name, hole_cmd.kind);
        ctrl.rebuild_no_autosave();
        assert!(ctrl.mass_props.volume_mm3 < 79_000.0);

        // 5. Interactive PropertyManager Fillet R=1.5 mm -> Preview -> OK!
        let mut fil_cmd = PendingFeatureCmd::start(PendingFeatureType::Fillet, None, &[], &[]);
        fil_cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(fil_cmd.preview_error.is_none());
        ctrl.push_undo_atomic();
        ctrl.doc.push_feature(fil_cmd.name, fil_cmd.kind);
        ctrl.rebuild_no_autosave();
        let final_vol = ctrl.mass_props.volume_mm3;
        let final_faces = ctrl.mass_props.num_faces;
        assert!(ctrl.diagnostics.is_empty());

        // 6. Save portable .hcproj & reopen -> Exact identical B-Rep geometry!
        let tmp = std::env::temp_dir().join("hainbuch_e2e_v3_workflow");
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let hcproj = tmp.join("E2E_Spannplatte.hcproj");
        let pkg = ProjectPackage::from_part(ctrl.doc.clone(), None, None);
        pkg.save_hcproj(&hcproj).expect("save hcproj");

        let reopened = ProjectPackage::open_hcproj(&hcproj, &tmp.join("ext")).expect("open hcproj");
        let out = reopened.part.rebuild(0.15);
        assert!(out.diagnostics.is_empty());
        assert!((out.mass_props.volume_mm3 - final_vol).abs() < 1e-2);
        assert_eq!(out.mass_props.num_faces, final_faces);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn v42_library_featureworks_design_table_and_modal_overlay_work() {
        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        assert!(!ctrl.feature_timings.is_empty());
        assert!(ctrl.geometry_audit.as_ref().is_some_and(|a| a.is_valid));

        // 1. FeatureWorks on active flange solid recognizes holes & fillets
        let fw = hainbuch_core::featureworks::recognize_brep_features(
            ctrl.solid.as_ref().unwrap(),
            &ctrl.mesh,
            &ctrl.detected_threads,
        );
        assert!(!fw.holes.is_empty());
        assert!(fw.geometry_audit.is_valid);

        // 2. Design Library insertion adds parametric feature & rebuilds cleanly
        let before_feats = ctrl.doc.features.len();
        let added = hainbuch_core::library::insert_library_item(
            &mut ctrl.doc,
            "iso4762_m8_cbore",
            PlaneRef::new(BasePlane::Top, 0.0),
            None,
        )
        .expect("insert library item");
        assert!(!added.is_empty());
        assert!(ctrl.doc.features.len() > before_feats);
        ctrl.rebuild_no_autosave();
        assert!(ctrl.solid.is_some());

        // 3. CSV Design Table roundtrip
        ctrl.doc.save_configuration("Std_v42");
        let csv = hainbuch_core::design_table::export_configurations_csv(&ctrl.doc);
        assert!(csv.contains("Std_v42"));
        let rep = hainbuch_core::design_table::import_configurations_csv(&mut ctrl.doc, &csv)
            .expect("import csv");
        assert!(rep.configs_imported >= 1);

        // 4. FEM Workspace modal overlay wiring
        let mut fem_ws = crate::workspaces::fem::FemWorkspaceState::default();
        let modal_res = hainbuch_core::fem::ModalAnalysisResult {
            status: hainbuch_core::fem::FemStatus::Valid,
            mesher_used: "Test".into(),
            num_elements: 10,
            num_nodes: 20,
            modes: vec![
                hainbuch_core::fem::ModalMode {
                    mode_index: 1,
                    frequency_hz: 210.0,
                    omega_rad_s: 210.0 * std::f64::consts::TAU,
                    vertex_amplitudes: vec![0.5; ctrl.mesh.positions.len()],
                },
                hainbuch_core::fem::ModalMode {
                    mode_index: 2,
                    frequency_hz: 420.0,
                    omega_rad_s: 420.0 * std::f64::consts::TAU,
                    vertex_amplitudes: vec![0.8; ctrl.mesh.positions.len()],
                },
            ],
            elapsed_ms: 12.0,
            warnings: Vec::new(),
            integrity: None,
        };
        fem_ws.apply_modal_result(modal_res);
        assert!(fem_ws.show_modal_in_3d);
        assert!(fem_ws.show_3d_heatmap);
        assert_eq!(fem_ws.selected_modal_mode, 0);
        fem_ws.select_modal_mode_overlay(1);
        assert_eq!(fem_ws.selected_modal_mode, 1);
    }

    #[test]
    fn startup_file_kind_classifies_all_supported_cad_formats() {
        use std::path::Path;
        assert_eq!(
            StartupFileKind::from_path(Path::new("part.hcad")),
            StartupFileKind::Part
        );
        assert_eq!(
            StartupFileKind::from_path(Path::new("PART.HCPART")),
            StartupFileKind::Part
        );
        assert_eq!(
            StartupFileKind::from_path(Path::new("proj.hcproj")),
            StartupFileKind::Project
        );
        assert_eq!(
            StartupFileKind::from_path(Path::new("chuck.hcasm")),
            StartupFileKind::Assembly
        );
        for ext in ["step", "STP", "iges", "igs", "brep", "brp", "STL"] {
            let fname = format!("model.{ext}");
            assert_eq!(
                StartupFileKind::from_path(Path::new(&fname)),
                StartupFileKind::ExternalCad,
                "extension .{ext} should classify as ExternalCad"
            );
        }
        assert_eq!(
            StartupFileKind::from_path(Path::new("notes.txt")),
            StartupFileKind::Unsupported
        );
    }

    #[test]
    fn unique_project_extract_dir_is_created_and_distinct() {
        let d1 = create_unique_project_extract_dir();
        let d2 = create_unique_project_extract_dir();
        assert_ne!(d1, d2);
        assert!(d1.is_dir());
        assert!(d2.is_dir());
        let _ = std::fs::remove_dir_all(&d1);
        let _ = std::fs::remove_dir_all(&d2);
        assert!(!d1.exists());
        assert!(!d2.exists());
    }

    #[test]
    fn clear_analysis_overlays_resets_all_overlays_and_removes_temp_dir() {
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::sample_hainbuch_flange());
        let n_verts = app.ctrl.mesh.positions.len();

        // Populate FEM heatmap, modal overlay, CAM toolpath, feature-recognition report,
        // section view, pending command, and extracted .hcproj temp dir.
        let modal_res = hainbuch_core::fem::ModalAnalysisResult {
            status: hainbuch_core::fem::FemStatus::Valid,
            mesher_used: "Test".into(),
            num_elements: 10,
            num_nodes: 20,
            modes: vec![hainbuch_core::fem::ModalMode {
                mode_index: 1,
                frequency_hz: 210.0,
                omega_rad_s: 210.0 * std::f64::consts::TAU,
                vertex_amplitudes: vec![0.5; n_verts],
            }],
            elapsed_ms: 5.0,
            warnings: Vec::new(),
            integrity: None,
        };
        app.workspaces.fem.apply_modal_result(modal_res);
        assert!(app.workspaces.fem.show_3d_heatmap);
        assert!(app.workspaces.fem.show_modal_in_3d);
        assert!(app.workspaces.fem.cached_vertex_stress.is_some());

        app.workspaces.cam.show_3d_toolpath = true;
        app.workspaces.cam.cam_draft_ack = true;
        app.featureworks_report = app.ctrl.solid.as_ref().map(|s| {
            hainbuch_core::featureworks::recognize_brep_features(
                s,
                &app.ctrl.mesh,
                &app.ctrl.detected_threads,
            )
        });
        app.show_featureworks_modal = true;
        app.section.enabled = true;
        let _ = app.section.resolve_display_mesh(
            app.ctrl.solid.as_ref(),
            &app.ctrl.mesh,
            app.ctrl.mesh_revision,
        );
        assert!(app.section.sectioned_mesh.is_some());
        app.pending_cmd = Some(PendingFeatureCmd::start(
            PendingFeatureType::Fillet,
            None,
            &[],
            &[],
        ));
        app.workspaces.fem.nlgeom_out = Some(Err("stale".into()));
        app.task_pane.pdm_loaded = true;
        app.task_pane.pdm_tag_name = "v1.0".into();
        let temp_dir = create_unique_project_extract_dir();
        assert!(temp_dir.is_dir());
        app.set_project_temp_dir(temp_dir.clone());

        app.clear_analysis_overlays();

        assert!(app.workspaces.fem.fem_out.is_none());
        assert!(app.workspaces.fem.fem_conv.is_none());
        assert!(app.workspaces.fem.modal_out.is_none());
        assert!(app.workspaces.fem.nlgeom_out.is_none());
        assert!(!app.task_pane.pdm_loaded);
        assert!(app.task_pane.pdm_tag_name.is_empty());
        assert!(!app.workspaces.fem.show_3d_heatmap);
        assert!(!app.workspaces.fem.show_modal_in_3d);
        assert!(app.workspaces.fem.cached_vertex_stress.is_none());
        assert!(app.workspaces.cam.cam_out.is_none());
        assert!(!app.workspaces.cam.show_3d_toolpath);
        assert!(!app.workspaces.cam.cam_draft_ack);
        assert!(app.featureworks_report.is_none());
        assert!(!app.show_featureworks_modal);
        assert!(!app.section.enabled);
        assert!(app.section.sectioned_mesh.is_none());
        assert!(app.section.cap_face_ids.is_empty());
        assert!(app.pending_cmd.is_none());
        assert!(app.active_project_temp_dir.is_none());
        assert!(
            !temp_dir.exists(),
            "clear_analysis_overlays must remove extracted .hcproj temp dir"
        );
    }

    #[test]
    fn open_part_or_project_path_routes_all_formats_and_clears_overlays() {
        let tmp =
            std::env::temp_dir().join(format!("hainbuch_app_open_unify_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create test dir");

        let flange = PartDocument::sample_hainbuch_flange();
        let hcad_path = tmp.join("flansch.hcad");
        flange.save_to_file(&hcad_path).expect("save hcad");

        let hcproj_path = tmp.join("flansch.hcproj");
        ProjectPackage::from_part(flange.clone(), None, None)
            .save_hcproj(&hcproj_path)
            .expect("save hcproj");

        let hcasm_path = tmp.join("baugruppe.hcasm");
        let asm_doc = hainbuch_core::assembly::AssemblyDocument::empty("TestBaugruppe");
        asm_doc.save_to_file(&hcasm_path).expect("save hcasm");

        let brep_path = tmp.join("kegel.brep");
        let rebuilt = flange.rebuild(0.2);
        rebuilt
            .solid
            .as_ref()
            .expect("flange solid")
            .export_brep(&brep_path)
            .expect("export brep");

        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Start"));

        // 1. Open .hcad clears active overlays
        app.section.enabled = true;
        app.workspaces.cam.show_3d_toolpath = true;
        app.pending_cmd = Some(PendingFeatureCmd::start(
            PendingFeatureType::Chamfer,
            None,
            &[],
            &[],
        ));
        app.open_part_or_project_path(&hcad_path);
        assert_eq!(app.ctrl.current_file.as_deref(), Some(hcad_path.as_path()));
        assert!(!app.section.enabled);
        assert!(!app.workspaces.cam.show_3d_toolpath);
        assert!(app.pending_cmd.is_none());

        // 2. Open .hcproj sets temp dir and clears overlays
        app.workspaces.fem.show_3d_heatmap = true;
        app.open_part_or_project_path(&hcproj_path);
        assert_eq!(
            app.ctrl.current_project_file.as_deref(),
            Some(hcproj_path.as_path())
        );
        let proj_tmp = app
            .active_project_temp_dir
            .clone()
            .expect("hcproj temp dir tracked");
        assert!(proj_tmp.is_dir());
        assert!(!app.workspaces.fem.show_3d_heatmap);

        // 3. Open .hcasm switches to Assembly mode and cleans previous .hcproj temp dir
        app.open_part_or_project_path(&hcasm_path);
        assert_eq!(app.center_mode, CenterMode::Assembly);
        assert_eq!(app.ribbon_tab, RibbonTab::Assembly);
        assert!(!proj_tmp.exists());

        // 4. Open .brep imports external CAD into a fresh PartDocument
        app.open_part_or_project_path(&brep_path);
        assert_eq!(app.center_mode, CenterMode::Viewport3D);
        assert_eq!(app.ctrl.doc.name, "kegel");
        assert!(app.ctrl.solid.is_some());

        // 5. Unsupported extension leaves current doc intact
        let txt_path = tmp.join("readme.txt");
        std::fs::write(&txt_path, "hello").expect("write txt");
        app.open_part_or_project_path(&txt_path);
        assert_eq!(app.ctrl.doc.name, "kegel");
        assert!(app
            .status_toast
            .contains("Nicht unterstuetztes Dateiformat"));

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn open_part_or_project_path_hcproj_recovery_and_tamper_rejection() {
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_app_hcproj_recovery_repro_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp test dir");

        let flange = PartDocument::sample_hainbuch_flange();
        let expected_vol = flange.rebuild(0.25).mass_props.volume_mm3;
        assert!(expected_vol > 1000.0, "sample flange must have real volume");

        let hcproj_path = tmp.join("Hainbuch_Spannflansch.hcproj");
        ProjectPackage::from_part(flange.clone(), None, None)
            .save_hcproj(&hcproj_path)
            .expect("save valid hcproj");
        let valid_bytes = std::fs::read(&hcproj_path).expect("read valid hcproj");
        let backup_path = ProjectPackage::backup_path_for(&hcproj_path);

        // (a) Clean normal .hcproj opens cleanly without recovery warning
        let mut app_clean = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Leer"));
        app_clean.open_part_or_project_path(&hcproj_path);
        assert_eq!(app_clean.ctrl.doc.name, flange.name);
        assert!(app_clean.ctrl.solid.is_some());
        assert!(
            (app_clean.ctrl.mass_props.volume_mm3 - expected_vol).abs() < expected_vol * 0.02,
            "clean open geometry volume mismatch: {} vs {}",
            app_clean.ctrl.mass_props.volume_mm3,
            expected_vol
        );
        assert_eq!(
            app_clean.ctrl.current_project_file.as_deref(),
            Some(hcproj_path.as_path())
        );
        assert!(
            app_clean.project_open_notice.is_none(),
            "clean normal .hcproj must not raise a recovery/error banner"
        );
        assert!(app_clean.status_toast.contains("SHA-256 geprueft"));

        // (b1) Crashed 0-byte .hcproj + valid .bak + orphaned .tmp -> MUST recover via normal user path!
        std::fs::write(&backup_path, &valid_bytes).expect("plant valid backup");
        std::fs::write(&hcproj_path, b"").expect("truncate primary to 0 bytes");
        let orphan_tmp = tmp.join(".Hainbuch_Spannflansch.hcproj.99999.deadbeef.tmp");
        std::fs::write(&orphan_tmp, b"partial-write").expect("plant orphan tmp");

        let mut app_rec_0b = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Leer"));
        app_rec_0b.open_part_or_project_path(&hcproj_path);
        assert_eq!(
            app_rec_0b.ctrl.doc.name, flange.name,
            "0-byte crashed .hcproj with valid .bak must recover through open_part_or_project_path (toast: {})",
            app_rec_0b.status_toast
        );
        assert!(app_rec_0b.ctrl.solid.is_some());
        assert!(
            (app_rec_0b.ctrl.mass_props.volume_mm3 - expected_vol).abs() < expected_vol * 0.02,
            "recovered 0-byte geometry volume mismatch"
        );
        let notice_0b = app_rec_0b
            .project_open_notice
            .as_ref()
            .expect("visible recovery banner state must be populated after .bak restore");
        assert_eq!(notice_0b.kind, ProjectOpenNoticeKind::RecoveredFromBackup);
        assert_eq!(
            notice_0b.recovered_from.as_deref(),
            Some(backup_path.as_path())
        );
        assert_eq!(notice_0b.cleaned_temp_count, 1);
        assert!(
            notice_0b.detail.contains("1 verwaiste Temp-Datei"),
            "recovery banner detail must mention cleaned temp file count, got: {}",
            notice_0b.detail
        );
        assert!(
            app_rec_0b.status_toast.contains("Backup")
                && app_rec_0b.status_toast.contains("wiederhergestellt")
                && app_rec_0b.status_toast.contains("1 verwaiste Temp-Datei"),
            "recovery must surface unmistakable user notice in status_toast, got: {}",
            app_rec_0b.status_toast
        );
        assert!(!orphan_tmp.exists(), "orphaned .tmp must be cleaned");
        assert!(!backup_path.exists(), "consumed .bak must be cleaned");

        // (b2) Crashed mid-ZIP truncated .hcproj + valid .bak -> MUST recover via normal user path!
        std::fs::write(&backup_path, &valid_bytes).expect("plant valid backup for truncated");
        std::fs::write(&hcproj_path, &valid_bytes[..valid_bytes.len() / 2])
            .expect("write half-truncated zip");
        let mut app_rec_trunc = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Leer"));
        app_rec_trunc.open_part_or_project_path(&hcproj_path);
        assert_eq!(
            app_rec_trunc.ctrl.doc.name, flange.name,
            "truncated .hcproj with valid .bak must recover through open_part_or_project_path (toast: {})",
            app_rec_trunc.status_toast
        );
        assert!(
            (app_rec_trunc.ctrl.mass_props.volume_mm3 - expected_vol).abs() < expected_vol * 0.02,
            "recovered truncated geometry volume mismatch"
        );
        let notice_trunc = app_rec_trunc
            .project_open_notice
            .as_ref()
            .expect("visible recovery banner state must be populated for truncated .hcproj");
        assert_eq!(
            notice_trunc.kind,
            ProjectOpenNoticeKind::RecoveredFromBackup
        );
        assert_eq!(notice_trunc.cleaned_temp_count, 0);

        // (c) SHA-256 tampered complete .hcproj + valid .bak -> MUST FAIL LOUDLY and load ZERO doc!
        // Construct a structurally valid STORE ZIP with a bad SHA-256 in manifest.json.
        let bad_part = PartDocument::empty("TamperedPart");
        let bad_part_json = serde_json::to_vec_pretty(&bad_part).expect("part json");
        let mut bad_inv = std::collections::BTreeMap::new();
        bad_inv.insert("parts/TamperedPart.hcad".to_string(), "0".repeat(64));
        let bad_manifest = hainbuch_core::project::ProjectManifest {
            schema_version: hainbuch_core::project::PROJECT_PACKAGE_VERSION,
            project_name: "TamperedPart".into(),
            created_utc_epoch_s: 1_700_000_000,
            active_part_entry: "parts/TamperedPart.hcad".into(),
            drawing_entry: None,
            assembly_entry: None,
            sha256_inventory: bad_inv,
        };
        let bad_manifest_json = serde_json::to_vec_pretty(&bad_manifest).expect("manifest json");
        let tampered_bytes = build_minimal_store_zip_for_test(&[
            ("manifest.json", &bad_manifest_json),
            ("parts/TamperedPart.hcad", &bad_part_json),
        ]);
        std::fs::write(&backup_path, &valid_bytes).expect("plant valid backup alongside tampered");
        std::fs::write(&hcproj_path, &tampered_bytes).expect("write tampered primary");

        let mut app_tampered = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Leer"));
        app_tampered.open_part_or_project_path(&hcproj_path);
        assert_eq!(
            app_tampered.ctrl.doc.name, "Leer",
            "SHA-256 tampered .hcproj MUST NOT load tampered or stale backup document!"
        );
        assert!(
            app_tampered.ctrl.solid.is_none(),
            "SHA-256 tampered .hcproj must leave zero loaded solid"
        );
        assert!(
            app_tampered.ctrl.current_project_file.is_none(),
            "SHA-256 tampered .hcproj must not bind current_project_file"
        );
        assert!(
            app_tampered.active_project_temp_dir.is_none(),
            "SHA-256 tampered .hcproj must not leave an active project temp dir"
        );
        let notice_err = app_tampered
            .project_open_notice
            .as_ref()
            .expect("visible error banner state must be populated on SHA-256 tampering");
        assert_eq!(notice_err.kind, ProjectOpenNoticeKind::IntegrityOrOpenError);
        assert!(
            notice_err.detail.contains("SHA-256"),
            "error banner must expose explicit SHA-256 mismatch, got: {}",
            notice_err.detail
        );
        assert!(
            app_tampered.status_toast.contains("Projektpaket-Fehler")
                && app_tampered.status_toast.contains("SHA-256"),
            "tampered .hcproj must display explicit SHA-256 error in status_toast, got: {}",
            app_tampered.status_toast
        );
        assert_eq!(
            std::fs::read(&hcproj_path).expect("read tampered primary"),
            tampered_bytes,
            "tampered primary must NOT be silently overwritten with .bak"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    fn build_minimal_store_zip_for_test(entries: &[(&str, &[u8])]) -> Vec<u8> {
        fn crc32(data: &[u8]) -> u32 {
            let mut crc = 0xFFFF_FFFFu32;
            for &b in data {
                crc ^= b as u32;
                for _ in 0..8 {
                    crc = if (crc & 1) != 0 {
                        (crc >> 1) ^ 0xEDB8_8320
                    } else {
                        crc >> 1
                    };
                }
            }
            !crc
        }
        let mut out = Vec::new();
        let mut cd = Vec::new();
        for (name, data) in entries {
            let nb = name.as_bytes();
            let off = out.len() as u32;
            let c = crc32(data);
            let sz = data.len() as u32;
            let nl = nb.len() as u16;
            out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
            out.extend_from_slice(&20u16.to_le_bytes());
            out.extend_from_slice(&0x0800u16.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(&0x5421u16.to_le_bytes());
            out.extend_from_slice(&c.to_le_bytes());
            out.extend_from_slice(&sz.to_le_bytes());
            out.extend_from_slice(&sz.to_le_bytes());
            out.extend_from_slice(&nl.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(nb);
            out.extend_from_slice(data);

            cd.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
            cd.extend_from_slice(&20u16.to_le_bytes());
            cd.extend_from_slice(&20u16.to_le_bytes());
            cd.extend_from_slice(&0x0800u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0x5421u16.to_le_bytes());
            cd.extend_from_slice(&c.to_le_bytes());
            cd.extend_from_slice(&sz.to_le_bytes());
            cd.extend_from_slice(&sz.to_le_bytes());
            cd.extend_from_slice(&nl.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u32.to_le_bytes());
            cd.extend_from_slice(&off.to_le_bytes());
            cd.extend_from_slice(nb);
        }
        let cd_off = out.len() as u32;
        let cd_sz = cd.len() as u32;
        let count = entries.len() as u16;
        out.extend_from_slice(&cd);
        out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&count.to_le_bytes());
        out.extend_from_slice(&count.to_le_bytes());
        out.extend_from_slice(&cd_sz.to_le_bytes());
        out.extend_from_slice(&cd_off.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out
    }

    #[test]
    fn clean_empty_startup_has_zero_features_and_three_visible_planes() {
        let doc = HainbuchCadApp::default_startup_document();
        assert_eq!(doc.name, "Neues_Bauteil");
        assert!(doc.features.is_empty(), "startup document must be empty");
        assert_eq!(
            doc.standard_plane_visibility,
            [true, false, true, false, true, false],
            "Vorne, Oben, Rechts must be visible by default"
        );

        let mut app = HainbuchCadApp::new_headless_for_test(doc);
        assert!(app.ctrl.solid.is_none());
        assert!(app.show_planes);
        assert!(app.show_plane_labels);
        assert!(
            app.awaiting_sketch_plane,
            "empty startup must immediately prompt the user to pick a 3D plane"
        );
        assert_eq!(app.ribbon_tab, RibbonTab::Sketch);
        assert_eq!(app.center_mode, CenterMode::Viewport3D);
        assert!(app.ctrl.doc.is_standard_plane_visible(BasePlane::Front));
        assert!(app.ctrl.doc.is_standard_plane_visible(BasePlane::Top));
        assert!(app.ctrl.doc.is_standard_plane_visible(BasePlane::Right));
        assert!(!app.ctrl.doc.is_standard_plane_visible(BasePlane::Back));
        assert!(!app.ctrl.doc.is_standard_plane_visible(BasePlane::Bottom));
        assert!(!app.ctrl.doc.is_standard_plane_visible(BasePlane::Left));
        // Camera must be framed cleanly on the empty 3-plane triad around origin
        assert!(app.camera.target.length() < 1e-3);
        assert!(app.camera.distance > 100.0 && app.camera.distance < 1000.0);

        // Picking a plane immediately creates Skizze 1 and exits plane-selection mode
        app.create_new_sketch_on_plane(BasePlane::Top);
        assert!(!app.awaiting_sketch_plane);
        assert!(app.active_sketch_id.is_some());
        assert_eq!(app.center_mode, CenterMode::Sketch2D);

        // Creating a fresh empty part re-enters startup plane selection mode
        let ctx = egui::Context::default();
        app.handle_ribbon_action(&ctx, RibbonAction::NewEmptyPart);
        assert!(app.awaiting_sketch_plane);
        assert_eq!(app.ribbon_tab, RibbonTab::Sketch);
        assert_eq!(app.center_mode, CenterMode::Viewport3D);
        assert!(app.ctrl.doc.features.is_empty());
    }

    #[test]
    fn change_sketch_plane_moves_sketch_preserves_entities_pushes_one_undo_and_rebuilds_extrusion()
    {
        let mut doc = PartDocument::empty("Rehost_Test");
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(60.0, 0.0, false);
        let p2 = sk.add_point(60.0, 40.0, false);
        let p3 = sk.add_point(0.0, 40.0, false);
        sk.add_line(p0, p1, false);
        sk.add_line(p1, p2, false);
        sk.add_line(p2, p3, false);
        sk.add_line(p3, p0, false);
        // Add a construction centerline + distance constraint to verify full preservation
        let c0 = sk.add_point(0.0, 20.0, false);
        let c1 = sk.add_point(60.0, 20.0, false);
        sk.add_line(c0, c1, true);
        sk.add_constraint(hainbuch_sketch::SketchConstraint::Distance {
            id: 0,
            a: p0,
            b: p1,
            value: 60.0,
        });
        let orig_entities = sk.entities.len();
        let orig_constraints = sk.constraints.len();

        let sk_id = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Austragen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );

        let mut app = HainbuchCadApp::new_headless_for_test(doc);
        assert!(app.ctrl.solid.is_some());
        let front_span_y = app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1];
        let front_span_z = app.ctrl.mass_props.bbox_max[2] - app.ctrl.mass_props.bbox_min[2];
        assert!(
            (front_span_y - 40.0).abs() < 1.0 && (front_span_z - 20.0).abs() < 1.0,
            "Front plane extrusion should span Y=40, Z=20; got Y={front_span_y}, Z={front_span_z}"
        );
        let undo_before = app.ctrl.undo_labels.len();

        // Move sketch from BasePlane::Front -> BasePlane::Top
        app.editing_sketch_plane_for = Some(sk_id);
        assert!(app.change_sketch_plane(sk_id, SketchPlaneTarget::Base(BasePlane::Top)));
        assert_eq!(app.editing_sketch_plane_for, None);
        assert_eq!(
            app.ctrl.undo_labels.len(),
            undo_before + 1,
            "change_sketch_plane must push exactly 1 Undo step"
        );

        // Verify sketch entities, constraints, and construction line are 100% preserved
        let feat = app.ctrl.doc.feature(sk_id).expect("sketch still exists");
        match &feat.kind {
            FeatureKind::Sketch {
                plane,
                plane_feature_id,
                sketch,
            } => {
                assert_eq!(plane.base, BasePlane::Top);
                assert_eq!(*plane_feature_id, None);
                assert_eq!(sketch.entities.len(), orig_entities);
                assert_eq!(sketch.constraints.len(), orig_constraints);
                assert!(
                    sketch.entities.iter().any(|e| e.is_construction()),
                    "construction centerline must be preserved"
                );
            }
            other => panic!("expected FeatureKind::Sketch, got {other:?}"),
        }

        // Extruded 3D solid must now extrude along +Y (20 mm) and span Z=40 mm
        assert!(app.ctrl.solid.is_some());
        let top_span_y = app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1];
        let top_span_z = app.ctrl.mass_props.bbox_max[2] - app.ctrl.mass_props.bbox_min[2];
        assert!(
            (top_span_y - 20.0).abs() < 1.0 && (top_span_z - 40.0).abs() < 1.0,
            "Top plane extrusion should span Y=20, Z=40; got Y={top_span_y}, Z={top_span_z}"
        );

        // Invalid planar face ID must be rejected cleanly without adding an Undo step
        assert!(!app.change_sketch_plane(sk_id, SketchPlaneTarget::PlanarFace(999_999)));
        assert_eq!(app.ctrl.undo_labels.len(), undo_before + 1);

        // Single Undo step restores the exact original Front-plane orientation
        assert!(app.ctrl.undo_step());
        let restored_span_z = app.ctrl.mass_props.bbox_max[2] - app.ctrl.mass_props.bbox_min[2];
        assert!((restored_span_z - 20.0).abs() < 1.0);
    }

    #[test]
    fn selecting_sketch_tool_before_sketch_arms_pending_tool_until_plane_selected() {
        let mut app =
            HainbuchCadApp::new_headless_for_test(HainbuchCadApp::default_startup_document());
        let ctx = egui::Context::default();
        assert!(app.active_sketch_id.is_none());
        assert_eq!(app.pending_sketch_tool, None);

        // User clicks Hilfslinie (Centerline) in the top Skizze ribbon before opening a sketch
        app.handle_ribbon_action(&ctx, RibbonAction::SelectSketchTool(SketchTool::Centerline));
        assert!(
            app.awaiting_sketch_plane,
            "should enter interactive 3D plane selection mode"
        );
        assert_eq!(app.pending_sketch_tool, Some(SketchTool::Centerline));
        assert!(app.active_sketch_id.is_none());

        // User picks the Front plane -> opens sketch with Centerline armed and clears pending_sketch_tool
        app.handle_tree_action(FeatureTreeAction::SelectPlane(PlaneTarget::Standard(
            BasePlane::Front,
        )));
        assert!(!app.awaiting_sketch_plane);
        assert_eq!(app.pending_sketch_tool, None);
        assert!(app.active_sketch_id.is_some());
        assert_eq!(app.center_mode, CenterMode::Sketch2D);
        assert_eq!(app.workspaces.sketch.tool, SketchTool::Centerline);
    }

    #[test]
    fn project_temp_dir_survives_hcasm_open_and_live_sync_while_referenced() {
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_app_temp_dir_lifetime_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create test dir");

        // Create a real BREP file and pack a PartDocument referencing it into .hcproj
        let flange = PartDocument::sample_hainbuch_flange();
        let rebuilt = flange.rebuild(0.25);
        let step_src = tmp.join("bauteil.brep");
        rebuilt
            .solid
            .as_ref()
            .expect("flange solid")
            .export_brep(&step_src)
            .expect("export brep");

        let mut imported_part = PartDocument::empty("ImportProjekt");
        imported_part.push_feature(
            "bauteil.brep",
            FeatureKind::ImportedStep {
                path: step_src.clone(),
            },
        );
        let hcproj_path = tmp.join("import_projekt.hcproj");
        ProjectPackage::from_part(imported_part, None, None)
            .save_hcproj(&hcproj_path)
            .expect("save hcproj");

        let hcasm_path = tmp.join("ext_baugruppe.hcasm");
        hainbuch_core::assembly::AssemblyDocument::empty("ExterneBaugruppe")
            .save_to_file(&hcasm_path)
            .expect("save hcasm");

        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Start"));
        app.open_part_or_project_path(&hcproj_path);
        let proj_tmp = app
            .active_project_temp_dir
            .clone()
            .expect("hcproj temp dir active");
        assert!(proj_tmp.is_dir());
        assert!(
            part_doc_references_dir(&app.ctrl.doc, &proj_tmp),
            "extracted hcproj part must reference its temp dir"
        );

        // 1. Opening a standalone .hcasm must keep active_project_temp_dir alive because
        //    the open PartDocument still references the extracted STEP/BREP inside it!
        app.open_part_or_project_path(&hcasm_path);
        assert!(
            proj_tmp.is_dir(),
            "opening .hcasm must NOT delete temp dir while active PartDocument references it"
        );
        assert_eq!(
            app.active_project_temp_dir.as_deref(),
            Some(proj_tmp.as_path())
        );

        // 2. Receiving an MCP live-sync update that still references proj_tmp must keep it alive
        let synced_doc = app.ctrl.doc.clone();
        app.apply_live_sync_envelope(hainbuch_core::live_sync::LiveSyncEnvelope {
            schema_version: hainbuch_core::live_sync::LIVE_SYNC_SCHEMA_VERSION,
            seq: 10,
            timestamp_ms: 1,
            source: hainbuch_core::live_sync::LiveSyncSource::Mcp,
            source_pid: std::process::id(),
            event: "mcp_keep_ref".into(),
            fit_camera: false,
            doc: synced_doc,
            assembly: None,
        });
        assert!(
            proj_tmp.is_dir(),
            "MCP live-sync keeping temp dir reference must keep temp dir alive"
        );

        // 3. Receiving an MCP live-sync assembly update while PartDocument still references proj_tmp
        app.apply_live_sync_envelope(hainbuch_core::live_sync::LiveSyncEnvelope {
            schema_version: hainbuch_core::live_sync::LIVE_SYNC_SCHEMA_VERSION,
            seq: 11,
            timestamp_ms: 2,
            source: hainbuch_core::live_sync::LiveSyncSource::Mcp,
            source_pid: std::process::id(),
            event: "mcp_asm_only".into(),
            fit_camera: false,
            doc: PartDocument::empty("IgnoredWhenAsmPresent"),
            assembly: Some(hainbuch_core::assembly::AssemblyDocument::empty(
                "SyncedAsm",
            )),
        });
        assert!(
            proj_tmp.is_dir(),
            "MCP assembly live-sync must keep temp dir alive while PartDocument references it"
        );

        // 4. Replacing PartDocument via MCP live-sync with a clean doc that has NO reference
        //    releases and deletes proj_tmp immediately!
        app.apply_live_sync_envelope(hainbuch_core::live_sync::LiveSyncEnvelope {
            schema_version: hainbuch_core::live_sync::LIVE_SYNC_SCHEMA_VERSION,
            seq: 12,
            timestamp_ms: 3,
            source: hainbuch_core::live_sync::LiveSyncSource::Mcp,
            source_pid: std::process::id(),
            event: "mcp_clean_part".into(),
            fit_camera: false,
            doc: PartDocument::empty("SauberesTeil"),
            assembly: None,
        });
        assert!(app.active_project_temp_dir.is_none());
        assert!(
            !proj_tmp.exists(),
            "temp dir must be deleted once neither PartDocument nor AssemblyDocument references it"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn choosing_plane_hides_other_standard_planes_until_re_picking_or_swapping() {
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("EbenenFokus"));
        // At startup (plane-pick mode): Vorne, Oben, Rechts are all shown for selection
        assert!(app.awaiting_sketch_plane);
        assert!(app.ctrl.doc.is_standard_plane_visible(BasePlane::Front));
        assert!(app.ctrl.doc.is_standard_plane_visible(BasePlane::Top));
        assert!(app.ctrl.doc.is_standard_plane_visible(BasePlane::Right));

        // 1. User chooses Top plane -> ONLY Top remains visible; Front & Right immediately hide!
        app.create_new_sketch_on_plane(BasePlane::Top);
        let sk_id = app.active_sketch_id.expect("new sketch id");
        assert!(!app.awaiting_sketch_plane);
        assert!(app.ctrl.doc.is_standard_plane_visible(BasePlane::Top));
        assert!(!app.ctrl.doc.is_standard_plane_visible(BasePlane::Front));
        assert!(!app.ctrl.doc.is_standard_plane_visible(BasePlane::Right));

        // 2. When user wants to swap the sketch plane, all 3 primary planes reappear temporarily
        app.start_edit_sketch_plane(sk_id);
        assert_eq!(app.editing_sketch_plane_for, Some(sk_id));
        let pick_planes =
            effective_viewport_planes(&app.ctrl.resolved_planes, app.show_planes, true, None);
        assert!(pick_planes
            .iter()
            .any(|p| p.base_plane == Some(BasePlane::Front)));
        assert!(pick_planes
            .iter()
            .any(|p| p.base_plane == Some(BasePlane::Top)));
        assert!(pick_planes
            .iter()
            .any(|p| p.base_plane == Some(BasePlane::Right)));

        // 3. User swaps to Right -> ONLY Right remains visible; Top & Front are hidden!
        assert!(app.change_sketch_plane(sk_id, SketchPlaneTarget::Base(BasePlane::Right)));
        assert!(app.ctrl.doc.is_standard_plane_visible(BasePlane::Right));
        assert!(!app.ctrl.doc.is_standard_plane_visible(BasePlane::Top));
        assert!(!app.ctrl.doc.is_standard_plane_visible(BasePlane::Front));
    }

    #[test]
    fn sketch2d_local_undo_redo_never_destroys_sketch_and_commits_one_atomic_step_or_cancels_cleanly(
    ) {
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("SketchUndoE2E"));
        let ctx = egui::Context::default();
        assert_eq!(app.ctrl.undo_labels.len(), 0);

        // 1. Open new sketch on Top plane -> draw 2 entities -> Ctrl+Z pops per-action sketch stack
        app.create_new_sketch_on_plane(BasePlane::Top);
        let sk_id = app.active_sketch_id.expect("active sketch");
        assert_eq!(app.center_mode, CenterMode::Sketch2D);

        if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(sk_id).unwrap().kind
        {
            app.workspaces.sketch.set_tool(SketchTool::Line);
            assert!(!app
                .workspaces
                .sketch
                .handle_click(sketch, 0.0, 0.0, 1.5, false));
            assert!(app
                .workspaces
                .sketch
                .handle_click(sketch, 40.0, 0.0, 1.5, false));
            app.workspaces
                .sketch
                .set_tool(SketchTool::CircleCenterRadius);
            assert!(!app
                .workspaces
                .sketch
                .handle_click(sketch, 20.0, 20.0, 1.5, false));
            assert!(app
                .workspaces
                .sketch
                .handle_click(sketch, 30.0, 20.0, 1.5, false));
            assert_eq!(sketch.entities.len(), 5); // 2 line points + 1 line + 1 circle center point + 1 circle
        }

        // Undo Circle inside Sketch2D -> stays in Sketch2D, line remains!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert_eq!(app.center_mode, CenterMode::Sketch2D);
        assert_eq!(app.active_sketch_id, Some(sk_id));
        if let FeatureKind::Sketch { sketch, .. } = &app.ctrl.doc.feature(sk_id).unwrap().kind {
            assert_eq!(sketch.entities.len(), 3);
        }

        // Undo Line -> sketch is empty, STILL in Sketch2D!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert_eq!(app.center_mode, CenterMode::Sketch2D);
        assert_eq!(app.active_sketch_id, Some(sk_id));

        // Extra Undo on empty sketch_undo_stack -> clean NO-OP (does NOT delete active_sketch_id!)
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert_eq!(app.center_mode, CenterMode::Sketch2D);
        assert_eq!(app.active_sketch_id, Some(sk_id));
        assert!(app.ctrl.doc.feature(sk_id).is_some());

        // Redo Line & Redo Circle
        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        if let FeatureKind::Sketch { sketch, .. } = &app.ctrl.doc.feature(sk_id).unwrap().kind {
            assert_eq!(sketch.entities.len(), 5);
        }

        // Finish sketch -> commits EXACTLY 1 atomic step onto main FeatureManager undo stack!
        app.handle_ribbon_action(&ctx, RibbonAction::FinishActiveSketch);
        assert_eq!(app.center_mode, CenterMode::Viewport3D);
        assert_eq!(app.ctrl.undo_labels.len(), 1);

        // 2. Create a 2nd new sketch, draw geometry, then click Abbrechen -> 0 undo pollution & discarded!
        app.create_new_sketch_on_plane(BasePlane::Front);
        let sk2_id = app.active_sketch_id.expect("second sketch");
        if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(sk2_id).unwrap().kind
        {
            app.workspaces.sketch.set_tool(SketchTool::Point);
            assert!(app
                .workspaces
                .sketch
                .handle_click(sketch, 10.0, 10.0, 1.5, false));
        }
        app.handle_ribbon_action(&ctx, RibbonAction::CancelActiveSketch);
        assert_eq!(app.center_mode, CenterMode::Viewport3D);
        assert!(app.ctrl.doc.feature(sk2_id).is_none());
        assert_eq!(
            app.ctrl.undo_labels.len(),
            1,
            "cancelling new sketch must produce 0 extra undo steps"
        );
    }

    #[test]
    fn pmi_single_source_of_truth_cross_doc_reset_hcdrw_drop_and_multi_delete_work() {
        use hainbuch_core::drawing::{DatumTag, DrawingDocument, GdtCallout, GdtSymbol};

        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::sample_hainbuch_flange());
        let ctx = egui::Context::default();

        // 1. Single source of truth for 3D MBD / GD&T across PartDocument, DimXpert, Drawing & 3D PMI
        let planar_fid = app
            .ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar)
            .expect("flange planar face")
            .id;
        app.ctrl.push_undo_labeled("PMI Bezug A + Ebenheit");
        app.ctrl.doc.pmi_datums.push(DatumTag {
            letter: "A".into(),
            x_mm: 90.0,
            y_mm: 60.0,
            ..Default::default()
        });
        app.ctrl.doc.pmi_gdt.push(GdtCallout {
            symbol: GdtSymbol::Flatness,
            tolerance_mm: 0.02,
            datum: "A".into(),
            note: format!("F#{planar_fid} Planflaeche"),
            ..Default::default()
        });
        app.sync_pmi_from_part_to_drawing();
        assert_eq!(app.workspaces.drawing.drawing_cfg.datum_tags.len(), 1);
        assert_eq!(app.workspaces.drawing.drawing_cfg.gdt_callouts.len(), 1);
        assert_eq!(app.dimxpert.datums.len(), 1);
        assert_eq!(app.dimxpert.annotations.len(), 1);
        let anchors = crate::viewport::build_3d_pmi_anchors_with_hints(
            &app.ctrl.mesh,
            &app.workspaces.drawing.drawing_cfg,
            &app.dimxpert.datum_face_hints(),
        );
        assert_eq!(anchors.len(), 2);

        // Undo restores PartDocument, DrawingDocument, and DimXpert in lockstep
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!(app.ctrl.doc.pmi_datums.is_empty());
        assert!(app.workspaces.drawing.drawing_cfg.datum_tags.is_empty());
        assert!(app.dimxpert.datums.is_empty());

        // 2. Multi-selected feature deletion deletes all selected independent features in 1 atomic Undo step
        let rp1 = app.ctrl.doc.push_feature(
            "MultiRef1",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 30.0),
                definition: None,
                visible: true,
            },
        );
        let rp2 = app.ctrl.doc.push_feature(
            "MultiRef2",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Front, 45.0),
                definition: None,
                visible: true,
            },
        );
        app.tree_state.multi_selected = vec![rp1, rp2];
        app.tree_state.selected_feature = Some(rp2);
        let undo_before = app.ctrl.undo_labels.len();
        app.delete_selected_tree_features();
        assert!(app.ctrl.doc.feature(rp1).is_none());
        assert!(app.ctrl.doc.feature(rp2).is_none());
        assert!(app.tree_state.multi_selected.is_empty());
        assert_eq!(app.ctrl.undo_labels.len(), undo_before + 1);
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!(app.ctrl.doc.feature(rp1).is_some());
        assert!(app.ctrl.doc.feature(rp2).is_some());

        // 3. Cross-document reset wipes Project A's assembly, drawing, FEM face IDs, CAM fixtures & tree state
        app.workspaces.assembly.load_assembly(
            hainbuch_core::assembly::AssemblyDocument::sample_hainbuch_chuck_assembly(),
        );
        assert!(!app.workspaces.assembly.assembly.components.is_empty());
        app.workspaces.drawing.drawing_cfg.title = "Projekt_A_Zeichnung".into();
        app.workspaces.fem.fem_cfg.fixed_face_ids = vec![1, 2];
        app.workspaces.fem.fem_cfg.load_face_ids = vec![3];
        app.workspaces
            .cam
            .cam_cfg
            .fixtures
            .push(hainbuch_core::cam::FixtureBox {
                name: "Spannpratze".into(),
                min_cad: [-10.0, 0.0, -10.0],
                max_cad: [10.0, 15.0, 10.0],
            });
        app.tree_state.multi_selected = vec![rp1];

        app.handle_ribbon_action(&ctx, RibbonAction::NewEmptyPart);
        assert!(
            app.workspaces.assembly.assembly.components.is_empty(),
            "NewEmptyPart must reset assembly so SaveProjectPackage never leaks Project A's assembly"
        );
        assert_eq!(app.workspaces.drawing.drawing_cfg.title, "Neues_Bauteil");
        assert!(app.workspaces.fem.fem_cfg.fixed_face_ids.is_empty());
        assert!(app.workspaces.fem.fem_cfg.load_face_ids.is_empty());
        assert!(app.workspaces.cam.cam_cfg.fixtures.is_empty());
        assert!(app.tree_state.multi_selected.is_empty());

        // 4. Drag-and-drop (`handle_dropped_files`) opens `.hcdrw` and syncs PMI
        let tmp = std::env::temp_dir().join(format!("hainbuch_drop_hcdrw_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let hcdrw_path = tmp.join("zeichnung.hcdrw");
        let drw_file = DrawingDocument {
            title: "Gedroppte_Zeichnung".into(),
            datum_tags: vec![DatumTag {
                letter: "B".into(),
                x_mm: 55.0,
                y_mm: 40.0,
                ..Default::default()
            }],
            ..DrawingDocument::default()
        };
        drw_file.save_to_file(&hcdrw_path).expect("save .hcdrw");

        let dropped = egui::DroppedFile {
            path: Some(hcdrw_path),
            ..Default::default()
        };
        assert!(app.handle_dropped_files(&[dropped]));
        assert_eq!(app.center_mode, CenterMode::Drawing);
        assert_eq!(
            app.workspaces.drawing.drawing_cfg.title,
            "Gedroppte_Zeichnung"
        );
        assert_eq!(app.ctrl.doc.pmi_datums.len(), 1);
        assert_eq!(app.dimxpert.datums.len(), 1);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn separated_engineering_studio_labs_and_closed_loop_optimizer_with_undo() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        doc.material = hainbuch_core::MaterialKind::AlloySteel42CrMo4;
        let mut app = HainbuchCadApp::new_headless_for_test(doc);
        let ctx = egui::Context::default();

        // 1. Render all 4 separated studio labs headlessly in Engineering ribbon tab
        app.ribbon_tab = RibbonTab::Engineering;
        for mode in [
            CenterMode::Metrology,
            CenterMode::CalculixLab,
            CenterMode::OpenFoamLab,
            CenterMode::Optimize,
        ] {
            app.center_mode = mode;
            let _ = ctx.run(egui::RawInput::default(), |ctx| {
                let _ = draw_command_ribbon(
                    ctx,
                    &mut app.ctrl,
                    &mut app.ribbon_tab,
                    &mut app.center_mode,
                    &mut app.panels,
                    &app.camera,
                    &mut app.display_mode,
                    &mut app.show_mesh_wireframe,
                    &mut app.show_planes,
                    &mut app.show_plane_labels,
                    &mut app.show_grid,
                    app.active_sketch_id,
                    app.workspaces.sketch.tool,
                    app.pending_sketch_tool,
                    app.tree_state.selected_feature,
                    app.awaiting_sketch_plane,
                    app.selected_plane,
                    app.tool,
                    &mut app.selection,
                    &mut app.section,
                    app.workspaces.sketch.can_undo(),
                    app.workspaces.sketch.can_redo(),
                );
                egui::CentralPanel::default().show(ctx, |ui| match mode {
                    CenterMode::Metrology => {
                        let _ = crate::workspaces::metrology::ui_metrology_lab(
                            &mut app.workspaces.metrology,
                            ui,
                            &app.ctrl,
                            None,
                            app.show_mesh_wireframe,
                            &mut app.status_toast,
                        );
                    }
                    CenterMode::CalculixLab => {
                        let _ = crate::workspaces::calculix_lab::ui_calculix_lab(
                            &mut app.workspaces.calculix_lab,
                            ui,
                            &app.ctrl.doc,
                            app.ctrl.solid.is_some(),
                            None,
                            &mut app.status_toast,
                        );
                    }
                    CenterMode::OpenFoamLab => {
                        let _ = crate::workspaces::openfoam_lab::ui_openfoam_lab(
                            &mut app.workspaces.openfoam_lab,
                            ui,
                            &app.ctrl.doc,
                            app.ctrl.solid.is_some(),
                            app.workspaces.calculix_lab.latest_joint_gap_um(),
                            &mut app.status_toast,
                        );
                    }
                    CenterMode::Optimize => {
                        let fem_cert = app.active_verified_fem_cert_sha256();
                        let _ = crate::workspaces::optimize::ui_optimize_lab(
                            &mut app.workspaces.optimize,
                            ui,
                            &app.ctrl,
                            app.workspaces.calculix_lab.scan_report.as_ref(),
                            fem_cert.as_deref(),
                        );
                    }
                    _ => {}
                });
            });
        }

        // 2. Closed-loop Optimize: RefreshSnapshot -> ApplyTolerances -> Material change -> UndoLast
        app.handle_optimize_action(&ctx, OptimizeAction::RefreshSnapshot);
        assert!(app.workspaces.optimize.current_snapshot.is_some());

        let pmi_before = app.ctrl.doc.pmi_gdt.len();
        app.handle_optimize_action(&ctx, OptimizeAction::RunApplyTolerances);
        assert!(app.ctrl.doc.pmi_gdt.len() > pmi_before);
        assert_eq!(app.dimxpert.annotations.len(), app.ctrl.doc.pmi_gdt.len());
        assert!(app.ctrl.undo.can_undo());

        // Material tuning via Optimize lab pushes an undo step and reduces mass
        let mass_before = app.ctrl.mass_grams;
        app.workspaces.optimize.selected_material = hainbuch_core::MaterialKind::TitaniumTi6Al4V;
        app.handle_optimize_action(&ctx, OptimizeAction::RunMaterialAndParams);
        assert_eq!(
            app.ctrl.doc.material,
            hainbuch_core::MaterialKind::TitaniumTi6Al4V
        );
        assert!(app.ctrl.mass_grams < mass_before);
        assert!(app.ctrl.inertia_tensor.is_some());
        assert!(app.ctrl.mesh_quality.is_some());

        // UndoLast cleanly restores AlloySteel42CrMo4 and refreshes snapshot
        app.handle_optimize_action(&ctx, OptimizeAction::UndoLast);
        assert_eq!(
            app.ctrl.doc.material,
            hainbuch_core::MaterialKind::AlloySteel42CrMo4
        );
        assert!((app.ctrl.mass_grams - mass_before).abs() < 1e-3);
    }

    #[test]
    fn v19_ui_ux_command_registry_theme_async_preview_and_on_canvas_anchors() {
        use crate::ui::command_registry::{search_commands, COMMAND_CATALOG};
        use crate::ui::theme::{active_theme_mode, ThemeMode, ThemeTokens};
        use hainbuch_core::failure::{FitBound, FitMeasure, GeometryFit};

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::sample_hainbuch_flange());

        // 1. Unified Command Registry executes Dark & HighContrast theme changes cleanly
        let rctx = RibbonContext::from_document_state(
            &app.ctrl,
            app.center_mode,
            app.active_sketch_id,
            app.selected_plane,
            &app.selection,
            false,
        );
        let dark_matches = search_commands("dunkel", crate::ui::UiLanguage::De, &rctx, &[], &[]);
        assert!(!dark_matches.is_empty());
        let dark_entry = &COMMAND_CATALOG[dark_matches[0].index];
        assert_eq!(dark_entry.id, "ui.theme_dark");
        app.execute_command_target(&ctx, (dark_entry.build_target)());
        assert_eq!(app.panels.theme_mode, ThemeMode::Dark);
        assert_eq!(active_theme_mode(), ThemeMode::Dark);
        assert_eq!(ThemeMode::HighContrast.css_attr(), "high-contrast");
        assert!(ThemeTokens::for_mode(ThemeMode::Dark).wcag_text_contrast_ratio() >= 10.0);
        // Restore Light mode for subsequent tests
        app.execute_command_target(&ctx, CommandTarget::SetTheme(ThemeMode::Light));
        assert_eq!(active_theme_mode(), ThemeMode::Light);

        // 2. On-Canvas 3D handle anchors & 3D error callout anchors resolve on real B-Rep geometry
        let first_edge = app.ctrl.mesh.edges[0].id;
        let first_face = app.ctrl.mesh.faces[0].id;
        let (anchor, axis) = app
            .edge_handle_anchor_and_axis(Some(first_edge))
            .expect("edge handle anchor must resolve on real flange");
        assert!(anchor.is_finite() && axis.length() > 0.9);
        let edge_fit =
            GeometryFit::closed(3.5, FitMeasure::Radius, FitBound::AtMost, Some(first_edge));
        let face_fit = GeometryFit::closed(
            2.0,
            FitMeasure::WallThickness,
            FitBound::AtMost,
            Some(first_face),
        );
        assert!(app.anchor_for_geometry_fit(&edge_fit).is_some());
        assert!(app.anchor_for_geometry_fit(&face_fit).is_some());

        // 3. Async cancellable 3D preview pipeline completes cleanly off the UI thread
        let mut cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::Fillet,
            None,
            &[first_edge],
            &[],
            Some(&app.ctrl.mesh),
        );
        let started = cmd.poll_or_dispatch_async_preview(
            &app.ctrl.doc,
            &app.ctrl.resolved_planes,
            app.ctrl.solid.as_ref(),
            Some(&app.ctrl.mesh),
        );
        assert!(started, "async OCCT preview must dispatch cleanly");
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(45);
        while std::time::Instant::now() < deadline {
            let busy = cmd.poll_or_dispatch_async_preview(
                &app.ctrl.doc,
                &app.ctrl.resolved_planes,
                app.ctrl.solid.as_ref(),
                Some(&app.ctrl.mesh),
            );
            if !busy && (cmd.preview_mesh.is_some() || cmd.preview_error.is_some()) {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(15));
        }
        assert!(
            cmd.preview_mesh.is_some() || cmd.preview_error.is_some(),
            "async preview must deliver either a mesh or a structured diagnostic"
        );
        cmd.cancel_preview();
        assert!(!cmd.is_preview_computing());
    }

    #[test]
    fn desktop_step_import_hydrates_pmi_syncs_drawing_and_atomic_undo_redo() {
        use hainbuch_core::drawing::{
            export_step_ap242_with_pmi_verified, generate_drawing, DatumTag, DrawingDocument,
            GdtCallout, GdtSymbol,
        };
        use hainbuch_core::step_validation::StepPmiUnsupportedKind;

        // 1. Build a real machined block with two Ø6.350 mm (Ø0.250 in) through-bores (Datum B & C)
        //    and top Datum A plane, export AP242 STEP, and enrich with INCH-unit NIST-style PMI
        //    (T2 Perpendicularity Ø0.015(P)|A, T3 Position Ø0.020(P)|A|B, D1 Ø0.250 +0.003/-0.000,
        //    and T19 product-wide general profile).
        let mut src_doc = PartDocument::empty("DesktopStepPmiSource");
        let mut sk_base = Sketch2D::new();
        sk_base.add_constrained_rect(-40.0, -25.0, 80.0, 50.0);
        let f_sk = src_doc.push_feature(
            "Sketch_Base",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_base,
            },
        );
        src_doc.push_feature(
            "Extrude_Base",
            FeatureKind::ExtrudeBoss {
                sketch_id: f_sk,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut sk_hole_b = Sketch2D::new();
        sk_hole_b.add_circle(-20.0, 0.0, 3.175, false);
        let f_sk_hole_b = src_doc.push_feature(
            "Sketch_HoleB",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_hole_b,
            },
        );
        src_doc.push_feature(
            "Cut_DatumBoreB",
            FeatureKind::ExtrudeCut {
                sketch_id: f_sk_hole_b,
                depth_mm: 30.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );
        let mut sk_hole_c = Sketch2D::new();
        sk_hole_c.add_circle(20.0, 0.0, 3.175, false);
        let f_sk_hole_c = src_doc.push_feature(
            "Sketch_HoleC",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_hole_c,
            },
        );
        src_doc.push_feature(
            "Cut_DatumBoreC",
            FeatureKind::ExtrudeCut {
                sketch_id: f_sk_hole_c,
                depth_mm: 30.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );
        let src_out = src_doc.rebuild(0.25);
        assert!(!src_out.has_errors());
        let src_solid = src_out.solid.as_ref().expect("source solid");
        let face_a = src_out
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.95)
            .expect("Datum A top plane");
        let face_b = src_out
            .mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && f.centroid[0] < -10.0)
            .expect("Datum B cylinder (-X)");
        let face_c = src_out
            .mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && f.centroid[0] > 10.0)
            .expect("Datum C cylinder (+X)");

        src_doc.pmi_datums.extend([
            DatumTag {
                letter: "A".into(),
                x_mm: 15.0,
                y_mm: 15.0,
                target_face_id: Some(face_a.id),
                ..Default::default()
            },
            DatumTag {
                letter: "B".into(),
                x_mm: 35.0,
                y_mm: 15.0,
                target_face_id: Some(face_b.id),
                ..Default::default()
            },
            DatumTag {
                letter: "C".into(),
                x_mm: 55.0,
                y_mm: 15.0,
                target_face_id: Some(face_c.id),
                ..Default::default()
            },
        ]);
        src_doc.pmi_gdt.extend([
            GdtCallout {
                symbol: GdtSymbol::Perpendicularity,
                tolerance_mm: 0.381,
                datum: "A".into(),
                note: "T2 Ø0.381 | A".into(),
                target_face_id: Some(face_b.id),
                ..Default::default()
            },
            GdtCallout {
                symbol: GdtSymbol::Position,
                tolerance_mm: 0.508,
                datum: "A|B".into(),
                note: "T3 Ø0.508 | A|B".into(),
                target_face_id: Some(face_c.id),
                ..Default::default()
            },
        ]);
        src_doc.sync_pmi_bindings(&src_out.mesh, &src_out.tnp_registry);

        let drw_cfg = DrawingDocument::for_part(&src_doc);
        let drw = generate_drawing(
            &src_doc,
            src_solid,
            &src_out.mesh,
            &src_out.mass_props,
            src_out.mass_grams,
            &drw_cfg,
        );
        let tmp =
            std::env::temp_dir().join(format!("hainbuch_app_step_pmi_undo_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create test dir");
        let step_path = tmp.join("ftc07_desktop_fixture.step");
        export_step_ap242_with_pmi_verified(
            src_solid,
            &drw,
            &step_path,
            Some(&src_out.tnp_registry),
            true,
        )
        .expect("export base AP242 PMI STEP");

        // Enrich exported AP242 STEP with an INCH-unit D1 dimensional tolerance on Datum B,
        // a (P) PROJECTED_ZONE_DEFINITION on T2, and a T19 product-wide general profile.
        let raw_step = std::fs::read_to_string(&step_path).expect("read exported STEP");
        let pmi_parsed = hainbuch_core::step_validation::parse_step_ap242_semantic_pmi(&raw_step);
        let dat_b_df = pmi_parsed
            .datums
            .iter()
            .find(|d| d.letter == "B")
            .and_then(|d| d.datum_feature_entity_id)
            .expect("Datum B DATUM_FEATURE");
        let perp_id = pmi_parsed
            .geom_tolerances
            .iter()
            .find(|g| {
                g.kind == hainbuch_core::step_validation::StepPmiGeomTolKind::Perpendicularity
            })
            .map(|g| g.entity_id)
            .expect("T2 Perpendicularity entity");
        let mut max_id = 0u64;
        let mut pds_id = 0u64;
        let mut ctx_id = 0u64;
        for stmt in raw_step.split(';') {
            let t = stmt.trim();
            if let Some(rest) = t.strip_prefix('#') {
                if let Some(eq) = rest.find('=') {
                    if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                        max_id = max_id.max(id);
                        let rhs = rest[eq + 1..].trim();
                        if rhs.starts_with("PRODUCT_DEFINITION_SHAPE(") && pds_id == 0 {
                            pds_id = id;
                        }
                        if rhs.contains("GEOMETRIC_REPRESENTATION_CONTEXT")
                            && rhs.contains("GLOBAL_UNIT_ASSIGNED_CONTEXT")
                            && ctx_id == 0
                        {
                            ctx_id = id;
                        }
                    }
                }
            }
        }
        let b = max_id + 100;
        let extra = format!(
            "#{0} = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
             #{1} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#{0});\n\
             #{2} = ( CONVERSION_BASED_UNIT('INCH',#{1}) LENGTH_UNIT() NAMED_UNIT(*) );\n\
             #{3} = DIMENSIONAL_SIZE(#{dat_b_df},'diameter');\n\
             #{4} = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(0.25),#{2}) REPRESENTATION_ITEM('nominal value') );\n\
             #{5} = SHAPE_DIMENSION_REPRESENTATION('',(#{4}),#{ctx_id});\n\
             #{6} = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{3},#{5});\n\
             #{7} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0),#{2});\n\
             #{8} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.003),#{2});\n\
             #{9} = TOLERANCE_VALUE(#{7},#{8});\n\
             #{10} = PLUS_MINUS_TOLERANCE(#{9},#{3});\n\
             #{11} = TOLERANCE_ZONE_FORM('cylindrical or circular');\n\
             #{12} = TOLERANCE_ZONE('',$,#{pds_id},.F.,(#{perp_id}),#{11});\n\
             #{13} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.425),#{2});\n\
             #{14} = PROJECTED_ZONE_DEFINITION(#{12},(),#{dat_b_df},#{13});\n\
             #{15} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.06),#{2});\n\
             #{16} = SURFACE_PROFILE_TOLERANCE('GeneralProfile.T19','',#{15},#{pds_id});\n",
            b,
            b + 1,
            b + 2,
            b + 3,
            b + 4,
            b + 5,
            b + 6,
            b + 7,
            b + 8,
            b + 9,
            b + 10,
            b + 11,
            b + 12,
            b + 13,
            b + 14,
            b + 15,
            b + 16,
        );
        let endsec_pos = raw_step.rfind("ENDSEC;").expect("DATA ENDSEC;");
        let mut enriched = String::with_capacity(raw_step.len() + extra.len() + 8);
        enriched.push_str(&raw_step[..endsec_pos]);
        enriched.push_str(&extra);
        enriched.push_str(&raw_step[endsec_pos..]);
        std::fs::write(&step_path, &enriched).expect("write enriched AP242 STEP");

        // 2. Desktop `import_step_path`: hydrates PMI + syncs drawing_cfg + atomic Undo/Redo!
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("EmptyStart"));
        assert!(app.ctrl.doc.features.is_empty());
        assert!(app.ctrl.doc.pmi_datums.is_empty());
        assert!(app.ctrl.doc.pmi_gdt.is_empty());
        assert!(app.ctrl.doc.pmi_dimensions.is_empty());

        app.import_step_path(step_path.clone());
        assert_eq!(app.ctrl.doc.features.len(), 1);
        assert_eq!(app.ctrl.doc.pmi_datums.len(), 3);
        assert_eq!(app.ctrl.doc.pmi_gdt.len(), 2);
        assert_eq!(app.ctrl.doc.pmi_dimensions.len(), 1);
        assert!(
            app.ctrl
                .doc
                .pmi_datums
                .iter()
                .all(|d| d.target_face_id.is_some()
                    && d.tnp_face_key.is_some()
                    && d.target_face_signature.is_some()),
            "every hydrated datum must have resolved face_id + TNP key + signature"
        );
        assert!(
            app.ctrl
                .doc
                .pmi_gdt
                .iter()
                .all(|g| g.target_face_id.is_some()
                    && g.tnp_face_key.is_some()
                    && g.target_face_signature.is_some()),
            "every hydrated GDT must have resolved face_id + TNP key + signature"
        );
        let d1 = &app.ctrl.doc.pmi_dimensions[0];
        assert!((d1.nominal_si.expect("D1 nominal mm") - 6.350).abs() < 1e-4);
        assert!((d1.upper_tol_si.expect("D1 upper tol mm") - 0.0762).abs() < 1e-4);
        assert!(d1.target_face_id.is_some() && d1.tnp_face_key.is_some());

        // Unsupported/complex modifiers ((P) and T19 general profile) MUST fail closed!
        assert!(app
            .ctrl
            .doc
            .pmi_unsupported_or_complex
            .iter()
            .any(|u| u.kind == StepPmiUnsupportedKind::ProjectedToleranceZone));
        assert!(app
            .ctrl
            .doc
            .pmi_unsupported_or_complex
            .iter()
            .any(|u| u.kind == StepPmiUnsupportedKind::ProductWideWithoutExplicitFaces));
        let hyd_rep = app
            .ctrl
            .doc
            .pmi_hydration_report
            .as_ref()
            .expect("hydration report");
        assert!(!hyd_rep.is_release_grade_complete);

        // Drawing config & DimXpert must be synced identically!
        assert_eq!(
            app.workspaces.drawing.drawing_cfg.datum_tags,
            app.ctrl.doc.pmi_datums
        );
        assert_eq!(
            app.workspaces.drawing.drawing_cfg.gdt_callouts,
            app.ctrl.doc.pmi_gdt
        );

        // 3. Atomic Undo: 1 step rolls back ImportedStep + ALL hydrated PMI + drawing_cfg!
        assert!(app.ctrl.undo_step(), "atomic undo of import_step_path");
        app.sync_pmi_from_part_to_drawing();
        assert!(app.ctrl.doc.features.is_empty());
        assert!(app.ctrl.doc.pmi_datums.is_empty());
        assert!(app.ctrl.doc.pmi_gdt.is_empty());
        assert!(app.ctrl.doc.pmi_dimensions.is_empty());
        assert!(app.ctrl.doc.pmi_unsupported_or_complex.is_empty());
        assert!(app.ctrl.doc.pmi_hydration_report.is_none());
        assert!(app.workspaces.drawing.drawing_cfg.datum_tags.is_empty());
        assert!(app.workspaces.drawing.drawing_cfg.gdt_callouts.is_empty());

        // 4. Atomic Redo: 1 step restores ImportedStep + ALL hydrated PMI + drawing_cfg!
        assert!(app.ctrl.redo_step(), "atomic redo of import_step_path");
        app.sync_pmi_from_part_to_drawing();
        assert_eq!(app.ctrl.doc.features.len(), 1);
        assert_eq!(app.ctrl.doc.pmi_datums.len(), 3);
        assert_eq!(app.ctrl.doc.pmi_gdt.len(), 2);
        assert_eq!(app.ctrl.doc.pmi_dimensions.len(), 1);
        assert!(!app.ctrl.doc.pmi_unsupported_or_complex.is_empty());
        assert!(app.ctrl.doc.pmi_hydration_report.is_some());
        assert_eq!(
            app.workspaces.drawing.drawing_cfg.datum_tags,
            app.ctrl.doc.pmi_datums
        );
        assert_eq!(
            app.workspaces.drawing.drawing_cfg.gdt_callouts,
            app.ctrl.doc.pmi_gdt
        );

        // 5. Direct `open_part_or_project_path` on `.step` ALSO hydrates PMI & syncs drawing!
        let mut app_open = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Other"));
        app_open.open_part_or_project_path(&step_path);
        assert_eq!(app_open.ctrl.doc.pmi_datums.len(), 3);
        assert_eq!(app_open.ctrl.doc.pmi_gdt.len(), 2);
        assert_eq!(app_open.ctrl.doc.pmi_dimensions.len(), 1);
        assert_eq!(
            app_open.workspaces.drawing.drawing_cfg.datum_tags,
            app_open.ctrl.doc.pmi_datums
        );
        assert_eq!(
            app_open.workspaces.drawing.drawing_cfg.gdt_callouts,
            app_open.ctrl.doc.pmi_gdt
        );

        // 6. Fail-closed Desktop AP242 Export Gate (`export_step_ap242_to_path`):
        //    - Strict mode (`allow_lossy = false`): MUST refuse BEFORE creating any STEP or
        //      .pmi.json file because `(P)` ProjectedToleranceZone and `T19` ProductWide cannot
        //      be represented losslessly in OCCT XCAF!
        let strict_out = tmp.join("strict_refused_ap242.step");
        let strict_res = app.export_step_ap242_to_path(&strict_out, false);
        assert!(
            strict_res.is_err(),
            "Desktop strict export MUST fail closed when (P) and T19 are present"
        );
        assert!(
            !strict_out.exists(),
            "Strict fail-closed refusal MUST NOT create the STEP file on disk"
        );
        assert!(
            !strict_out.with_extension("pmi.json").exists(),
            "Strict fail-closed refusal MUST NOT create the .pmi.json sidecar on disk"
        );
        assert!(
            app.status_toast.contains("blockiert")
                && app.status_toast.contains("keine Datei geschrieben"),
            "Desktop error toast must clearly state export was blocked without writing: {}",
            app.status_toast
        );

        //    - Conscious exploratory opt-in (`allow_lossy = true`): writes STEP with native XCAF
        //      D1 dimension, AND surfaces prominent quantified semantic-loss warning in toast!
        let expl_out = tmp.join("exploratory_ap242.step");
        let expl_rep = app
            .export_step_ap242_to_path(&expl_out, true)
            .expect("explicit exploratory AP242 export should succeed with quantified loss report");
        assert!(expl_out.exists() && expl_out.with_extension("pmi.json").exists());
        assert!(!expl_rep.semantic_loss_report.is_lossless);
        assert_eq!(expl_rep.bound_datum_count, 3);
        assert_eq!(expl_rep.bound_gdt_count, 2);
        assert_eq!(expl_rep.bound_dimension_count, 1);
        assert_eq!(
            expl_rep
                .semantic_loss_report
                .degraded_or_unsupported_modifier_count,
            1
        );
        assert_eq!(
            expl_rep
                .semantic_loss_report
                .omitted_product_wide_callout_count,
            1
        );
        assert!(
            app.status_toast.contains("EXPLORATIV")
                && app.status_toast.contains("NICHT VERLUSTFREI")
                && app.status_toast.contains("SEMANTISCHER VERLUST"),
            "Exploratory export toast must prominently warn about quantified semantic loss: {}",
            app.status_toast
        );
        let expl_xcaf = hainbuch_core::step_validation::inspect_step_xcaf_pmi(&expl_out)
            .expect("OCCT XCAF readback of Desktop exploratory export");
        assert_eq!(expl_xcaf.dimensions.len(), 1);
        assert!((expl_xcaf.dimensions[0].value - 6.350).abs() < 1e-4);
        assert!((expl_xcaf.dimensions[0].upper_tol - 0.0762).abs() < 1e-4);

        // 7. Clean lossless Desktop document (Datums + D1 + native (M), zero (P)/T19/Fill.1):
        //    strict mode (`allow_lossy = false`) MUST succeed with `is_lossless == true` and
        //    full round-trip of D1 + (M)!
        let clean_step = tmp.join("clean_d1_mmc_source.step");
        let mut clean_doc = src_doc.clone();
        clean_doc
            .pmi_gdt_modifiers
            .push(hainbuch_core::step_validation::HydratedStepGdtModifier {
                gdt_index: 1,
                step_entity_id: None,
                modifier: hainbuch_kernel::PmiGdtModifier::MaximumMaterialRequirement,
            });
        clean_doc
            .pmi_dimensions
            .push(hainbuch_core::step_validation::HydratedStepDimension {
                step_entity_id: 15130,
                kind: hainbuch_core::step_validation::StepPmiDimensionKind::Size,
                name: "diameter".into(),
                is_angular: false,
                source_unit_name: "mm".into(),
                nominal_si: Some(6.350),
                lower_tol_si: Some(0.0),
                upper_tol_si: Some(0.0762),
                lower_limit_si: None,
                upper_limit_si: None,
                formatted_si: "Ø6.350 +0.0762/+0.0000 mm".into(),
                target_face_id: Some(face_b.id),
                tnp_face_key: src_out.tnp_registry.face_id_to_key.get(&face_b.id).cloned(),
                target_face_signature: Some(hainbuch_core::FaceSignature::from(face_b)),
                target_faces: Vec::new(),
                secondary_faces: Vec::new(),
            });
        let mut clean_app = HainbuchCadApp::new_headless_for_test(clean_doc);
        let clean_rep = clean_app
            .export_step_ap242_to_path(&clean_step, false)
            .expect("lossless Desktop document with D1 + (M) must pass strict lossless gate");
        assert!(clean_rep.semantic_loss_report.is_lossless);
        assert_eq!(clean_rep.bound_dimension_count, 1);
        assert_eq!(clean_rep.bound_gdt_modifier_count, 1);
        assert!(
            clean_app.status_toast.contains("verlustfrei"),
            "Clean lossless export toast should confirm lossless export: {}",
            clean_app.status_toast
        );
        let clean_xcaf = hainbuch_core::step_validation::inspect_step_xcaf_pmi(&clean_step)
            .expect("XCAF readback of clean lossless Desktop export");
        assert_eq!(clean_xcaf.dimensions.len(), 1);
        assert!((clean_xcaf.dimensions[0].value - 6.350).abs() < 1e-4);
        assert!(clean_xcaf
            .geom_tolerances
            .iter()
            .any(|g| g.material_requirement == "M"));

        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Shared test helper: collects every painted text string & screen rect from an `egui::FullOutput`.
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

    fn find_param_edit_rect(out: &egui::FullOutput, param_name: &str) -> egui::Rect {
        let texts = collect_painted_texts(out);
        let label_rect = texts
            .iter()
            .find(|(t, _)| t == param_name)
            .unwrap_or_else(|| panic!("parameter label '{param_name}' not found in UI"))
            .1;
        // The TextEdit sits in the second column right next to the parameter name on the same row.
        let mut row_candidates: Vec<(f32, egui::Rect)> = texts
            .iter()
            .filter(|(t, r)| {
                t != param_name
                    && r.left() > label_rect.right() - 2.0
                    && (r.center().y - label_rect.center().y).abs() < 12.0
            })
            .map(|(_, r)| (r.left(), *r))
            .collect();
        row_candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        row_candidates
            .first()
            .unwrap_or_else(|| panic!("TextEdit for '{param_name}' not found on row"))
            .1
    }

    fn find_param_delete_rect(out: &egui::FullOutput, param_name: &str) -> egui::Rect {
        let texts = collect_painted_texts(out);
        let label_rect = texts
            .iter()
            .find(|(t, _)| t == param_name)
            .unwrap_or_else(|| panic!("parameter label '{param_name}' not found"))
            .1;
        texts
            .iter()
            .find(|(t, r)| t == "X" && (r.center().y - label_rect.center().y).abs() < 12.0)
            .unwrap_or_else(|| panic!("delete button 'X' for '{param_name}' not found"))
            .1
    }

    fn find_button_rect(out: &egui::FullOutput, label: &str) -> egui::Rect {
        let texts = collect_painted_texts(out);
        texts
            .iter()
            .find(|(t, _)| t == label)
            .unwrap_or_else(|| panic!("button '{label}' not found in painted UI"))
            .1
    }

    fn drive_multiframe_param_edit(
        ctx: &egui::Context,
        app: &mut HainbuchCadApp,
        param_name: &str,
        chars: &[&str],
        finish_mode: &str, // "enter" | "blur" | "escape"
    ) -> (Vec<String>, egui::FullOutput) {
        let out0 = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx);
        });
        let edit_pos = find_param_edit_rect(&out0, param_name).center();

        // Frame 1: click to focus
        let _ = ctx.run(click_raw_input(edit_pos), |ctx| {
            app.show_parameters_panel(ctx);
        });

        // Frames 2..: select-all on first char, then type one char per frame, checking doc stays untouched!
        let mut live_doc_exprs_during_typing = Vec::new();
        for (idx, ch) in chars.iter().enumerate() {
            let mut raw = egui::RawInput::default();
            if idx == 0 {
                raw.events.push(egui::Event::Key {
                    key: egui::Key::A,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::COMMAND,
                });
            }
            raw.events.push(egui::Event::Text((*ch).to_string()));
            let _ = ctx.run(raw, |ctx| {
                app.show_parameters_panel(ctx);
            });
            let cur_expr = app
                .ctrl
                .doc
                .parameters
                .iter()
                .find(|p| p.name == param_name)
                .map(|p| p.expr.clone())
                .unwrap_or_default();
            live_doc_exprs_during_typing.push(cur_expr);
        }

        // Final frame: Enter, Blur (click outside), or Escape
        let final_raw = match finish_mode {
            "enter" => {
                let mut raw = egui::RawInput::default();
                raw.events.push(egui::Event::Key {
                    key: egui::Key::Enter,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                });
                raw
            }
            "escape" => {
                let mut raw = egui::RawInput::default();
                raw.events.push(egui::Event::Key {
                    key: egui::Key::Escape,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                });
                raw
            }
            "blur" => click_raw_input(egui::pos2(600.0, 500.0)),
            other => panic!("unsupported finish_mode: {other}"),
        };
        let out_final = ctx.run(final_raw, |ctx| {
            app.show_parameters_panel(ctx);
        });
        // Run one extra paint pass so any post-action inline error banner / synced draft renders cleanly
        let out_settled = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx);
        });
        let _ = out_final;
        (live_doc_exprs_during_typing, out_settled)
    }

    #[test]
    fn p1_multiframe_egui_parameters_transactional_edit_undo_redo_noop_escape_and_validation() {
        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::sample_hainbuch_flange());
        app.center_mode = CenterMode::Parameters;
        app.tree_state.selected_feature = Some(2); // Austragen1 (ExtrudeBoss)

        let bbox_y =
            |a: &HainbuchCadApp| a.ctrl.mass_props.bbox_max[1] - a.ctrl.mass_props.bbox_min[1];
        let param_expr = |a: &HainbuchCadApp, name: &str| {
            a.ctrl
                .doc
                .parameters
                .iter()
                .find(|p| p.name == name)
                .map(|p| p.expr.clone())
        };

        assert_eq!(param_expr(&app, "Flansch_H").as_deref(), Some("18"));
        assert!((bbox_y(&app) - 46.0).abs() < 1e-3);
        assert_eq!(app.ctrl.undo_labels.len(), 0);

        // 1. Multi-frame typing 18 -> 20 + Enter: ZERO live doc mutation while typing, ONE atomic Undo!
        let (during_typing, _out) =
            drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &["2", "0"], "enter");
        assert_eq!(
            during_typing,
            vec!["18".to_string(), "18".to_string()],
            "doc.parameters must NEVER mutate live per keystroke"
        );
        assert_eq!(param_expr(&app, "Flansch_H").as_deref(), Some("20"));
        assert!((bbox_y(&app) - 48.0).abs() < 1e-3);
        assert_eq!(app.ctrl.undo_labels.len(), 1);
        assert_eq!(app.tree_state.selected_feature, Some(2));

        // 2. Undo restores 18 mm & bbox_y = 46.0 mm; Redo restores 20 mm & bbox_y = 48.0 mm!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert_eq!(param_expr(&app, "Flansch_H").as_deref(), Some("18"));
        assert!((bbox_y(&app) - 46.0).abs() < 1e-3);
        assert_eq!(
            app.workspaces
                .parameters
                .expr_drafts
                .get("Flansch_H")
                .map(String::as_str),
            Some("18")
        );

        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert_eq!(param_expr(&app, "Flansch_H").as_deref(), Some("20"));
        assert!((bbox_y(&app) - 48.0).abs() < 1e-3);
        assert_eq!(
            app.workspaces
                .parameters
                .expr_drafts
                .get("Flansch_H")
                .map(String::as_str),
            Some("20")
        );

        // 3. Multi-frame typing 20 -> 19 via Blur (click outside): ONE atomic Undo!
        let (during_blur, _) =
            drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &["1", "9"], "blur");
        assert_eq!(during_blur, vec!["20".to_string(), "20".to_string()]);
        assert_eq!(param_expr(&app, "Flansch_H").as_deref(), Some("19"));
        assert!((bbox_y(&app) - 47.0).abs() < 1e-3);
        assert_eq!(app.ctrl.undo_labels.len(), 2);
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert_eq!(param_expr(&app, "Flansch_H").as_deref(), Some("20"));
        assert!((bbox_y(&app) - 48.0).abs() < 1e-3);

        // 4. No-op focus/blur: ZERO undo entry, ZERO rebuild!
        let undo_before_noop = app.ctrl.undo_labels.len();
        let rev_before_noop = app.ctrl.mesh_revision;
        let out_noop0 = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx)
        });
        let edit_pos = find_param_edit_rect(&out_noop0, "Flansch_H").center();
        let _ = ctx.run(click_raw_input(edit_pos), |ctx| {
            app.show_parameters_panel(ctx)
        });
        let _ = ctx.run(click_raw_input(egui::pos2(600.0, 500.0)), |ctx| {
            app.show_parameters_panel(ctx);
        });
        assert_eq!(
            app.ctrl.undo_labels.len(),
            undo_before_noop,
            "No-op focus/blur must push ZERO undo entries"
        );
        assert_eq!(
            app.ctrl.mesh_revision, rev_before_noop,
            "No-op focus/blur must trigger ZERO rebuilds"
        );

        // 5. Escape while editing cancels draft immediately -> ZERO doc mutation, ZERO undo, ZERO rebuild!
        let undo_before_esc = app.ctrl.undo_labels.len();
        let rev_before_esc = app.ctrl.mesh_revision;
        let (during_esc, _) =
            drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &["9", "9"], "escape");
        assert_eq!(during_esc, vec!["20".to_string(), "20".to_string()]);
        assert_eq!(param_expr(&app, "Flansch_H").as_deref(), Some("20"));
        assert_eq!(
            app.workspaces
                .parameters
                .expr_drafts
                .get("Flansch_H")
                .map(String::as_str),
            Some("20"),
            "Escape must revert draft back to committed doc value"
        );
        assert_eq!(app.ctrl.undo_labels.len(), undo_before_esc);
        assert_eq!(app.ctrl.mesh_revision, rev_before_esc);

        // 6. Invalid expressions (cycle, division by zero, unknown symbol, syntax error):
        //    rejected atomically with inline red error + toast; doc, undo, mesh, selected_feature untouched!
        for bad_expr in ["Flansch_H + 1", "1 / 0", "Unbekannt_Var + 5", "20 + *"] {
            let undo_before = app.ctrl.undo_labels.len();
            let rev_before = app.ctrl.mesh_revision;
            let (_, out_err) =
                drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &[bad_expr], "enter");
            let painted: Vec<String> = collect_painted_texts(&out_err)
                .into_iter()
                .map(|(t, _)| t)
                .collect();
            assert!(
                app.workspaces.parameters.last_error.is_some(),
                "bad expr '{bad_expr}' must set inline last_error"
            );
            assert!(
                painted.iter().any(|t| t.contains("Validierungsfehler")),
                "bad expr '{bad_expr}' must display inline validation error banner"
            );
            assert!(
                app.status_toast.contains("Parameter-Fehler"),
                "bad expr '{bad_expr}' must surface status toast, got: {}",
                app.status_toast
            );
            assert_eq!(param_expr(&app, "Flansch_H").as_deref(), Some("20"));
            assert_eq!(app.ctrl.undo_labels.len(), undo_before);
            assert_eq!(app.ctrl.mesh_revision, rev_before);
            assert_eq!(app.tree_state.selected_feature, Some(2));
        }
        // Clicking "Entwurf verwerfen" clears error and restores draft to "20"
        let out_err_panel = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx);
        });
        let revert_pos = find_button_rect(&out_err_panel, "Entwurf verwerfen").center();
        let _ = ctx.run(click_raw_input(revert_pos), |ctx| {
            app.show_parameters_panel(ctx);
        });
        assert!(app.workspaces.parameters.last_error.is_none());
        assert_eq!(
            app.workspaces
                .parameters
                .expr_drafts
                .get("Flansch_H")
                .map(String::as_str),
            Some("20")
        );

        // 7. Add Parameter (+ Parameter): reject duplicate cleanly, accept valid, Undo/Redo cleanly!
        let undo_before_dup = app.ctrl.undo_labels.len();
        app.workspaces.parameters.new_param_name = "Flansch_H".into();
        app.workspaces.parameters.new_param_expr = "25".into();
        let out_p = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx)
        });
        let add_pos = find_button_rect(&out_p, "+ Parameter").center();
        let _ = ctx.run(click_raw_input(add_pos), |ctx| {
            app.show_parameters_panel(ctx)
        });
        assert!(app.workspaces.parameters.last_error.is_some());
        assert_eq!(app.ctrl.undo_labels.len(), undo_before_dup);

        app.workspaces.parameters.new_param_name = "Hilfs_Mass".into();
        app.workspaces.parameters.new_param_expr = "Flansch_D * 0.25".into();
        let out_p2 = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx)
        });
        let add_pos2 = find_button_rect(&out_p2, "+ Parameter").center();
        let _ = ctx.run(click_raw_input(add_pos2), |ctx| {
            app.show_parameters_panel(ctx)
        });
        assert!(app.workspaces.parameters.last_error.is_none());
        assert!((app.ctrl.resolved_parameters["Hilfs_Mass"] - 27.5).abs() < 1e-6);
        assert_eq!(app.ctrl.undo_labels.len(), undo_before_dup + 1);

        // Referenced parameter 'Flansch_H' cannot be deleted while bound to features
        let undo_before_del_ref = app.ctrl.undo_labels.len();
        let out_p3 = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx)
        });
        let del_flansch = find_param_delete_rect(&out_p3, "Flansch_H").center();
        let _ = ctx.run(click_raw_input(del_flansch), |ctx| {
            app.show_parameters_panel(ctx)
        });
        assert!(app.workspaces.parameters.last_error.is_some());
        assert_eq!(app.ctrl.undo_labels.len(), undo_before_del_ref);
        assert!(param_expr(&app, "Flansch_H").is_some());

        // Unused parameter 'Hilfs_Mass' deletes atomically & Undo/Redo restores/deletes it!
        let out_p4 = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx)
        });
        let del_hilfs = find_param_delete_rect(&out_p4, "Hilfs_Mass").center();
        let _ = ctx.run(click_raw_input(del_hilfs), |ctx| {
            app.show_parameters_panel(ctx)
        });
        assert!(param_expr(&app, "Hilfs_Mass").is_none());
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert_eq!(
            param_expr(&app, "Hilfs_Mass").as_deref(),
            Some("Flansch_D * 0.25")
        );
        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert!(param_expr(&app, "Hilfs_Mass").is_none());

        // 8. Broken equation binding rejected atomically (invalid field 'thickness_mm' on ExtrudeBoss #2
        //    and unknown-symbol equation); valid binding succeeds and reverses on Undo!
        let binds_before = app.ctrl.doc.parameter_bindings.len();
        let undo_before_bind = app.ctrl.undo_labels.len();
        app.tree_state.selected_feature = Some(2);
        app.workspaces.parameters.bind_field = "thickness_mm".into();
        app.workspaces.parameters.bind_expr = "Flansch_H".into();
        let out_b1 = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx)
        });
        let bind_pos = find_button_rect(&out_b1, "Binden").center();
        let _ = ctx.run(click_raw_input(bind_pos), |ctx| {
            app.show_parameters_panel(ctx)
        });
        assert!(app.workspaces.parameters.last_error.is_some());
        assert_eq!(app.ctrl.doc.parameter_bindings.len(), binds_before);
        assert_eq!(app.ctrl.undo_labels.len(), undo_before_bind);

        app.workspaces.parameters.bind_field = "depth_mm".into();
        app.workspaces.parameters.bind_expr = "Fehlende_Var * 2".into();
        let out_b2 = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx)
        });
        let bind_pos2 = find_button_rect(&out_b2, "Binden").center();
        let _ = ctx.run(click_raw_input(bind_pos2), |ctx| {
            app.show_parameters_panel(ctx)
        });
        assert!(app.workspaces.parameters.last_error.is_some());
        assert_eq!(app.ctrl.undo_labels.len(), undo_before_bind);

        app.workspaces.parameters.bind_field = "depth_mm".into();
        app.workspaces.parameters.bind_expr = "Flansch_H + 0".into();
        let out_b3 = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_parameters_panel(ctx)
        });
        let bind_pos3 = find_button_rect(&out_b3, "Binden").center();
        let _ = ctx.run(click_raw_input(bind_pos3), |ctx| {
            app.show_parameters_panel(ctx)
        });
        assert!(app.workspaces.parameters.last_error.is_none());
        assert_eq!(app.ctrl.undo_labels.len(), undo_before_bind + 1);
        assert!(app
            .ctrl
            .doc
            .parameter_bindings
            .iter()
            .any(|b| b.feature_id == 2 && b.field == "depth_mm" && b.expr == "Flansch_H + 0"));
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!(app
            .ctrl
            .doc
            .parameter_bindings
            .iter()
            .any(|b| b.feature_id == 2 && b.field == "depth_mm" && b.expr == "Flansch_H"));
    }

    #[test]
    fn p2_fem_stale_safety_all_drift_causes_overlay_clear_and_job_generation_race_guard() {
        use crate::workspaces::fem::FemDriftCause;
        use crate::workspaces::optimize::EvidencePolicyChoice;
        use hainbuch_core::evidence::{EvidenceStatus, NODE_STRUCTURAL_FEM};

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::sample_hainbuch_flange());
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app.workspaces.optimize.workholding_req.operating_rpm =
            hainbuch_core::engineering::Rpm(100.0);

        let base_cfg = hainbuch_core::fem::FemConfig {
            grid_resolution: 6,
            fixed_side: hainbuch_core::fem::BoundarySide::BottomY,
            load_side: hainbuch_core::fem::BoundarySide::TopY,
            force_n: [4000.0, -6000.0, 2000.0],
            material: app.ctrl.doc.material,
            mesher: hainbuch_core::fem::FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        app.workspaces.fem.fem_cfg = base_cfg.clone();

        // Solve 18 mm bound FEM (Job A, generation 1) and deliver cleanly
        app.fem_job_generation = 1;
        let (_, id_18) = app.live_fem_identity().expect("live id 18");
        let snap_18 = app.ctrl.capture_fem_snapshot().expect("snap 18");
        let fem_18 = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap_18,
            &base_cfg,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("fem 18");
        assert!(app.deliver_fem_analysis_result(
            1,
            Some(id_18.clone()),
            base_cfg.clone(),
            fem_18.clone()
        ));
        assert!(app.workspaces.fem.freshness.is_current_verified());
        assert!(app.workspaces.fem.show_3d_heatmap);
        assert!(app
            .workspaces
            .fem
            .is_overlay_fresh_for_viewport(app.ctrl.mesh_revision));
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                .map(|n| n.status),
            Some(EvidenceStatus::Valid)
        );

        // 1. Load-only edit WITHOUT remesh -> IMMEDIATELY Stale (LoadOrBoundaryCondition), overlay cleared!
        app.workspaces.fem.fem_cfg.force_n[0] = 6500.0;
        let out_load = ctx.run(egui::RawInput::default(), |ctx| app.show_fem_panel(ctx));
        let texts_load: Vec<String> = collect_painted_texts(&out_load)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(app
            .workspaces
            .fem
            .freshness
            .has_cause(FemDriftCause::LoadOrBoundaryCondition));
        assert!(!app.workspaces.fem.show_3d_heatmap);
        assert!(app.workspaces.fem.cached_vertex_stress.is_none());
        assert!(!app
            .workspaces
            .fem
            .is_overlay_fresh_for_viewport(app.ctrl.mesh_revision));
        assert!(texts_load.iter().any(|t| t.contains("STALE / VERALTET")));
        assert!(!texts_load
            .iter()
            .any(|t| t.contains("AKTUELL & VERIFIZIERT")));
        // Sync evidence graph for mutated load -> NODE_STRUCTURAL_FEM Stale & release_allowed false!
        app.sync_fem_and_evidence_freshness();
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                .map(|n| n.status),
            Some(EvidenceStatus::Stale)
        );
        assert!(
            !app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .unwrap()
                .release_allowed
        );

        // Late Result A with current gen but mismatched live load config MUST be rejected!
        assert!(
            !app.deliver_fem_analysis_result(
                app.fem_job_generation,
                Some(id_18.clone()),
                base_cfg.clone(),
                fem_18.clone()
            ),
            "late FEM result with stale load/BC identity must be discarded"
        );
        assert!(app.workspaces.fem.freshness.is_stale());

        // Restore load & verify mesh-config-only edit WITHOUT remesh -> IMMEDIATELY Stale (MeshConfiguration)!
        app.workspaces.fem.fem_cfg = base_cfg.clone();
        app.sync_fem_and_evidence_freshness();
        assert!(app.workspaces.fem.freshness.is_current_verified());
        app.workspaces.fem.fem_cfg.grid_resolution = 8;
        app.sync_fem_and_evidence_freshness();
        assert!(app
            .workspaces
            .fem
            .freshness
            .has_cause(FemDriftCause::MeshConfiguration));
        assert!(!app.workspaces.fem.show_3d_heatmap);
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                .map(|n| n.status),
            Some(EvidenceStatus::Stale)
        );

        // Restore mesh config & verify material-only edit WITHOUT remesh -> IMMEDIATELY Stale (Material)!
        app.workspaces.fem.fem_cfg = base_cfg.clone();
        app.sync_fem_and_evidence_freshness();
        assert!(app.workspaces.fem.freshness.is_current_verified());
        app.ctrl.doc.material = hainbuch_core::MaterialKind::TitaniumTi6Al4V;
        app.handle_ribbon_action(&ctx, RibbonAction::MaterialChanged);
        assert!(app
            .workspaces
            .fem
            .freshness
            .has_cause(FemDriftCause::Material));
        assert!(!app.workspaces.fem.show_3d_heatmap);
        assert!(
            !app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .unwrap()
                .release_allowed
        );

        // Restore material & verify cancellation -> IMMEDIATELY Stale (Cancelled), bumps job_generation!
        app.ctrl.doc.material = hainbuch_core::MaterialKind::AlloySteel42CrMo4;
        app.handle_ribbon_action(&ctx, RibbonAction::MaterialChanged);
        assert!(app.workspaces.fem.freshness.is_current_verified());
        let gen_before_cancel = app.fem_job_generation;
        app.fem_job_generation = app.fem_job_generation.wrapping_add(1).max(1);
        app.workspaces.fem.mark_cancelled();
        app.sync_fem_and_evidence_freshness();
        assert!(app.fem_job_generation > gen_before_cancel);
        assert!(app
            .workspaces
            .fem
            .freshness
            .has_cause(FemDriftCause::Cancelled));
        assert!(!app.workspaces.fem.show_3d_heatmap);
        assert!(
            !app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .unwrap()
                .release_allowed
        );

        // 2. Explicit Late-Arrival Race Guard (Job A on 18 mm arrives AFTER edit 18 -> 20 & Job B on 20 mm!)
        assert!(app.apply_parameter_action(ParameterAction::CommitExpr {
            name: "Flansch_H".into(),
            new_expr: "20".into(),
        }));
        app.workspaces.fem.last_job_cancelled = false;
        app.fem_job_generation = 2;
        let (_, id_20) = app.live_fem_identity().expect("live id 20");
        assert_ne!(id_20.model_revision_sha256, id_18.model_revision_sha256);
        let snap_20 = app.ctrl.capture_fem_snapshot().expect("snap 20");
        let fem_20 = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap_20,
            &base_cfg,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("fem 20");
        let cert_20 = fem_20
            .integrity
            .as_ref()
            .expect("cert 20")
            .certificate_sha256
            .clone();
        assert!(app.deliver_fem_analysis_result(2, Some(id_20.clone()), base_cfg.clone(), fem_20));
        assert!(app.workspaces.fem.freshness.is_current_verified());

        // Deliver late Result A (gen = 1, id_18, fem_18) AFTER state B (gen = 2, 20 mm) is installed!
        assert!(
            !app.deliver_fem_analysis_result(1, Some(id_18), base_cfg, fem_18),
            "late Result A (gen 1) MUST NEVER overwrite Job B (gen 2) state"
        );
        assert_eq!(
            app.workspaces
                .fem
                .fem_out
                .as_ref()
                .and_then(|r| r.integrity.as_ref())
                .map(|c| c.certificate_sha256.as_str()),
            Some(cert_20.as_str()),
            "active FEM result must remain Job B (20 mm) untouched"
        );
        assert!(app.workspaces.fem.freshness.is_current_verified());
        assert!(app
            .workspaces
            .fem
            .last_discarded_stale_job_notice
            .as_deref()
            .is_some_and(|m| m.contains("verworfen")));
    }

    #[test]
    fn p3_full_manual_desktop_design_to_evidence_dn110_18mm_to_20mm_tet10_roundtrip() {
        use crate::workspaces::optimize::EvidencePolicyChoice;
        use hainbuch_core::evidence::{
            ContentHash, EvidenceStatus, ValidationLevel, ValidationPolicy, NODE_STRUCTURAL_FEM,
        };
        use hainbuch_core::fem::{BoundarySide, FemConfig, FemMesherKind, FemStatus};

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Startup"));

        // 1. Load built-in template copy `sample_hainbuch_flange()` via exact Desktop Ribbon path
        app.handle_ribbon_action(&ctx, RibbonAction::LoadSampleFlange);
        assert_eq!(app.ctrl.doc.name, "Hainbuch_Spannflansch_DN110");
        assert_eq!(app.ctrl.doc.features.len(), 10);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 18.0).abs() < 1e-9);
        assert!((app.ctrl.resolved_parameters["Verrundung_R"] - 1.0).abs() < 1e-9);
        let bbox_y_18 = app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1];
        assert!((bbox_y_18 - 46.0).abs() < 1e-3, "18 mm bbox_y={bbox_y_18}");
        // Verify equivalent geometric face roles on 18 mm (BottomY Y=0 mounting cap, TopY Y=46 hub cap)
        let has_bottom_18 = app
            .ctrl
            .mesh
            .faces
            .iter()
            .any(|f| f.is_planar && f.normal[1] < -0.95 && f.centroid[1].abs() < 0.5);
        let has_top_18 = app
            .ctrl
            .mesh
            .faces
            .iter()
            .any(|f| f.is_planar && f.normal[1] > 0.95 && (f.centroid[1] - 46.0).abs() < 0.5);
        assert!(
            has_bottom_18 && has_top_18,
            "18 mm BottomY/TopY caps must exist"
        );

        // Declared low-speed screening scenario (identical to core lab: 30 rpm, standard wall/TIR/solid workpiece)
        // & ConceptDesign policy so unmodified single-keyway flange can prove release_allowed: true -> false -> true,
        // while IndustrialRelease remains strictly blocked with VALIDATION_LEVEL_TOO_LOW as negative control!
        let set_screening_scenario = |a: &mut HainbuchCadApp| {
            a.workspaces.optimize.workholding_req.operating_rpm =
                hainbuch_core::engineering::Rpm(30.0);
            a.workspaces.optimize.workholding_req.max_runout_um = 18.0;
            a.workspaces.optimize.workholding_req.min_wall_thickness_mm =
                hainbuch_core::engineering::LengthMm(2.0);
            a.workspaces.optimize.workholding_req.workpiece_id =
                hainbuch_core::engineering::LengthMm(0.0);
            a.workspaces.optimize.workholding_req.delta_temp_k =
                hainbuch_core::engineering::TemperatureDeltaK(15.0);
            a.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        };
        set_screening_scenario(&mut app);

        // 2. Configure & run live conformal Tet10 FEM on 18 mm (HAINBUCH_REQUIRE_GMSH=1)
        let declared_cfg = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [4000.0, -6000.0, 2000.0],
            material: app.ctrl.doc.material,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            ..Default::default()
        };
        app.workspaces.fem.fem_cfg = declared_cfg.clone();
        app.fem_job_generation = 1;
        let (_, id_18) = app.live_fem_identity().expect("live id 18");
        let snap_18 = app.ctrl.capture_fem_snapshot().expect("snap 18");
        let fem_18 = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap_18,
            &declared_cfg,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("live Tet10 FEM 18 mm");
        assert_eq!(fem_18.status, FemStatus::Valid);
        assert!(app.deliver_fem_analysis_result(
            1,
            Some(id_18.clone()),
            declared_cfg.clone(),
            fem_18.clone()
        ));

        let cert_18 = fem_18.integrity.as_ref().expect("v3 cert 18");
        let t10_18 = cert_18
            .tet10_jacobian_cert
            .as_ref()
            .expect("Tet10 Bernstein cert 18");
        assert!(t10_18.all_certified_positive());
        assert_eq!(t10_18.certified_inverted_elements, 0);
        assert_eq!(t10_18.inconclusive_elements, 0);
        assert!(t10_18.min_bernstein_lb > 0.0);

        let eg_18 = app
            .workspaces
            .optimize
            .evidence_graph
            .as_ref()
            .expect("evidence graph 18");
        let h18 = eg_18.model_hash.clone();
        let node_18 = eg_18
            .nodes
            .get(NODE_STRUCTURAL_FEM)
            .expect("NODE_STRUCTURAL_FEM 18");
        assert_eq!(node_18.status, EvidenceStatus::Valid);
        assert_eq!(node_18.validation, ValidationLevel::NumericalSimulation);
        let dec_18 = app
            .workspaces
            .optimize
            .release_decision
            .as_ref()
            .expect("concept decision 18");
        assert!(
            dec_18.release_allowed,
            "18 mm concept_design release must be allowed; verdict={:?} violations={:?} limiting={:?}",
            eg_18.overall_verdict,
            dec_18.policy_report.violations,
            eg_18.limiting_factors
        );
        // Negative control: IndustrialRelease MUST stay blocked with VALIDATION_LEVEL_TOO_LOW!
        let ind_18 = eg_18.evaluate_release(&ValidationPolicy::industrial_release());
        assert!(!ind_18.release_allowed);
        assert!(ind_18
            .policy_report
            .violations
            .iter()
            .any(|v| v.code == "VALIDATION_LEVEL_TOO_LOW"));
        assert!(app.workspaces.fem.show_3d_heatmap);
        assert!(app
            .workspaces
            .fem
            .is_overlay_fresh_for_viewport(app.ctrl.mesh_revision));

        // Verify ui_fem and ui_optimize_lab render Bernstein cert, hashes, NumericalSimulation notice
        let out_fem_18 = ctx.run(egui::RawInput::default(), |ctx| app.show_fem_panel(ctx));
        let fem_texts_18: Vec<String> = collect_painted_texts(&out_fem_18)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(fem_texts_18
            .iter()
            .any(|t| t.contains("AKTUELL & VERIFIZIERT")));
        assert!(fem_texts_18
            .iter()
            .any(|t| t.contains("Tet10 Bernstein-Zertifikat")));
        assert!(fem_texts_18
            .iter()
            .any(|t| t.contains("ValidationLevel::NumericalSimulation")));
        assert!(!fem_texts_18.iter().any(|t| t.contains("STALE / VERALTET")));

        let vol_18 = app.ctrl.mass_props.volume_mm3;
        let mass_kg_18 = app.ctrl.mass_grams / 1000.0;
        eprintln!(
            "[CYCLE11_DESKTOP_18MM] model_hash={} brep={} bc={} vol_mesh={} cert={} vol_mm3={:.3} mass_kg={:.5} bbox_y={:.3} elems={} nodes={} dofs={} bernstein={}/{}/{} min_lb={:.4e} max_disp_mm={:.6} max_vm_mpa={:.3} min_sf={:.3} force_eq={:.3e} moment_eq={:.3e} meshing_ms={:.1} solve_ms={:.1} elapsed_ms={:.1}",
            &h18.0[..12],
            &cert_18.brep_solid_sha256[..12],
            &cert_18.bc_provenance_sha256[..12],
            &cert_18.volume_mesh_sha256.as_deref().unwrap_or("-")[..12],
            &cert_18.certificate_sha256[..12],
            vol_18,
            mass_kg_18,
            bbox_y_18,
            fem_18.num_elements,
            fem_18.num_nodes,
            fem_18.num_dofs,
            t10_18.certified_positive_elements,
            t10_18.certified_inverted_elements,
            t10_18.inconclusive_elements,
            t10_18.min_bernstein_lb,
            fem_18.max_displacement_mm,
            fem_18.max_von_mises_mpa,
            fem_18.min_safety_factor,
            fem_18.equilibrium_error_rel,
            fem_18.moment_equilibrium_error_rel,
            fem_18.meshing_ms,
            fem_18.solve_ms,
            fem_18.elapsed_ms,
        );

        // 3. Open CenterMode::Parameters & drive REAL multi-frame egui typing Flansch_H: 18 -> 20 + Enter!
        app.center_mode = CenterMode::Parameters;
        let (during_typing, _) =
            drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &["2", "0"], "enter");
        assert_eq!(during_typing, vec!["18".to_string(), "18".to_string()]);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 20.0).abs() < 1e-9);
        let bbox_y_20 = app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1];
        assert!((bbox_y_20 - 48.0).abs() < 1e-3, "20 mm bbox_y={bbox_y_20}");
        // Verify equivalent geometric face roles on 20 mm (BottomY Y=0 mounting cap, TopY Y=48 hub cap)
        let has_bottom_20 = app
            .ctrl
            .mesh
            .faces
            .iter()
            .any(|f| f.is_planar && f.normal[1] < -0.95 && f.centroid[1].abs() < 0.5);
        let has_top_20 = app
            .ctrl
            .mesh
            .faces
            .iter()
            .any(|f| f.is_planar && f.normal[1] > 0.95 && (f.centroid[1] - 48.0).abs() < 0.5);
        assert!(
            has_bottom_20 && has_top_20,
            "20 mm BottomY/TopY caps must exist"
        );

        // IMMEDIATELY STALE in BOTH ui_fem and ui_optimize_lab, 3D stress overlay disabled, release_allowed == false!
        assert!(app.workspaces.fem.freshness.is_stale());
        assert!(!app.workspaces.fem.show_3d_heatmap);
        assert!(app.workspaces.fem.cached_vertex_stress.is_none());
        assert!(!app
            .workspaces
            .fem
            .is_overlay_fresh_for_viewport(app.ctrl.mesh_revision));
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                .map(|n| n.status),
            Some(EvidenceStatus::Stale)
        );
        assert!(
            !app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .unwrap()
                .release_allowed
        );
        assert!(
            !app.workspaces
                .optimize
                .release_decision
                .as_ref()
                .unwrap()
                .release_allowed
        );

        let out_fem_stale = ctx.run(egui::RawInput::default(), |ctx| app.show_fem_panel(ctx));
        let fem_stale_texts: Vec<String> = collect_painted_texts(&out_fem_stale)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(fem_stale_texts
            .iter()
            .any(|t| t.contains("STALE / VERALTET")));
        assert!(!fem_stale_texts
            .iter()
            .any(|t| t.contains("AKTUELL & VERIFIZIERT")));
        assert!(!fem_stale_texts
            .iter()
            .any(|t| t.contains("Pre-Solve dokumentgebunden (aktuell)")));

        let out_opt_stale = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_optimize_panel(ctx)
        });
        let opt_stale_texts: Vec<String> = collect_painted_texts(&out_opt_stale)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(opt_stale_texts
            .iter()
            .any(|t| t.contains("STALE / VERALTET")));

        // 4. Fresh live Tet10 FEM on 20 mm under IDENTICAL declared load-case/material/mesh config
        app.fem_job_generation = 2;
        let (_, id_20) = app.live_fem_identity().expect("live id 20");
        let snap_20 = app.ctrl.capture_fem_snapshot().expect("snap 20");
        let fem_20 = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap_20,
            &declared_cfg,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("live Tet10 FEM 20 mm");
        assert_eq!(fem_20.status, FemStatus::Valid);
        assert!(app.deliver_fem_analysis_result(
            2,
            Some(id_20.clone()),
            declared_cfg.clone(),
            fem_20.clone()
        ));

        let cert_20 = fem_20.integrity.as_ref().expect("v3 cert 20");
        let t10_20 = cert_20
            .tet10_jacobian_cert
            .as_ref()
            .expect("Tet10 Bernstein cert 20");
        assert!(t10_20.all_certified_positive());
        assert_eq!(t10_20.certified_inverted_elements, 0);
        assert_eq!(t10_20.inconclusive_elements, 0);

        let eg_20 = app
            .workspaces
            .optimize
            .evidence_graph
            .as_ref()
            .expect("evidence graph 20");
        let h20 = eg_20.model_hash.clone();
        assert_ne!(h20, h18, "20 mm model hash must differ from 18 mm");
        assert_ne!(cert_20.brep_solid_sha256, cert_18.brep_solid_sha256);
        assert_eq!(
            eg_20.nodes.get(NODE_STRUCTURAL_FEM).map(|n| n.status),
            Some(EvidenceStatus::Valid)
        );
        assert!(
            app.workspaces
                .optimize
                .release_decision
                .as_ref()
                .expect("concept decision 20")
                .release_allowed
        );
        let ind_20 = eg_20.evaluate_release(&ValidationPolicy::industrial_release());
        assert!(!ind_20.release_allowed);
        assert!(ind_20
            .policy_report
            .violations
            .iter()
            .any(|v| v.code == "VALIDATION_LEVEL_TOO_LOW"));
        assert!(app.workspaces.fem.show_3d_heatmap);

        let vol_20 = app.ctrl.mass_props.volume_mm3;
        let mass_kg_20 = app.ctrl.mass_grams / 1000.0;
        assert!(mass_kg_20 > mass_kg_18);
        eprintln!(
            "[CYCLE11_DESKTOP_20MM] model_hash={} brep={} bc={} vol_mesh={} cert={} vol_mm3={:.3} mass_kg={:.5} bbox_y={:.3} elems={} nodes={} dofs={} bernstein={}/{}/{} min_lb={:.4e} max_disp_mm={:.6} max_vm_mpa={:.3} min_sf={:.3} force_eq={:.3e} moment_eq={:.3e} meshing_ms={:.1} solve_ms={:.1} elapsed_ms={:.1}",
            &h20.0[..12],
            &cert_20.brep_solid_sha256[..12],
            &cert_20.bc_provenance_sha256[..12],
            &cert_20.volume_mesh_sha256.as_deref().unwrap_or("-")[..12],
            &cert_20.certificate_sha256[..12],
            vol_20,
            mass_kg_20,
            bbox_y_20,
            fem_20.num_elements,
            fem_20.num_nodes,
            fem_20.num_dofs,
            t10_20.certified_positive_elements,
            t10_20.certified_inverted_elements,
            t10_20.inconclusive_elements,
            t10_20.min_bernstein_lb,
            fem_20.max_displacement_mm,
            fem_20.max_von_mises_mpa,
            fem_20.min_safety_factor,
            fem_20.equilibrium_error_rel,
            fem_20.moment_equilibrium_error_rel,
            fem_20.meshing_ms,
            fem_20.solve_ms,
            fem_20.elapsed_ms,
        );

        // 5a. Cold Save & Reopen .hcad (20 mm) + Zero Self-Invalidation + Tamper Negatives!
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_cycle11_desktop_e2e_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");
        let hcad_path = tmp.join("dn110_20mm.hcad");
        let hcproj_path = tmp.join("dn110_20mm.hcproj");

        let doc_hash_before_save = ContentHash::from_json(&app.ctrl.doc);
        app.save_hcad_to_path(&hcad_path).expect("save hcad");
        app.save_hcproj_to_path(&hcproj_path).expect("save hcproj");

        // Reopen .hcad in a fresh app instance (switch away / cold reopen!)
        let mut app_hcad = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Empty"));
        set_screening_scenario(&mut app_hcad);
        app_hcad.open_part_or_project_path(&hcad_path);
        assert_eq!(
            ContentHash::from_json(&app_hcad.ctrl.doc),
            doc_hash_before_save,
            "reopened .hcad ContentHash must match pre-save (doc={}, toast={})",
            app_hcad.ctrl.doc.name,
            app_hcad.status_toast
        );
        assert!(app_hcad.workspaces.fem.freshness.is_current_verified());
        let eg_hcad = app_hcad
            .workspaces
            .optimize
            .evidence_graph
            .as_ref()
            .expect("restored hcad evidence graph");
        assert_eq!(eg_hcad.model_hash, h20);
        assert!(eg_hcad.verify_certificate_integrity());
        assert_eq!(
            eg_hcad.nodes.get(NODE_STRUCTURAL_FEM).map(|n| n.status),
            Some(EvidenceStatus::Valid)
        );
        assert!(
            app_hcad
                .workspaces
                .optimize
                .release_decision
                .as_ref()
                .unwrap()
                .release_allowed
        );

        // Tamper .hcad geometry on disk ("Flansch_H": "20" -> "21") WITHOUT perturbing envelope floats
        // -> envelope stays intact, and reopened model MUST fail closed to Stale!
        let tampered_geom_path = tmp.join("dn110_tampered_geom.hcad");
        let raw_hcad = std::fs::read_to_string(&hcad_path).expect("read hcad");
        let env_pos = raw_hcad
            .find("\"hainbuch_evidence_envelope\"")
            .expect("envelope key in saved .hcad");
        let (doc_part, env_part) = raw_hcad.split_at(env_pos);
        let tampered_doc_part = doc_part.replacen("\"expr\": \"20\"", "\"expr\": \"21\"", 1);
        assert_ne!(
            tampered_doc_part, doc_part,
            "Flansch_H expr must be mutated in saved .hcad prefix"
        );
        std::fs::write(
            &tampered_geom_path,
            format!("{tampered_doc_part}{env_part}"),
        )
        .expect("write tampered geom hcad");
        let mut app_tamper = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Empty"));
        set_screening_scenario(&mut app_tamper);
        app_tamper.open_part_or_project_path(&tampered_geom_path);
        assert_eq!(
            app_tamper
                .workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                .map(|n| n.status),
            Some(EvidenceStatus::Stale),
            "tampered .hcad geometry on disk MUST flip NODE_STRUCTURAL_FEM to Stale (toast={})",
            app_tamper.status_toast
        );
        assert!(
            !app_tamper
                .workspaces
                .optimize
                .release_decision
                .as_ref()
                .unwrap()
                .release_allowed
        );
        assert!(!app_tamper.workspaces.fem.show_3d_heatmap);

        // Tamper 1 byte of envelope SHA inside .hcad -> MUST reject fail-closed on open!
        let tampered_env_path = tmp.join("dn110_tampered_env.hcad");
        let env_sha_key = "\"envelope_sha256\"";
        let sha_pos = raw_hcad
            .rfind(env_sha_key)
            .expect("envelope_sha256 in saved .hcad");
        let mut tampered_env_bytes = raw_hcad.as_bytes().to_vec();
        let flip_idx = (sha_pos + env_sha_key.len() + 6).min(tampered_env_bytes.len() - 1);
        tampered_env_bytes[flip_idx] = if tampered_env_bytes[flip_idx] == b'0' {
            b'1'
        } else {
            b'0'
        };
        std::fs::write(&tampered_env_path, &tampered_env_bytes).expect("write tampered env hcad");
        let mut app_tamper_env =
            HainbuchCadApp::new_headless_for_test(PartDocument::empty("Untouched"));
        app_tamper_env.open_part_or_project_path(&tampered_env_path);
        assert_eq!(app_tamper_env.ctrl.doc.name, "Untouched");
        assert!(app_tamper_env
            .status_toast
            .contains("Oeffnen fehlgeschlagen"));

        // 5b. Cold Reopen .hcproj -> restores H20 Valid AND archived H18 ledger entry (Stale)!
        let mut app_hcproj = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Empty"));
        set_screening_scenario(&mut app_hcproj);
        app_hcproj.open_part_or_project_path(&hcproj_path);
        assert!(app_hcproj.workspaces.fem.freshness.is_current_verified());
        let eg_proj = app_hcproj
            .workspaces
            .optimize
            .evidence_graph
            .as_ref()
            .expect("restored hcproj evidence graph");
        assert_eq!(eg_proj.model_hash, h20);
        assert!(eg_proj.verify_certificate_integrity());
        assert_eq!(
            eg_proj.nodes.get(NODE_STRUCTURAL_FEM).map(|n| n.status),
            Some(EvidenceStatus::Valid)
        );
        assert!(
            app_hcproj
                .workspaces
                .optimize
                .release_decision
                .as_ref()
                .unwrap()
                .release_allowed
        );
        let proj_revs = eg_proj.structural_fem_ledger_statuses();
        assert_eq!(
            proj_revs.len(),
            2,
            "hcproj ledger must preserve both H18 & H20"
        );
        assert!(proj_revs
            .iter()
            .any(|r| r.key.model_hash == h20 && r.is_active && r.status == EvidenceStatus::Valid));
        assert!(proj_revs
            .iter()
            .any(|r| r.key.model_hash == h18 && !r.is_active && r.status == EvidenceStatus::Stale));

        // Tamper 1 byte inside .hcproj ZIP `evidence.json` -> MUST fail closed with IntegrityOrOpenError!
        let tampered_hcproj_path = tmp.join("dn110_tampered_ev.hcproj");
        let part_bytes = serde_json::to_vec_pretty(&app.ctrl.doc).expect("part bytes");
        let env_orig = app.active_evidence_envelope().expect("active envelope");
        let mut ev_bytes = env_orig.to_json_vec().expect("envelope json bytes");
        let ev_orig_sha = hainbuch_core::drawing::sha256_hex(&ev_bytes);
        let ev_needle = b"Hainbuch_Spannflansch_DN110";
        let ev_pos = ev_bytes
            .windows(ev_needle.len())
            .position(|w| w == ev_needle)
            .expect("part name in evidence.json");
        ev_bytes[ev_pos] = b'X';
        let mut tamper_inv = std::collections::BTreeMap::new();
        tamper_inv.insert(
            "parts/Hainbuch_Spannflansch_DN110.hcad".to_string(),
            hainbuch_core::drawing::sha256_hex(&part_bytes),
        );
        tamper_inv.insert(
            hainbuch_core::evidence::HCPROJ_EVIDENCE_ENTRY_PATH.to_string(),
            ev_orig_sha,
        );
        let tamper_manifest = hainbuch_core::project::ProjectManifest {
            schema_version: hainbuch_core::project::PROJECT_PACKAGE_VERSION,
            project_name: app.ctrl.doc.name.clone(),
            created_utc_epoch_s: 1_700_000_000,
            active_part_entry: "parts/Hainbuch_Spannflansch_DN110.hcad".into(),
            drawing_entry: None,
            assembly_entry: None,
            sha256_inventory: tamper_inv,
        };
        let tamper_manifest_json =
            serde_json::to_vec_pretty(&tamper_manifest).expect("manifest json");
        let tampered_zip = build_minimal_store_zip_for_test(&[
            ("manifest.json", &tamper_manifest_json),
            ("parts/Hainbuch_Spannflansch_DN110.hcad", &part_bytes),
            (
                hainbuch_core::evidence::HCPROJ_EVIDENCE_ENTRY_PATH,
                &ev_bytes,
            ),
        ]);
        std::fs::write(&tampered_hcproj_path, &tampered_zip).expect("write tampered hcproj");
        let mut app_tamper_proj =
            HainbuchCadApp::new_headless_for_test(PartDocument::empty("UntouchedProj"));
        app_tamper_proj.open_part_or_project_path(&tampered_hcproj_path);
        assert_eq!(app_tamper_proj.ctrl.doc.name, "UntouchedProj");
        assert_eq!(
            app_tamper_proj.project_open_notice.as_ref().map(|n| n.kind),
            Some(ProjectOpenNoticeKind::IntegrityOrOpenError),
            "1-byte tamper in .hcproj evidence.json must fail closed with IntegrityOrOpenError (toast={})",
            app_tamper_proj.status_toast
        );

        // 5c. Undo (20 -> 18 mm) restores ONLY H18 as current/Valid (H20 marked Stale);
        //     Redo (18 -> 20 mm) restores ONLY H20 as current/Valid (H18 marked Stale)!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 18.0).abs() < 1e-9);
        assert!(
            ((app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1]) - 46.0).abs()
                < 1e-3
        );
        assert!(app.workspaces.fem.freshness.is_current_verified());
        assert!(app.workspaces.fem.show_3d_heatmap);
        assert_eq!(
            app.workspaces
                .fem
                .fem_out
                .as_ref()
                .and_then(|r| r.integrity.as_ref())
                .and_then(|c| c.volume_mesh_sha256.as_deref()),
            cert_18.volume_mesh_sha256.as_deref(),
            "Undo to 18 mm must restore exact H18 FEM artifact"
        );
        let eg_undo = app.workspaces.optimize.evidence_graph.as_ref().unwrap();
        assert_eq!(eg_undo.model_hash, h18);
        assert_eq!(
            eg_undo.nodes.get(NODE_STRUCTURAL_FEM).map(|n| n.status),
            Some(EvidenceStatus::Valid)
        );
        assert!(
            app.workspaces
                .optimize
                .release_decision
                .as_ref()
                .unwrap()
                .release_allowed
        );
        let revs_undo = eg_undo.structural_fem_ledger_statuses();
        assert!(revs_undo
            .iter()
            .any(|r| r.key.model_hash == h18 && r.is_active && r.status == EvidenceStatus::Valid));
        assert!(revs_undo
            .iter()
            .any(|r| r.key.model_hash == h20 && !r.is_active && r.status == EvidenceStatus::Stale));

        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 20.0).abs() < 1e-9);
        assert!(
            ((app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1]) - 48.0).abs()
                < 1e-3
        );
        assert!(app.workspaces.fem.freshness.is_current_verified());
        assert!(app.workspaces.fem.show_3d_heatmap);
        assert_eq!(
            app.workspaces
                .fem
                .fem_out
                .as_ref()
                .and_then(|r| r.integrity.as_ref())
                .and_then(|c| c.volume_mesh_sha256.as_deref()),
            cert_20.volume_mesh_sha256.as_deref(),
            "Redo to 20 mm must restore exact H20 FEM artifact"
        );
        let eg_redo = app.workspaces.optimize.evidence_graph.as_ref().unwrap();
        assert_eq!(eg_redo.model_hash, h20);
        assert_eq!(
            eg_redo.nodes.get(NODE_STRUCTURAL_FEM).map(|n| n.status),
            Some(EvidenceStatus::Valid)
        );
        assert!(
            app.workspaces
                .optimize
                .release_decision
                .as_ref()
                .unwrap()
                .release_allowed
        );
        let revs_redo = eg_redo.structural_fem_ledger_statuses();
        assert!(revs_redo
            .iter()
            .any(|r| r.key.model_hash == h20 && r.is_active && r.status == EvidenceStatus::Valid));
        assert!(revs_redo
            .iter()
            .any(|r| r.key.model_hash == h18 && !r.is_active && r.status == EvidenceStatus::Stale));

        let _ = std::fs::remove_dir_all(&tmp);
    }

    fn extract_svg_text_elements(svg: &str) -> Vec<String> {
        let mut out = Vec::new();
        let mut rest = svg;
        while let Some(start) = rest.find("<text") {
            let after_tag = &rest[start..];
            let Some(gt) = after_tag.find('>') else {
                break;
            };
            let content_start = &after_tag[gt + 1..];
            let Some(end) = content_start.find("</text>") else {
                break;
            };
            out.push(content_start[..end].trim().to_string());
            rest = &content_start[end + 7..];
        }
        out
    }

    fn extract_pdf_tj_strings(pdf_bytes: &[u8]) -> Vec<String> {
        let raw = String::from_utf8_lossy(pdf_bytes);
        let mut out = Vec::new();
        for line in raw.lines() {
            if !line.contains(") Tj") {
                continue;
            }
            let bytes = line.as_bytes();
            let mut i = 0usize;
            while i < bytes.len() {
                if bytes[i] == b'(' {
                    let mut depth = 1usize;
                    let mut j = i + 1;
                    let mut buf = String::new();
                    while j < bytes.len() && depth > 0 {
                        if bytes[j] == b'\\' && j + 1 < bytes.len() {
                            match bytes[j + 1] {
                                b'(' => buf.push('('),
                                b')' => buf.push(')'),
                                b'\\' => buf.push('\\'),
                                other => {
                                    buf.push('\\');
                                    buf.push(other as char);
                                }
                            }
                            j += 2;
                        } else if bytes[j] == b'(' {
                            depth += 1;
                            buf.push('(');
                            j += 1;
                        } else if bytes[j] == b')' {
                            depth -= 1;
                            if depth > 0 {
                                buf.push(')');
                            }
                            j += 1;
                        } else {
                            buf.push(bytes[j] as char);
                            j += 1;
                        }
                    }
                    if depth == 0 && line[j..].starts_with(" Tj") {
                        out.push(buf);
                    }
                    i = j;
                } else {
                    i += 1;
                }
            }
        }
        out
    }

    fn extract_dxf_text_values(dxf: &str) -> Vec<String> {
        let lines: Vec<&str> = dxf.lines().collect();
        let mut out = Vec::new();
        let mut i = 0usize;
        while i + 1 < lines.len() {
            if lines[i].trim() == "0" && lines[i + 1].trim() == "TEXT" {
                i += 2;
                while i + 1 < lines.len() {
                    let code = lines[i].trim();
                    let val = lines[i + 1].trim();
                    if code == "0" {
                        break;
                    }
                    if code == "1" {
                        out.push(val.to_string());
                    }
                    i += 2;
                }
            } else {
                i += 1;
            }
        }
        out
    }

    fn find_painted_text_rect_containing(out: &egui::FullOutput, needle: &str) -> egui::Rect {
        let texts = collect_painted_texts(out);
        texts
            .iter()
            .find(|(t, _)| t.contains(needle))
            .unwrap_or_else(|| {
                let sample: Vec<&str> = texts.iter().take(40).map(|(t, _)| t.as_str()).collect();
                panic!("painted text containing '{needle}' not found; sample={sample:?}")
            })
            .1
    }

    #[test]
    fn p1_drawing_stale_auto_update_off_and_on_frame_race_and_atomic_export() {
        use hainbuch_core::drawing::{
            AssociativeDimTarget, DatumTag, DrawingDriftCause, DrawingExportFormat,
            DrawingExportPolicy, GdtCallout, GdtSymbol, ManualDimension, ManualDimensionKind,
        };

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Startup"));
        app.handle_ribbon_action(&ctx, RibbonAction::LoadSampleFlange);
        assert_eq!(app.ctrl.doc.name, "Hainbuch_Spannflansch_DN110");
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 18.0).abs() < 1e-9);

        // Configure custom title, part number, revision, PMI, and 3D-associative Y bounding dimension
        app.workspaces.drawing.drawing_cfg.title = "DN110_Spannflansch_Test".into();
        app.workspaces.drawing.drawing_cfg.part_number = "HB-DN110-C12".into();
        app.workspaces.drawing.drawing_cfg.revision = "A".into();
        app.ctrl.doc.pmi_datums.push(DatumTag {
            letter: "A".into(),
            x_mm: 85.0,
            y_mm: 55.0,
            ..Default::default()
        });
        app.ctrl.doc.pmi_gdt.push(GdtCallout {
            symbol: GdtSymbol::Flatness,
            tolerance_mm: 0.02,
            datum: "A".into(),
            note: "Planflaeche_DN110".into(),
            ..Default::default()
        });
        app.workspaces
            .drawing
            .drawing_cfg
            .manual_dimensions
            .push(ManualDimension {
                id: 1,
                kind: ManualDimensionKind::Linear,
                x1_mm: 40.0,
                y1_mm: 60.0,
                x2_mm: 100.0,
                y2_mm: 60.0,
                text_x_mm: 70.0,
                text_y_mm: 52.0,
                value_text: "0.0".into(),
                tolerance_fit: String::new(),
                tnp_face_key: None,
                associative: Some(AssociativeDimTarget::BboxSpan {
                    view_name: "front".into(),
                    axis: "Y".into(),
                }),
                orphaned: false,
            });
        app.sync_pmi_from_part_to_drawing();

        let tmp =
            std::env::temp_dir().join(format!("hainbuch_cycle12_p1_drw_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");

        // 1. Initial Drawing frame on 18 mm -> 46.0 mm associative output
        app.center_mode = CenterMode::Drawing;
        let out_18 = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        let texts_18: Vec<String> = collect_painted_texts(&out_18)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            texts_18.iter().any(|t| t.contains("AKTUELL & ASSOZIATIV")),
            "18 mm fresh drawing must show green AKTUELL & ASSOZIATIV pill"
        );
        assert!(
            !texts_18
                .iter()
                .any(|t| t.contains("VERALTETER ENTWURF / STALE")),
            "18 mm fresh drawing must not show stale banner"
        );
        assert!(app
            .workspaces
            .drawing
            .last_freshness
            .as_ref()
            .is_some_and(|f| f.is_exportable_regular));

        // Export & parse baseline 18 mm SVG, PDF, DXF
        let svg_18_path = tmp.join("dn110_18mm.svg");
        let pdf_18_path = tmp.join("dn110_18mm.pdf");
        let dxf_18_path = tmp.join("dn110_18mm.dxf");
        let rec_svg_18 = app
            .export_drawing_to_path(
                DrawingExportFormat::Svg,
                DrawingExportPolicy::CurrentOnly,
                false,
                &svg_18_path,
            )
            .expect("export 18 mm svg");
        let rec_pdf_18 = app
            .export_drawing_to_path(
                DrawingExportFormat::Pdf,
                DrawingExportPolicy::CurrentOnly,
                false,
                &pdf_18_path,
            )
            .expect("export 18 mm pdf");
        let rec_dxf_18 = app
            .export_drawing_to_path(
                DrawingExportFormat::Dxf,
                DrawingExportPolicy::CurrentOnly,
                false,
                &dxf_18_path,
            )
            .expect("export 18 mm dxf");
        let svg_18_texts =
            extract_svg_text_elements(&std::fs::read_to_string(&svg_18_path).expect("read svg18"));
        let pdf_18_texts =
            extract_pdf_tj_strings(&std::fs::read(&pdf_18_path).expect("read pdf18"));
        let dxf_18_texts =
            extract_dxf_text_values(&std::fs::read_to_string(&dxf_18_path).expect("read dxf18"));
        assert!(svg_18_texts.iter().any(|t| t == "(46.0) (REF)"));
        assert!(svg_18_texts.iter().any(|t| t == "46.00"));
        assert!(!svg_18_texts.iter().any(|t| t == "(48.0) (REF)"));
        assert!(pdf_18_texts.iter().any(|t| t == "(46.0) (REF)"));
        assert!(pdf_18_texts.iter().any(|t| t == "46.00"));
        assert!(dxf_18_texts.iter().any(|t| t == "(46.0) (REF)"));
        assert!(dxf_18_texts.iter().any(|t| t == "46.00"));
        eprintln!(
            "[CYCLE12_P1_18MM] svg={}B({}) pdf={}B({}) dxf={}B({})",
            rec_svg_18.bytes_written,
            &rec_svg_18.sha256[..12],
            rec_pdf_18.bytes_written,
            &rec_pdf_18.sha256[..12],
            rec_dxf_18.bytes_written,
            &rec_dxf_18.sha256[..12],
        );

        // 2. Turn Auto-Update 3D OFF via REAL egui click on the checkbox!
        let out_before_cb = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        let auto_cb_rect = find_painted_text_rect_containing(&out_before_cb, "Auto-Update 3D");
        let _ = ctx.run(click_raw_input(auto_cb_rect.center()), |ctx| {
            app.show_drawing_panel(ctx);
        });
        assert!(
            !app.workspaces.drawing.auto_update_3d,
            "clicking 'Auto-Update 3D' checkbox must toggle auto_update_3d to false"
        );

        // 3. Switch to Parameters & edit Flansch_H: 18 -> 20 mm (48 mm) via REAL multi-frame egui input!
        app.center_mode = CenterMode::Parameters;
        let (during_typing, _) =
            drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &["2", "0"], "enter");
        assert_eq!(during_typing, vec!["18".to_string(), "18".to_string()]);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 20.0).abs() < 1e-9);
        let bbox_y_20 = app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1];
        assert!((bbox_y_20 - 48.0).abs() < 1e-3);

        // 4. Switch back to Drawing -> old 46 mm deferred preview MUST stay intact & unmistakably STALE!
        app.center_mode = CenterMode::Drawing;
        let out_stale = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        let texts_stale: Vec<String> = collect_painted_texts(&out_stale)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            texts_stale
                .iter()
                .any(|t| t.contains("VERALTETER ENTWURF / STALE — NICHT EXPORTBEREIT")),
            "stale deferred drawing must render prominent VERALTETER ENTWURF / STALE banner"
        );
        assert!(
            texts_stale
                .iter()
                .any(|t| t.contains("Jetzt aktualisieren (HLR)")),
            "stale banner must offer prominent 'Jetzt aktualisieren (HLR)' button"
        );
        assert!(
            texts_stale
                .iter()
                .any(|t| t.contains("VERALTETER ENTWURF / STALE DRAFT")),
            "2D canvas must paint unmistakable stale watermark badge"
        );
        assert!(
            !texts_stale
                .iter()
                .any(|t| t.contains("AKTUELL & ASSOZIATIV")),
            "stale drawing must NEVER display green AKTUELL badge"
        );
        let cached_svg_stale = &app
            .workspaces
            .drawing
            .drawing_out
            .as_ref()
            .expect("deferred 46 mm preview preserved")
            .svg;
        assert!(
            cached_svg_stale.contains("(46.0) (REF)") && !cached_svg_stale.contains("(48.0) (REF)"),
            "deferred preview with Auto-Update OFF must remain old 46 mm preview until updated"
        );
        let stale_rep = app
            .workspaces
            .drawing
            .last_freshness
            .as_ref()
            .expect("stale freshness report");
        assert!(!stale_rep.is_current && !stale_rep.is_exportable_regular);
        assert!(stale_rep
            .causes
            .contains(&DrawingDriftCause::ModelGeometryChanged));
        assert!(stale_rep.causes.contains(&DrawingDriftCause::BrepChanged));

        // 5. Regular SVG/PDF/DXF export MUST be BLOCKED fail-closed BEFORE touching disk!
        for fmt in [
            DrawingExportFormat::Svg,
            DrawingExportFormat::Pdf,
            DrawingExportFormat::Dxf,
        ] {
            let blocked_new = tmp.join(format!("blocked_new.{}", fmt.extension()));
            let blocked_sentinel = tmp.join(format!("blocked_sentinel.{}", fmt.extension()));
            let sentinel_bytes = b"EXISTING_SENTINEL_MUST_STAY_UNTOUCHED_12345";
            std::fs::write(&blocked_sentinel, sentinel_bytes).expect("write sentinel");

            assert!(
                app.export_drawing_to_path(
                    fmt,
                    DrawingExportPolicy::CurrentOnly,
                    false,
                    &blocked_new
                )
                .is_err(),
                "regular {:?} export must fail closed when stale",
                fmt
            );
            assert!(
                !blocked_new.exists(),
                "blocked regular {:?} export must NOT create target file",
                fmt
            );
            assert!(
                app.export_drawing_to_path(
                    fmt,
                    DrawingExportPolicy::CurrentOnly,
                    false,
                    &blocked_sentinel
                )
                .is_err(),
                "regular {:?} export over sentinel must fail closed",
                fmt
            );
            assert_eq!(
                std::fs::read(&blocked_sentinel).expect("read sentinel"),
                sentinel_bytes,
                "existing sentinel file must remain byte-identical on blocked export"
            );
        }

        // 6. Explicit Stale-Draft Opt-In export writes unmistakable watermarked drafts for SVG/PDF/DXF
        for fmt in [
            DrawingExportFormat::Svg,
            DrawingExportFormat::Pdf,
            DrawingExportFormat::Dxf,
        ] {
            let draft_path = tmp.join(format!("explicit_stale_draft.{}", fmt.extension()));
            let rec = app
                .export_drawing_to_path(
                    fmt,
                    DrawingExportPolicy::ExplicitStaleDraft,
                    false,
                    &draft_path,
                )
                .expect("explicit stale draft export");
            assert!(rec.is_stale_draft);
            let raw_bytes = std::fs::read(&draft_path).expect("read stale draft");
            let raw_lossy = String::from_utf8_lossy(&raw_bytes);
            assert!(
                raw_lossy.contains("VERALTETER ENTWURF / STALE DRAFT"),
                "{:?} stale draft must carry unmistakable watermark banner",
                fmt
            );
        }

        // 7. Update Title & Revision, then run atomic Update-and-Export (`auto_regen_if_stale = true`)
        //    + manual `"Ableiten (HLR)"` click + export & independently parse SVG, PDF, and DXF!
        app.workspaces.drawing.drawing_cfg.title = "DN110_Spannflansch_20mm".into();
        app.workspaces.drawing.drawing_cfg.revision = "B".into();
        let svg_20_path = tmp.join("dn110_20mm.svg");
        let rec_svg_20 = app
            .export_drawing_to_path(
                DrawingExportFormat::Svg,
                DrawingExportPolicy::CurrentOnly,
                true,
                &svg_20_path,
            )
            .expect("atomic update-and-export svg 20 mm");
        assert!(!rec_svg_20.is_stale_draft);
        assert!(app
            .workspaces
            .drawing
            .last_freshness
            .as_ref()
            .is_some_and(|f| f.is_exportable_regular));

        // Also exercise manual `"Ableiten (HLR)"` click after changing part_number with Auto-Update OFF
        app.workspaces.drawing.drawing_cfg.part_number = "HB-DN110-C12-R20".into();
        app.sync_drawing_freshness();
        assert!(app
            .workspaces
            .drawing
            .last_freshness
            .as_ref()
            .is_some_and(|f| !f.is_exportable_regular));
        let out_before_hlr = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        let hlr_btn_rect = find_button_rect(&out_before_hlr, "Ableiten (HLR)");
        let _ = ctx.run(click_raw_input(hlr_btn_rect.center()), |ctx| {
            app.show_drawing_panel(ctx);
        });
        assert!(app
            .workspaces
            .drawing
            .last_freshness
            .as_ref()
            .is_some_and(|f| f.is_exportable_regular));

        // Re-export SVG, PDF, DXF for final 20 mm Rev B state & independently parse all 3 files
        let rec_svg_20 = app
            .export_drawing_to_path(
                DrawingExportFormat::Svg,
                DrawingExportPolicy::CurrentOnly,
                false,
                &svg_20_path,
            )
            .expect("export 20 mm svg");
        let pdf_20_path = tmp.join("dn110_20mm.pdf");
        let rec_pdf_20 = app
            .export_drawing_to_path(
                DrawingExportFormat::Pdf,
                DrawingExportPolicy::CurrentOnly,
                false,
                &pdf_20_path,
            )
            .expect("export 20 mm pdf");
        let dxf_20_path = tmp.join("dn110_20mm.dxf");
        let rec_dxf_20 = app
            .export_drawing_to_path(
                DrawingExportFormat::Dxf,
                DrawingExportPolicy::CurrentOnly,
                false,
                &dxf_20_path,
            )
            .expect("export 20 mm dxf");
        let live_id_20 = app.live_drawing_identity().expect("live id 20");
        let short_id_20 = live_id_20.short_id();

        let svg_20_raw = std::fs::read_to_string(&svg_20_path).expect("read svg 20");
        let svg_20_texts = extract_svg_text_elements(&svg_20_raw);
        assert!(svg_20_texts.iter().any(|t| t == "(48.0) (REF)"));
        assert!(svg_20_texts.iter().any(|t| t == "48.00"));
        assert!(!svg_20_texts.iter().any(|t| t == "(46.0) (REF)"));
        assert!(!svg_20_texts.iter().any(|t| t == "46.00"));
        assert!(svg_20_texts
            .iter()
            .any(|t| t.contains("DN110_Spannflansch_20mm")));
        assert!(svg_20_texts.iter().any(|t| t.contains("Rev.: B")));
        assert!(svg_20_texts.iter().any(|t| t.contains("HB-DN110-C12-R20")));
        assert!(svg_20_texts.iter().any(|t| t == "A"));
        assert!(svg_20_texts.iter().any(|t| t.contains("0.020")));
        assert!(svg_20_texts
            .iter()
            .any(|t| t.contains(&format!("ID:{short_id_20}")) && t.contains("BREP:")));
        assert!(!svg_20_raw.contains("STALE DRAFT"));

        let pdf_20_bytes = std::fs::read(&pdf_20_path).expect("read pdf 20");
        let pdf_20_texts = extract_pdf_tj_strings(&pdf_20_bytes);
        assert!(pdf_20_bytes.starts_with(b"%PDF-1.4"));
        assert!(pdf_20_texts.iter().any(|t| t == "(48.0) (REF)"));
        assert!(pdf_20_texts.iter().any(|t| t == "48.00"));
        assert!(!pdf_20_texts.iter().any(|t| t == "(46.0) (REF)"));
        assert!(!pdf_20_texts.iter().any(|t| t == "46.00"));
        assert!(pdf_20_texts
            .iter()
            .any(|t| t.contains("DN110_Spannflansch_20mm")));
        assert!(pdf_20_texts.iter().any(|t| t.contains("Rev: B")));
        assert!(pdf_20_texts.iter().any(|t| t.contains("HB-DN110-C12-R20")));
        assert!(pdf_20_texts.iter().any(|t| t.contains("0.020")));
        assert!(pdf_20_texts
            .iter()
            .any(|t| t.contains(&format!("ID:{short_id_20}")) && t.contains("BREP:")));
        assert!(!pdf_20_texts.iter().any(|t| t.contains("STALE DRAFT")));

        let dxf_20_raw = std::fs::read_to_string(&dxf_20_path).expect("read dxf 20");
        let dxf_20_texts = extract_dxf_text_values(&dxf_20_raw);
        assert!(dxf_20_raw.contains("$ACADVER"));
        assert!(dxf_20_texts.iter().any(|t| t == "(48.0) (REF)"));
        assert!(dxf_20_texts.iter().any(|t| t == "48.00"));
        assert!(!dxf_20_texts.iter().any(|t| t == "(46.0) (REF)"));
        assert!(!dxf_20_texts.iter().any(|t| t == "46.00"));
        assert!(dxf_20_texts
            .iter()
            .any(|t| t.contains("DN110_Spannflansch_20mm")));
        assert!(dxf_20_texts.iter().any(|t| t.contains("Rev: B")));
        assert!(dxf_20_texts.iter().any(|t| t.contains("HB-DN110-C12-R20")));
        assert!(dxf_20_texts.iter().any(|t| t == "A"));
        assert!(dxf_20_texts.iter().any(|t| t.contains("0.020")));
        assert!(dxf_20_texts
            .iter()
            .any(|t| t.contains(&format!("ID:{short_id_20}")) && t.contains("BREP:")));
        assert!(!dxf_20_raw.contains("STALE DRAFT"));

        eprintln!(
            "[CYCLE12_P1_20MM] id={} svg={}B({}) pdf={}B({}) dxf={}B({})",
            short_id_20,
            rec_svg_20.bytes_written,
            &rec_svg_20.sha256[..12],
            rec_pdf_20.bytes_written,
            &rec_pdf_20.sha256[..12],
            rec_dxf_20.bytes_written,
            &rec_dxf_20.sha256[..12],
        );

        // 8. Auto-Update 3D ON first-frame export (ZERO frame-order stale leak! Bug 1B fixed!)
        let out_cur = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        let auto_cb_rect2 = find_painted_text_rect_containing(&out_cur, "Auto-Update 3D");
        let _ = ctx.run(click_raw_input(auto_cb_rect2.center()), |ctx| {
            app.show_drawing_panel(ctx);
        });
        assert!(app.workspaces.drawing.auto_update_3d);

        app.center_mode = CenterMode::Parameters;
        let _ = drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &["2", "2"], "enter");
        assert!(
            ((app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1]) - 50.0).abs()
                < 1e-3
        );

        // First frame back on Drawing MUST regenerate BEFORE Row 1 export buttons!
        app.center_mode = CenterMode::Drawing;
        let out_first_frame = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        let texts_ff: Vec<String> = collect_painted_texts(&out_first_frame)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(texts_ff.iter().any(|t| t.contains("AKTUELL & ASSOZIATIV")));
        let svg_22_path = tmp.join("dn110_22mm_first_frame.svg");
        let _ = app
            .export_drawing_to_path(
                DrawingExportFormat::Svg,
                DrawingExportPolicy::CurrentOnly,
                false,
                &svg_22_path,
            )
            .expect("first-frame export with Auto-Update ON must succeed with fresh 50 mm drawing");
        let svg_22_texts =
            extract_svg_text_elements(&std::fs::read_to_string(&svg_22_path).expect("read svg 22"));
        assert!(svg_22_texts.iter().any(|t| t == "(50.0) (REF)"));
        assert!(svg_22_texts.iter().any(|t| t == "50.00"));
        assert!(!svg_22_texts.iter().any(|t| t == "(48.0) (REF)"));

        // 9. Write-failure safety (Bug 1C fixed!): directory target & unwritable dir fail cleanly
        //    with inline error + toast and NEVER corrupt an existing destination file!
        let dir_target = tmp.join("dir_as_file");
        std::fs::create_dir_all(&dir_target).expect("create dir target");
        let err_dir = app.export_drawing_to_path(
            DrawingExportFormat::Svg,
            DrawingExportPolicy::CurrentOnly,
            false,
            &dir_target,
        );
        assert!(
            err_dir.is_err(),
            "exporting to a directory path must return Err"
        );
        assert!(app.status_toast.contains("fehlgeschlagen"));
        assert!(app.workspaces.drawing.last_export_error.is_some());

        let missing_parent_target = tmp.join("does_not_exist_dir").join("out.pdf");
        assert!(app
            .export_drawing_to_path(
                DrawingExportFormat::Pdf,
                DrawingExportPolicy::CurrentOnly,
                false,
                &missing_parent_target,
            )
            .is_err());

        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let ro_dir = tmp.join("readonly_dir");
            std::fs::create_dir_all(&ro_dir).expect("create ro_dir");
            let ro_existing = ro_dir.join("existing.dxf");
            let orig_bytes = b"EXISTING_READONLY_DXF_SENTINEL_999";
            std::fs::write(&ro_existing, orig_bytes).expect("write ro sentinel");
            std::fs::set_permissions(&ro_dir, std::fs::Permissions::from_mode(0o555))
                .expect("chmod 0555");
            let ro_res = app.export_drawing_to_path(
                DrawingExportFormat::Dxf,
                DrawingExportPolicy::CurrentOnly,
                false,
                &ro_existing,
            );
            std::fs::set_permissions(&ro_dir, std::fs::Permissions::from_mode(0o755))
                .expect("restore chmod 0755");
            assert!(
                ro_res.is_err(),
                "export into read-only directory must return Err"
            );
            assert_eq!(
                std::fs::read(&ro_existing).expect("read ro sentinel"),
                orig_bytes,
                "existing file must stay byte-identical on write failure"
            );
            // Verify inline error banner paints on screen
            let out_err = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
            let err_texts: Vec<String> = collect_painted_texts(&out_err)
                .into_iter()
                .map(|(t, _)| t)
                .collect();
            assert!(err_texts.iter().any(|t| t.contains("Export-Fehler:")));
        }

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn p2_drawing_hlr_async_race_identity_and_generation_guard() {
        use hainbuch_core::drawing::{
            generate_drawing_with_tnp, DatumTag, DrawingOutput, SheetSize,
        };

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Startup"));
        app.handle_ribbon_action(&ctx, RibbonAction::LoadSampleFlange);
        app.workspaces.drawing.drawing_cfg.title = "JobA_Title".into();
        app.workspaces.drawing.drawing_cfg.revision = "A".into();
        app.workspaces.drawing.drawing_cfg.sheet_size = SheetSize::A4Landscape;
        app.sync_drawing_freshness();

        let doc_name_a = app.ctrl.doc.name.clone();
        let mesh_rev_a = app.ctrl.mesh_revision;
        let gen_a = app.drawing_job_generation;
        let id_a = app.live_drawing_identity().expect("live id A");
        let output_a: DrawingOutput = generate_drawing_with_tnp(
            &app.ctrl.doc,
            app.ctrl.solid.as_ref().expect("solid A"),
            &app.ctrl.mesh,
            &app.ctrl.mass_props,
            app.ctrl.mass_grams,
            &app.workspaces.drawing.drawing_cfg,
            Some(&app.ctrl.tnp_registry),
        );

        // (a) Mutate ONLY drawing_cfg (title/rev/sheet/PMI) — IDENTICAL doc_name & IDENTICAL mesh_revision!
        app.workspaces.drawing.drawing_cfg.title = "JobB_Title".into();
        app.workspaces.drawing.drawing_cfg.revision = "B".into();
        app.workspaces.drawing.drawing_cfg.sheet_size = SheetSize::A3Landscape;
        app.ctrl.doc.pmi_datums.push(DatumTag {
            letter: "B".into(),
            x_mm: 70.0,
            y_mm: 45.0,
            ..Default::default()
        });
        app.sync_drawing_freshness();

        assert_eq!(app.ctrl.doc.name, doc_name_a);
        assert_eq!(app.ctrl.mesh_revision, mesh_rev_a);
        assert!(
            app.drawing_job_generation > gen_a,
            "drawing_cfg/PMI change must bump drawing_job_generation"
        );
        let gen_b = app.drawing_job_generation;
        let id_b = app.live_drawing_identity().expect("live id B");
        assert_ne!(id_a, id_b);

        // Install valid State B
        let output_b = generate_drawing_with_tnp(
            &app.ctrl.doc,
            app.ctrl.solid.as_ref().expect("solid B"),
            &app.ctrl.mesh,
            &app.ctrl.mass_props,
            app.ctrl.mass_grams,
            &app.workspaces.drawing.drawing_cfg,
            Some(&app.ctrl.tnp_registry),
        );
        assert!(app.deliver_drawing_generation_result(
            doc_name_a.clone(),
            mesh_rev_a,
            gen_b,
            id_b.clone(),
            output_b,
        ));
        assert_eq!(
            app.workspaces
                .drawing
                .drawing_out
                .as_ref()
                .map(|d| (d.config.title.as_str(), d.config.revision.as_str())),
            Some(("JobB_Title", "B"))
        );

        // Late Result A with old gen_a (same doc_name & mesh_revision!) MUST be rejected!
        assert!(
            !app.deliver_drawing_generation_result(
                doc_name_a.clone(),
                mesh_rev_a,
                gen_a,
                id_a.clone(),
                output_a.clone(),
            ),
            "late Result A (old generation) MUST NOT overwrite State B"
        );
        // Even adversarially with current gen_b, mismatched captured_identity id_a MUST be rejected!
        assert!(
            !app.deliver_drawing_generation_result(
                doc_name_a.clone(),
                mesh_rev_a,
                gen_b,
                id_a.clone(),
                output_a.clone(),
            ),
            "late Result A (same gen, stale DrawingStateIdentity) MUST NOT overwrite State B"
        );
        assert_eq!(
            app.workspaces
                .drawing
                .drawing_out
                .as_ref()
                .map(|d| (d.config.title.as_str(), d.config.revision.as_str())),
            Some(("JobB_Title", "B")),
            "State B must remain completely untouched after rejecting late Result A"
        );
        assert!(app
            .workspaces
            .drawing
            .last_discarded_stale_job_notice
            .as_deref()
            .is_some_and(|m| m.contains("verworfen")));

        // (b) Real async HLR job submitted on 18 mm -> model edit Flansch_H: 18 -> 20 mm cancels/supersedes it!
        let gen_async_18 = app
            .submit_async_drawing_hlr()
            .expect("submit async HLR on 18 mm");
        let id_async_18 = app.live_drawing_identity().expect("live id async 18");
        assert!(app.worker.is_busy());

        app.center_mode = CenterMode::Parameters;
        let _ = drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &["2", "0"], "enter");
        assert!(
            app.drawing_job_generation > gen_async_18,
            "model edit 18 -> 20 mm must bump drawing_job_generation"
        );
        assert!(
            app.in_flight_drawing_job.is_none(),
            "superseded in-flight drawing job must be cleared/cancelled on geometry edit"
        );
        assert!(
            !app.deliver_drawing_generation_result(
                doc_name_a.clone(),
                mesh_rev_a,
                gen_async_18,
                id_async_18,
                output_a.clone(),
            ),
            "late 18 mm HLR result after 20 mm edit must be rejected"
        );

        // (c) Real async HLR Job B on current 20 mm model completes & is accepted cleanly!
        let gen_async_20 = app
            .submit_async_drawing_hlr()
            .expect("submit async HLR on 20 mm");
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        let mut delivered = false;
        while std::time::Instant::now() < deadline {
            if let Some(BackgroundResult::DrawingGeneration {
                doc_name,
                mesh_revision,
                job_generation,
                captured_identity,
                output,
            }) = app.worker.poll_result()
            {
                assert_eq!(job_generation, gen_async_20);
                delivered = app.deliver_drawing_generation_result(
                    doc_name,
                    mesh_revision,
                    job_generation,
                    captured_identity,
                    *output,
                );
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(15));
        }
        assert!(
            delivered,
            "matching current 20 mm async HLR job must be accepted"
        );
        let drw_20 = app
            .workspaces
            .drawing
            .drawing_out
            .as_ref()
            .expect("accepted 20 mm drawing");
        assert!(drw_20.svg.contains("(48.0) (REF)"));
        assert_eq!(drw_20.config.title, "JobB_Title");
        assert_eq!(drw_20.config.revision, "B");
        assert!(app
            .workspaces
            .drawing
            .last_freshness
            .as_ref()
            .is_some_and(|f| f.is_current && f.is_exportable_regular));

        // (d) Late Result from previous document after file/template switch MUST be rejected!
        let saved_gen_20 = app.drawing_job_generation;
        let saved_id_20 = app.live_drawing_identity().expect("saved id 20");
        let saved_out_20 = drw_20.clone();
        app.handle_ribbon_action(&ctx, RibbonAction::NewEmptyPart);
        assert!(app.drawing_job_generation > saved_gen_20);
        assert!(
            !app.deliver_drawing_generation_result(
                doc_name_a,
                app.ctrl.mesh_revision,
                saved_gen_20,
                saved_id_20,
                saved_out_20,
            ),
            "late HLR result from previous document after file switch MUST be rejected"
        );
        assert!(app.workspaces.drawing.drawing_out.is_none());
    }

    #[test]
    fn p3_drawing_signoff_undo_redo_save_reopen_lifecycle() {
        use hainbuch_core::drawing::{
            DatumTag, DrawingExportFormat, DrawingExportPolicy, GdtCallout, GdtSymbol,
        };

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Startup"));
        app.handle_ribbon_action(&ctx, RibbonAction::LoadSampleFlange);
        app.workspaces.drawing.drawing_cfg.title = "DN110_Freigabe_Test".into();
        app.workspaces.drawing.drawing_cfg.part_number = "HB-110-SIGNOFF".into();
        app.workspaces.drawing.drawing_cfg.revision = "A".into();
        app.ctrl.doc.pmi_datums.push(DatumTag {
            letter: "A".into(),
            x_mm: 85.0,
            y_mm: 55.0,
            ..Default::default()
        });
        app.ctrl.doc.pmi_gdt.push(GdtCallout {
            symbol: GdtSymbol::Flatness,
            tolerance_mm: 0.015,
            datum: "A".into(),
            note: "Auflage".into(),
            ..Default::default()
        });
        app.sync_pmi_from_part_to_drawing();

        // 1. No-op frames on Drawing panel: ZERO undo entries, ZERO mesh_revision bumps
        app.center_mode = CenterMode::Drawing;
        let undo_before = app.ctrl.undo_labels.len();
        let rev_before = app.ctrl.mesh_revision;
        let _ = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        let out_noop = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        assert_eq!(app.ctrl.undo_labels.len(), undo_before);
        assert_eq!(app.ctrl.mesh_revision, rev_before);

        // 2. Grant manufacturing signoff on 18 mm Rev A via REAL egui button click
        app.workspaces.drawing.drw_checklist.dimensions_verified = true;
        app.workspaces.drawing.drw_checklist.tolerances_verified = true;
        app.workspaces.drawing.drw_checklist.material_verified = true;
        app.workspaces.drawing.drw_approver = "Dr. M. Pruefer".into();
        app.workspaces.drawing.drw_date_iso = "2026-12-27".into();
        let approve_btn = find_button_rect(&out_noop, "Fertigungsfreigabe erteilen");
        let _ = ctx.run(click_raw_input(approve_btn.center()), |ctx| {
            app.show_drawing_panel(ctx);
        });
        let out_approved = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        let texts_approved: Vec<String> = collect_painted_texts(&out_approved)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert_eq!(
            app.workspaces.drawing.drawing_cfg.title, "DN110_Freigabe_Test",
            "signoff click must preserve custom title (Bug 1E fixed)"
        );
        let id_18_a = app.live_drawing_identity().expect("live id 18 A");
        assert!(app
            .workspaces
            .drawing
            .drawing_cfg
            .is_approved_for_identity(&id_18_a));
        assert!(app
            .workspaces
            .drawing
            .drawing_out
            .as_ref()
            .is_some_and(|d| d.approval_valid));
        assert!(texts_approved
            .iter()
            .any(|t| t.contains("FREIGEGEBEN (Rev. A")));

        // 3. Config / Revision / PMI edits IMMEDIATELY invalidate signoff!
        app.workspaces.drawing.drawing_cfg.title = "DN110_Geaendert".into();
        let id_title_edit = app.live_drawing_identity().expect("id title edit");
        assert!(!app
            .workspaces
            .drawing
            .drawing_cfg
            .is_approved_for_identity(&id_title_edit));
        app.workspaces.drawing.drawing_cfg.title = "DN110_Freigabe_Test".into();

        app.workspaces.drawing.drawing_cfg.revision = "B".into();
        let id_rev_edit = app.live_drawing_identity().expect("id rev edit");
        assert!(!app
            .workspaces
            .drawing
            .drawing_cfg
            .is_approved_for_identity(&id_rev_edit));
        app.workspaces.drawing.drawing_cfg.revision = "A".into();

        app.ctrl.push_undo_labeled("PMI Test Edit");
        app.ctrl.doc.pmi_datums.push(DatumTag {
            letter: "C".into(),
            x_mm: 60.0,
            y_mm: 50.0,
            ..Default::default()
        });
        app.sync_pmi_from_part_to_drawing();
        let id_pmi_edit = app.live_drawing_identity().expect("id pmi edit");
        assert!(!app
            .workspaces
            .drawing
            .drawing_cfg
            .is_approved_for_identity(&id_pmi_edit));
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        let id_pmi_undone = app.live_drawing_identity().expect("id pmi undone");
        assert!(app
            .workspaces
            .drawing
            .drawing_cfg
            .is_approved_for_identity(&id_pmi_undone));

        // 4. Auto-Update OFF + Geometry Edit Flansch_H: 18 -> 20 mm -> IMMEDIATELY invalidates signoff!
        app.workspaces.drawing.auto_update_3d = false;
        app.center_mode = CenterMode::Parameters;
        let _ = drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &["2", "0"], "enter");
        assert!(
            ((app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1]) - 48.0).abs()
                < 1e-3
        );

        app.center_mode = CenterMode::Drawing;
        let out_invalid = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        let texts_invalid: Vec<String> = collect_painted_texts(&out_invalid)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        let id_20_a = app.live_drawing_identity().expect("id 20 A");
        assert!(!app
            .workspaces
            .drawing
            .drawing_cfg
            .is_approved_for_identity(&id_20_a));
        assert!(
            texts_invalid.iter().any(|t| t.contains("UNGUELTIG:")),
            "edited 20 mm model must visibly paint UNGUELTIG signoff invalidation"
        );
        assert!(texts_invalid
            .iter()
            .any(|t| t.contains("VERALTETER ENTWURF / STALE")));

        // 5. Undo (20 -> 18 mm): restores 18 mm geometry & original 18 mm Rev A signoff validity!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 18.0).abs() < 1e-9);
        let id_18_restored = app.live_drawing_identity().expect("id 18 restored");
        assert!(app
            .workspaces
            .drawing
            .drawing_cfg
            .is_approved_for_identity(&id_18_restored));

        // 6. Redo (18 -> 20 mm): restores 20 mm geometry & invalidates 18 mm approval again!
        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 20.0).abs() < 1e-9);
        let id_20_redo = app.live_drawing_identity().expect("id 20 redo");
        assert!(!app
            .workspaces
            .drawing
            .drawing_cfg
            .is_approved_for_identity(&id_20_redo));

        // Turn Auto-Update ON, bump revision to "B", approve 20 mm Rev B via UI click
        app.workspaces.drawing.auto_update_3d = true;
        app.workspaces.drawing.drawing_cfg.revision = "B".into();
        let out_20_pre = ctx.run(egui::RawInput::default(), |ctx| app.show_drawing_panel(ctx));
        let approve_btn_20 = find_button_rect(&out_20_pre, "Fertigungsfreigabe erteilen");
        let _ = ctx.run(click_raw_input(approve_btn_20.center()), |ctx| {
            app.show_drawing_panel(ctx);
        });
        let id_20_b = app.live_drawing_identity().expect("id 20 B");
        assert!(app
            .workspaces
            .drawing
            .drawing_cfg
            .is_approved_for_identity(&id_20_b));
        assert!(app
            .workspaces
            .drawing
            .drawing_out
            .as_ref()
            .is_some_and(|d| d.approval_valid && d.svg.contains("(48.0) (REF)")));

        // 7. Cold Save & Reopen `.hcproj` and `.hcad` preserving drawing config, PMI, signoff & 48 mm output
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_cycle12_p3_lifecycle_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");
        let hcproj_path = tmp.join("dn110_20mm_revB.hcproj");
        let hcad_path = tmp.join("dn110_20mm_revB.hcad");

        app.save_hcproj_to_path(&hcproj_path).expect("save hcproj");
        app.save_hcad_to_path(&hcad_path).expect("save hcad");

        // Cold reopen .hcproj
        let mut app_proj = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Empty"));
        app_proj.open_part_or_project_path(&hcproj_path);
        assert!((app_proj.ctrl.resolved_parameters["Flansch_H"] - 20.0).abs() < 1e-9);
        assert_eq!(
            app_proj.workspaces.drawing.drawing_cfg.title,
            "DN110_Freigabe_Test"
        );
        assert_eq!(
            app_proj.workspaces.drawing.drawing_cfg.part_number,
            "HB-110-SIGNOFF"
        );
        assert_eq!(app_proj.workspaces.drawing.drawing_cfg.revision, "B");
        assert_eq!(app_proj.ctrl.doc.pmi_datums.len(), 1);
        assert_eq!(app_proj.ctrl.doc.pmi_gdt.len(), 1);
        let id_proj_reopened = app_proj
            .live_drawing_identity()
            .expect("reopened hcproj id");
        assert!(
            app_proj
                .workspaces
                .drawing
                .drawing_cfg
                .is_approved_for_identity(&id_proj_reopened),
            "cold-reopened .hcproj must preserve valid SHA-256 signoff for 20 mm Rev B"
        );
        app_proj.center_mode = CenterMode::Drawing;
        let out_proj = ctx.run(egui::RawInput::default(), |ctx| {
            app_proj.show_drawing_panel(ctx)
        });
        let texts_proj: Vec<String> = collect_painted_texts(&out_proj)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(texts_proj
            .iter()
            .any(|t| t.contains("AKTUELL & ASSOZIATIV")));
        assert!(texts_proj.iter().any(|t| t.contains("FREIGEGEBEN (Rev. B")));
        let proj_svg = tmp.join("reopened_hcproj.svg");
        app_proj
            .export_drawing_to_path(
                DrawingExportFormat::Svg,
                DrawingExportPolicy::CurrentOnly,
                false,
                &proj_svg,
            )
            .expect("export reopened hcproj svg");
        let proj_svg_texts =
            extract_svg_text_elements(&std::fs::read_to_string(&proj_svg).expect("read proj svg"));
        assert!(proj_svg_texts.iter().any(|t| t == "(48.0) (REF)"));
        assert!(proj_svg_texts
            .iter()
            .any(|t| t.contains("DN110_Freigabe_Test")));
        assert!(proj_svg_texts.iter().any(|t| t.contains("Rev.: B")));

        // Cold reopen .hcad
        let mut app_hcad = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Empty"));
        app_hcad.open_part_or_project_path(&hcad_path);
        assert!((app_hcad.ctrl.resolved_parameters["Flansch_H"] - 20.0).abs() < 1e-9);
        assert_eq!(app_hcad.ctrl.doc.pmi_datums.len(), 1);
        assert_eq!(app_hcad.ctrl.doc.pmi_gdt.len(), 1);
        assert_eq!(app_hcad.workspaces.drawing.drawing_cfg.datum_tags.len(), 1);
        assert_eq!(
            app_hcad.workspaces.drawing.drawing_cfg.gdt_callouts.len(),
            1
        );
        app_hcad.center_mode = CenterMode::Drawing;
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            app_hcad.show_drawing_panel(ctx)
        });
        let hcad_svg = tmp.join("reopened_hcad.svg");
        app_hcad
            .export_drawing_to_path(
                DrawingExportFormat::Svg,
                DrawingExportPolicy::CurrentOnly,
                false,
                &hcad_svg,
            )
            .expect("export reopened hcad svg");
        let hcad_svg_texts =
            extract_svg_text_elements(&std::fs::read_to_string(&hcad_svg).expect("read hcad svg"));
        assert!(hcad_svg_texts.iter().any(|t| t == "(48.0) (REF)"));
        assert!(hcad_svg_texts.iter().any(|t| t.contains("0.015")));

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn c13_p3_fem_file_switch_same_geometry_different_load_case_defense_in_depth_voxel() {
        use crate::workspaces::fem::FemDriftCause;
        use crate::workspaces::optimize::EvidencePolicyChoice;
        use hainbuch_core::evidence::{EvidenceStatus, NODE_STRUCTURAL_FEM};
        use hainbuch_core::fem::{BoundarySide, FemConfig, FemMesherKind, FemStatus};

        let ctx = egui::Context::default();
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_cycle13_p3_fem_switch_voxel_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");
        let case_a_path = tmp.join("case_a.hcad");
        let case_b_path = tmp.join("case_b.hcad");

        let cfg_a = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [4000.0, -6000.0, 2000.0],
            material: hainbuch_core::MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let cfg_b = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [9000.0, -3000.0, 1000.0],
            material: hainbuch_core::MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };

        // 1. Stage two .hcad files with bit-identical geometry/mesh and distinct sealed load cases A vs B
        let base_doc = PartDocument::sample_hainbuch_flange();

        let mut app_stage_a = HainbuchCadApp::new_headless_for_test(base_doc.clone());
        app_stage_a.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app_stage_a.workspaces.fem.fem_cfg = cfg_a.clone();
        app_stage_a.fem_job_generation = 1;
        let (_, id_a_stage) = app_stage_a.live_fem_identity().expect("stage id A");
        let snap_a = app_stage_a.ctrl.capture_fem_snapshot().expect("snap A");
        let fem_a = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap_a,
            &cfg_a,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("solve voxel A");
        assert_eq!(fem_a.status, FemStatus::Valid);
        let cert_a = fem_a
            .integrity
            .as_ref()
            .expect("cert A")
            .certificate_sha256
            .clone();
        assert!(app_stage_a.deliver_fem_analysis_result(
            1,
            Some(id_a_stage),
            cfg_a.clone(),
            fem_a.clone()
        ));
        app_stage_a
            .save_hcad_to_path(&case_a_path)
            .expect("save case_a.hcad");

        let mut app_stage_b = HainbuchCadApp::new_headless_for_test(base_doc);
        app_stage_b.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app_stage_b.workspaces.fem.fem_cfg = cfg_b.clone();
        app_stage_b.fem_job_generation = 1;
        let (_, id_b_stage) = app_stage_b.live_fem_identity().expect("stage id B");
        let snap_b = app_stage_b.ctrl.capture_fem_snapshot().expect("snap B");
        let fem_b = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap_b,
            &cfg_b,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("solve voxel B");
        assert_eq!(fem_b.status, FemStatus::Valid);
        let cert_b = fem_b
            .integrity
            .as_ref()
            .expect("cert B")
            .certificate_sha256
            .clone();
        assert_ne!(
            cert_a, cert_b,
            "Load Cases A and B must have distinct certs"
        );
        assert!(app_stage_b.deliver_fem_analysis_result(
            1,
            Some(id_b_stage),
            cfg_b.clone(),
            fem_b.clone()
        ));
        app_stage_b
            .save_hcad_to_path(&case_b_path)
            .expect("save case_b.hcad");

        // 2. Open File A, record identity & generation, then switch to File B via open_part_or_project_path
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Empty"));
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app.open_part_or_project_path(&case_a_path);
        assert!(app.workspaces.fem.freshness.is_current_verified());
        assert_eq!(app.workspaces.fem.fem_cfg.force_n, cfg_a.force_n);
        let gen_a = app.fem_job_generation;
        let (_, id_a) = app.live_fem_identity().expect("live id A");

        app.open_part_or_project_path(&case_b_path);
        let gen_b = app.fem_job_generation;
        assert!(
            gen_b > gen_a,
            "file switch A -> B must strictly bump fem_job_generation ({gen_b} > {gen_a})"
        );
        assert!(app.in_flight_fem_job.is_none());
        assert!(app.workspaces.fem.freshness.is_current_verified());
        assert!(app.workspaces.fem.show_3d_heatmap);
        let stress_b_before: Vec<f32> = app
            .workspaces
            .fem
            .cached_vertex_stress
            .as_ref()
            .expect("cached vertex stress B")
            .to_vec();
        assert!(!stress_b_before.is_empty());

        let (bind_b, id_b) = app.live_fem_identity().expect("live id B");
        assert_eq!(
            id_b.model_revision_sha256, id_a.model_revision_sha256,
            "bit-identical geometry must share model_revision_sha256"
        );
        assert_eq!(
            id_b.brep_solid_sha256, id_a.brep_solid_sha256,
            "bit-identical geometry must share brep_solid_sha256"
        );
        assert_eq!(
            id_b.geometry_sha256, id_a.geometry_sha256,
            "bit-identical geometry must share geometry_sha256"
        );
        assert_ne!(
            id_b.load_bc_only_sha256, id_a.load_bc_only_sha256,
            "distinct load cases must differ in load_bc_only_sha256"
        );
        assert_ne!(
            id_b.bc_and_mesh_config_sha256, id_a.bc_and_mesh_config_sha256,
            "distinct load cases must differ in bc_and_mesh_config_sha256"
        );

        let assert_state_b_intact = |a: &HainbuchCadApp, context: &str| {
            assert_eq!(
                a.workspaces
                    .fem
                    .fem_out
                    .as_ref()
                    .and_then(|r| r.integrity.as_ref())
                    .map(|c| c.certificate_sha256.as_str()),
                Some(cert_b.as_str()),
                "{context}: fem_out must remain cert_b"
            );
            assert!(
                a.workspaces.fem.freshness.is_current_verified(),
                "{context}: freshness must remain CurrentVerified"
            );
            assert!(
                a.workspaces.fem.show_3d_heatmap,
                "{context}: 3D stress heatmap must remain active"
            );
            assert_eq!(
                a.workspaces
                    .fem
                    .cached_vertex_stress
                    .as_ref()
                    .map(|v| v.as_slice()),
                Some(stress_b_before.as_slice()),
                "{context}: cached_vertex_stress must remain exact Result B"
            );
            assert_eq!(
                a.workspaces.fem.solved_cfg.as_ref().map(|c| c.force_n),
                Some(cfg_b.force_n),
                "{context}: solved_cfg must remain Load Case B"
            );
            let eg = a
                .workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .expect("evidence graph B intact");
            assert_eq!(
                eg.nodes.get(NODE_STRUCTURAL_FEM).map(|n| n.status),
                Some(EvidenceStatus::Valid),
                "{context}: NODE_STRUCTURAL_FEM must remain Valid"
            );
            assert!(
                eg.verify_certificate_integrity(),
                "{context}: evidence graph certificate integrity must remain valid"
            );
            assert_eq!(
                eg.structural_fem_ledger_statuses()
                    .into_iter()
                    .find(|r| r.is_active)
                    .map(|r| r.certificate_sha256),
                Some(cert_b.clone()),
                "{context}: evidence graph active ledger cert must remain cert_b"
            );
        };
        assert_state_b_intact(&app, "initial file B open");

        // 3a. Gate 1: Old generation post-switch
        assert!(!app.deliver_fem_analysis_result(
            gen_a,
            Some(id_a.clone()),
            cfg_a.clone(),
            fem_a.clone()
        ));
        assert!(app
            .workspaces
            .fem
            .last_discarded_stale_job_notice
            .as_deref()
            .is_some_and(|m| m.contains("Job-Gen") && m.contains("verworfen")));
        assert_state_b_intact(&app, "after Gate 1 rejection");

        // 3b. Gate 2a: Same geometry + same generation + mismatched Some(id_a)
        assert!(!app.deliver_fem_analysis_result(
            gen_b,
            Some(id_a.clone()),
            cfg_a.clone(),
            fem_a.clone()
        ));
        assert!(app
            .workspaces
            .fem
            .last_discarded_stale_job_notice
            .as_deref()
            .is_some_and(|m| m.contains("verworfen")));
        assert_state_b_intact(&app, "after Gate 2a Some(id_a) rejection");

        // 3c. Gate 2b: Same geometry + same generation + job_identity: None + mismatched cfg_a (NO fail-open!)
        assert!(!app.deliver_fem_analysis_result(gen_b, None, cfg_a.clone(), fem_a.clone()));
        assert!(app
            .workspaces
            .fem
            .last_discarded_stale_job_notice
            .as_deref()
            .is_some_and(|m| m.contains("fehlende Job-Identitaet")));
        assert_state_b_intact(&app, "after Gate 2b None fail-closed rejection");

        // 3d. Gate 3 independent LIVE config bind (even if Gate 2 were bypassed with live id_b!)
        assert!(
            !app.verify_fem_result_against_live_config(&bind_b, &cfg_a, &fem_a),
            "Gate 3 helper must independently reject stale cfg_a/fem_a against live cfg_b"
        );
        assert!(
            !app.deliver_fem_analysis_result(
                gen_b,
                Some(id_b.clone()),
                cfg_a.clone(),
                fem_a.clone()
            ),
            "Gate 3 must block mismatched job_cfg + fem_a even when Gate 2 matches id_b"
        );
        assert_state_b_intact(&app, "after Gate 3 (cfg_a, fem_a) rejection");

        assert!(
            !app.deliver_fem_analysis_result(
                gen_b,
                Some(id_b.clone()),
                cfg_b.clone(),
                fem_a.clone()
            ),
            "Gate 3 must block fem_a certificate against live cfg_b even when job_cfg == cfg_b"
        );
        assert_state_b_intact(&app, "after Gate 3 (cfg_b, fem_a) rejection");

        assert!(
            !app.deliver_fem_analysis_result(
                gen_b,
                Some(id_b.clone()),
                cfg_a.clone(),
                fem_b.clone()
            ),
            "Gate 3 must block job_cfg mismatch (cfg_a != live cfg_b) even with fem_b"
        );
        assert_state_b_intact(&app, "after Gate 3 (cfg_a, fem_b) rejection");

        // 4. Late stamped BackgroundResult::FemAnalysis for Job A while real async Job B is in-flight
        //    MUST NOT consume or clear `in_flight_fem_job` for Job B!
        let gen_inflight_b = app
            .submit_async_fem_analysis()
            .expect("submit real async Job B");
        assert!(gen_inflight_b > gen_b);
        assert_eq!(
            app.in_flight_fem_job.as_ref().map(|j| j.generation),
            Some(gen_inflight_b)
        );
        let live_doc_name = app.ctrl.doc.name.clone();
        let live_mesh_rev = app.ctrl.mesh_revision;

        // Deliver late stamped Result A while Job B is still running on BackgroundWorker!
        assert!(
            !app.handle_polled_fem_analysis_result(
                live_doc_name.clone(),
                live_mesh_rev,
                gen_a,
                id_a.clone(),
                cfg_a.clone(),
                fem_a.clone(),
            ),
            "late stamped Result A must be rejected while Job B is in-flight"
        );
        assert_eq!(
            app.in_flight_fem_job.as_ref().map(|j| j.generation),
            Some(gen_inflight_b),
            "late Result A MUST NEVER consume or clear active newer in_flight_fem_job for Job B!"
        );
        assert_state_b_intact(&app, "while Job B in-flight after late Result A");

        // Now wait for real stamped Job B to complete on BackgroundWorker and verify clean acceptance
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
        let mut polled_b = None;
        while std::time::Instant::now() < deadline {
            if let Some(res) = app.worker.poll_result() {
                polled_b = Some(res);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(15));
        }
        match polled_b {
            Some(BackgroundResult::FemAnalysis {
                doc_name,
                mesh_revision,
                job_generation,
                captured_identity,
                job_cfg,
                result,
            }) => {
                assert_eq!(job_generation, gen_inflight_b);
                assert_eq!(captured_identity, id_b);
                assert!(fem_configs_equivalent(&job_cfg, &cfg_b));
                assert!(app.handle_polled_fem_analysis_result(
                    doc_name,
                    mesh_revision,
                    job_generation,
                    captured_identity,
                    job_cfg,
                    *result,
                ));
            }
            _ => panic!("expected stamped BackgroundResult::FemAnalysis for active Job B"),
        }
        assert!(
            app.in_flight_fem_job.is_none(),
            "accepting matching Job B must clear in_flight_fem_job"
        );
        assert_state_b_intact(&app, "after real async Job B completion");

        // 5. Cancel transition: submit & cancel, prove Stale(Cancelled) and late cancelled result rejected
        let gen_cancel = app
            .submit_async_fem_analysis()
            .expect("submit cancellable Job B");
        app.fem_job_generation = app.fem_job_generation.wrapping_add(1).max(1);
        app.in_flight_fem_job = None;
        app.worker.cancel_current();
        app.workspaces.fem.mark_cancelled();
        app.sync_fem_and_evidence_freshness();
        assert!(app
            .workspaces
            .fem
            .freshness
            .has_cause(FemDriftCause::Cancelled));
        assert!(!app.workspaces.fem.show_3d_heatmap);
        assert!(app.workspaces.fem.cached_vertex_stress.is_none());
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                .map(|n| n.status),
            Some(EvidenceStatus::Stale)
        );
        assert!(!app.handle_polled_fem_analysis_result(
            live_doc_name.clone(),
            live_mesh_rev,
            gen_cancel,
            id_b.clone(),
            cfg_b.clone(),
            fem_b.clone(),
        ));
        assert!(app
            .workspaces
            .fem
            .freshness
            .has_cause(FemDriftCause::Cancelled));
        assert!(!app.workspaces.fem.show_3d_heatmap);

        // 6. Undo/Redo transitions: reopen File B, edit Flansch_H 18 -> 20, Undo back to 18 (ledger
        //    restores cert_b CurrentVerified!), deliver late Result A -> cert_b stays 100% untouched!
        app.open_part_or_project_path(&case_b_path);
        assert_state_b_intact(&app, "reopened File B before Undo/Redo test");
        let gen_before_edit = app.fem_job_generation;
        app.center_mode = CenterMode::Parameters;
        let _ = drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &["2", "0"], "enter");
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 20.0).abs() < 1e-9);
        assert!(app.workspaces.fem.freshness.is_stale());
        assert!(app.fem_job_generation > gen_before_edit);

        // Undo 20 -> 18 restores Result B (cert_b) cleanly from ledger
        let gen_at_20 = app.fem_job_generation;
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 18.0).abs() < 1e-9);
        assert!(app.fem_job_generation > gen_at_20);
        assert_state_b_intact(&app, "after Undo 20 -> 18");

        let gen_after_undo = app.fem_job_generation;
        assert!(!app.deliver_fem_analysis_result(
            gen_a,
            Some(id_a.clone()),
            cfg_a.clone(),
            fem_a.clone()
        ));
        assert!(!app.deliver_fem_analysis_result(
            gen_after_undo,
            None,
            cfg_a.clone(),
            fem_a.clone()
        ));
        assert!(!app.deliver_fem_analysis_result(
            gen_after_undo,
            Some(id_a.clone()),
            cfg_a.clone(),
            fem_a.clone()
        ));
        assert!(!app.handle_polled_fem_analysis_result(
            app.ctrl.doc.name.clone(),
            app.ctrl.mesh_revision,
            gen_before_edit,
            id_a.clone(),
            cfg_a.clone(),
            fem_a.clone(),
        ));
        assert_state_b_intact(&app, "after rejecting all late Result A modes post-Undo");

        // Redo 18 -> 20: stale 20 mm state rejects both late Result A and late 18 mm Result B
        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 20.0).abs() < 1e-9);
        assert!(app.workspaces.fem.freshness.is_stale());
        assert!(!app.deliver_fem_analysis_result(app.fem_job_generation, Some(id_a), cfg_a, fem_a));
        assert!(!app.deliver_fem_analysis_result(
            app.fem_job_generation,
            Some(id_b),
            cfg_b.clone(),
            fem_b
        ));
        assert!(app.workspaces.fem.freshness.is_stale());

        // Final Undo back to 18 mm confirms Result B remains 100% untouched
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert_state_b_intact(&app, "after Redo -> Undo back to 18 mm");

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn c13_p3_fem_file_switch_same_geometry_different_load_case_live_tet10() {
        use crate::workspaces::optimize::EvidencePolicyChoice;
        use hainbuch_core::evidence::{EvidenceStatus, ValidationLevel, NODE_STRUCTURAL_FEM};
        use hainbuch_core::fem::{BoundarySide, FemConfig, FemMesherKind, FemStatus};

        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_cycle13_p3_fem_switch_tet10_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");
        let case_a_path = tmp.join("case_a_tet10.hcad");
        let case_b_path = tmp.join("case_b_tet10.hcad");

        let cfg_a = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [4000.0, -6000.0, 2000.0],
            material: hainbuch_core::MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            ..Default::default()
        };
        let cfg_b = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [9000.0, -3000.0, 1000.0],
            material: hainbuch_core::MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            ..Default::default()
        };

        let base_doc = PartDocument::sample_hainbuch_flange();

        let mut stage_a = HainbuchCadApp::new_headless_for_test(base_doc.clone());
        stage_a.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        stage_a.workspaces.fem.fem_cfg = cfg_a.clone();
        stage_a.fem_job_generation = 1;
        let (_, id_a_stage) = stage_a.live_fem_identity().expect("tet10 stage id A");
        let snap_a = stage_a.ctrl.capture_fem_snapshot().expect("tet10 snap A");
        let fem_a = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap_a,
            &cfg_a,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("live Tet10 FEM A");
        assert_eq!(fem_a.status, FemStatus::Valid);
        let cert_a_obj = fem_a.integrity.as_ref().expect("tet10 cert A");
        let bern_a = cert_a_obj
            .tet10_jacobian_cert
            .as_ref()
            .expect("tet10 bernstein A");
        assert!(bern_a.all_certified_positive());
        assert_eq!(bern_a.certified_inverted_elements, 0);
        assert_eq!(bern_a.inconclusive_elements, 0);
        let cert_a = cert_a_obj.certificate_sha256.clone();
        assert!(stage_a.deliver_fem_analysis_result(
            1,
            Some(id_a_stage),
            cfg_a.clone(),
            fem_a.clone()
        ));
        stage_a
            .save_hcad_to_path(&case_a_path)
            .expect("save tet10 case A");

        let mut stage_b = HainbuchCadApp::new_headless_for_test(base_doc);
        stage_b.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        stage_b.workspaces.fem.fem_cfg = cfg_b.clone();
        stage_b.fem_job_generation = 1;
        let (_, id_b_stage) = stage_b.live_fem_identity().expect("tet10 stage id B");
        let snap_b = stage_b.ctrl.capture_fem_snapshot().expect("tet10 snap B");
        let fem_b = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap_b,
            &cfg_b,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("live Tet10 FEM B");
        assert_eq!(fem_b.status, FemStatus::Valid);
        let cert_b_obj = fem_b.integrity.as_ref().expect("tet10 cert B");
        let bern_b = cert_b_obj
            .tet10_jacobian_cert
            .as_ref()
            .expect("tet10 bernstein B");
        assert!(bern_b.all_certified_positive());
        assert_eq!(bern_b.certified_inverted_elements, 0);
        assert_eq!(bern_b.inconclusive_elements, 0);
        let cert_b = cert_b_obj.certificate_sha256.clone();
        assert_ne!(cert_a, cert_b);
        assert!(stage_b.deliver_fem_analysis_result(
            1,
            Some(id_b_stage),
            cfg_b.clone(),
            fem_b.clone()
        ));
        stage_b
            .save_hcad_to_path(&case_b_path)
            .expect("save tet10 case B");

        // Open File A -> switch to File B via open_part_or_project_path
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Empty"));
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app.open_part_or_project_path(&case_a_path);
        assert!(app.workspaces.fem.freshness.is_current_verified());
        let gen_a = app.fem_job_generation;
        let (_, id_a) = app.live_fem_identity().expect("tet10 live id A");

        app.open_part_or_project_path(&case_b_path);
        let gen_b = app.fem_job_generation;
        assert!(gen_b > gen_a);
        assert!(app.workspaces.fem.freshness.is_current_verified());
        let (bind_b, id_b) = app.live_fem_identity().expect("tet10 live id B");
        assert_eq!(id_b.model_revision_sha256, id_a.model_revision_sha256);
        assert_eq!(id_b.brep_solid_sha256, id_a.brep_solid_sha256);
        assert_eq!(id_b.geometry_sha256, id_a.geometry_sha256);
        assert_ne!(id_b.load_bc_only_sha256, id_a.load_bc_only_sha256);
        assert_ne!(
            id_b.bc_and_mesh_config_sha256,
            id_a.bc_and_mesh_config_sha256
        );
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                .map(|n| (n.status, n.validation)),
            Some((EvidenceStatus::Valid, ValidationLevel::NumericalSimulation))
        );

        // Verify ALL 3 fail-closed gates + in-flight Job B protection on live Tet10 results!
        assert!(!app.deliver_fem_analysis_result(
            gen_a,
            Some(id_a.clone()),
            cfg_a.clone(),
            fem_a.clone()
        ));
        assert!(!app.deliver_fem_analysis_result(
            gen_b,
            Some(id_a.clone()),
            cfg_a.clone(),
            fem_a.clone()
        ));
        assert!(!app.deliver_fem_analysis_result(gen_b, None, cfg_a.clone(), fem_a.clone()));
        assert!(!app.verify_fem_result_against_live_config(&bind_b, &cfg_a, &fem_a));
        assert!(!app.deliver_fem_analysis_result(
            gen_b,
            Some(id_b.clone()),
            cfg_a.clone(),
            fem_a.clone()
        ));
        assert!(!app.deliver_fem_analysis_result(
            gen_b,
            Some(id_b.clone()),
            cfg_b.clone(),
            fem_a.clone()
        ));
        assert!(!app.deliver_fem_analysis_result(gen_b, Some(id_b.clone()), cfg_a.clone(), fem_b));

        // Simulate active newer in-flight Tet10 Job B & prove late stamped Result A never clears it!
        let newer_gen = gen_b + 5;
        app.fem_job_generation = newer_gen;
        app.in_flight_fem_job = Some(InFlightFemJob {
            generation: newer_gen,
            identity: id_b,
            cfg: cfg_b.clone(),
        });
        assert!(!app.handle_polled_fem_analysis_result(
            app.ctrl.doc.name.clone(),
            app.ctrl.mesh_revision,
            gen_a,
            id_a,
            cfg_a,
            fem_a,
        ));
        assert_eq!(
            app.in_flight_fem_job.as_ref().map(|j| j.generation),
            Some(newer_gen),
            "late Tet10 Result A must NEVER clear newer in_flight_fem_job"
        );
        assert_eq!(
            app.workspaces
                .fem
                .fem_out
                .as_ref()
                .and_then(|r| r.integrity.as_ref())
                .map(|c| c.certificate_sha256.as_str()),
            Some(cert_b.as_str())
        );
        assert!(app.workspaces.fem.freshness.is_current_verified());
        assert!(app.workspaces.fem.show_3d_heatmap);
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g
                    .structural_fem_ledger_statuses()
                    .into_iter()
                    .find(|r| r.is_active)
                    .map(|r| r.certificate_sha256)),
            Some(cert_b)
        );
        assert_eq!(
            app.workspaces.fem.solved_cfg.as_ref().map(|c| c.force_n),
            Some(cfg_b.force_n)
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn c13_p5_multiframe_desktop_save_open_edit_undo_redo_and_error_resilience() {
        use crate::workspaces::optimize::EvidencePolicyChoice;
        use hainbuch_core::assembly::AssemblyDocument;
        use hainbuch_core::drawing::{DatumTag, GdtCallout, GdtSymbol};
        use hainbuch_core::evidence::{ContentHash, EvidenceStatus, NODE_STRUCTURAL_FEM};
        use hainbuch_core::fem::{BoundarySide, FemConfig, FemMesherKind, FemStatus};

        let ctx = egui::Context::default();
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_cycle13_p5_desktop_ux_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");

        // 1. Load sample flange via Desktop Ribbon, attach non-power-of-two exact floats + sealed FEM Evidence
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Startup"));
        app.handle_ribbon_action(&ctx, RibbonAction::LoadSampleFlange);
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        let exact_x_mm: f64 = 85.10000000000001;
        let exact_tol_mm: f64 = 0.015000000000000003;
        app.ctrl.doc.pmi_datums.push(DatumTag {
            letter: "A".into(),
            x_mm: exact_x_mm,
            y_mm: 55.20000000000001,
            ..Default::default()
        });
        app.ctrl.doc.pmi_gdt.push(GdtCallout {
            symbol: GdtSymbol::Flatness,
            tolerance_mm: exact_tol_mm,
            datum: "A".into(),
            note: "Auflage".into(),
            ..Default::default()
        });
        app.sync_pmi_from_part_to_drawing();

        let fem_cfg = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [4000.0, -6000.0, 2000.0],
            material: app.ctrl.doc.material,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        app.workspaces.fem.fem_cfg = fem_cfg.clone();
        app.fem_job_generation = 1;
        let (_, id_18) = app.live_fem_identity().expect("live id 18");
        let snap_18 = app.ctrl.capture_fem_snapshot().expect("snap 18");
        let fem_18 = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap_18,
            &fem_cfg,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("fem 18");
        assert_eq!(fem_18.status, FemStatus::Valid);
        assert!(app.deliver_fem_analysis_result(1, Some(id_18), fem_cfg.clone(), fem_18));
        assert!(app.workspaces.fem.freshness.is_current_verified());

        // Add an assembly with tricky f64 translation + tricky f32 color witness (7.038531e-26)
        let exact_asm_tx: [f64; 3] = [12.345678901234567, -0.10000000000000002, 1.0000000000000002];
        let tricky_f32_witness: f32 = 7.038531e-26_f32;
        let mut asm = AssemblyDocument::empty("C13_TestBaugruppe");
        asm.add_part_component(
            "Flansch_K1",
            "HB-C13-01",
            app.ctrl.doc.clone(),
            exact_asm_tx,
            [0.0, 0.0, 0.0],
            true,
            [tricky_f32_witness, 0.76, 0.80],
        );
        app.workspaces.assembly.load_assembly(asm.clone());

        // 2. Real multi-frame egui manual edit Flansch_H: 18 -> 20 -> Undo (18) -> Redo (20)
        app.center_mode = CenterMode::Parameters;
        let (during_typing, _) =
            drive_multiframe_param_edit(&ctx, &mut app, "Flansch_H", &["2", "0"], "enter");
        assert_eq!(during_typing, vec!["18".to_string(), "18".to_string()]);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 20.0).abs() < 1e-9);
        assert!(
            ((app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1]) - 48.0).abs()
                < 1e-3
        );
        assert!(app.workspaces.fem.freshness.is_stale());

        // Undo 20 -> 18 restores 46.0 mm bbox & verified 18 mm FEM Evidence from ledger!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 18.0).abs() < 1e-9);
        assert!(
            ((app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1]) - 46.0).abs()
                < 1e-3
        );
        assert!(app.workspaces.fem.freshness.is_current_verified());

        // Redo 18 -> 20 restores 48.0 mm bbox, then solve 20 mm FEM & verify CurrentVerified
        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert!((app.ctrl.resolved_parameters["Flansch_H"] - 20.0).abs() < 1e-9);
        assert!(
            ((app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1]) - 48.0).abs()
                < 1e-3
        );
        let gen_20 = app.fem_job_generation.wrapping_add(1).max(1);
        app.fem_job_generation = gen_20;
        let (_, id_20) = app.live_fem_identity().expect("live id 20");
        let snap_20 = app.ctrl.capture_fem_snapshot().expect("snap 20");
        let fem_20 = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap_20,
            &fem_cfg,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("fem 20");
        let cert_20 = fem_20
            .integrity
            .as_ref()
            .expect("cert 20")
            .certificate_sha256
            .clone();
        assert!(app.deliver_fem_analysis_result(gen_20, Some(id_20), fem_cfg, fem_20));
        assert!(app.workspaces.fem.freshness.is_current_verified());

        let hash_20 = ContentHash::from_json(&app.ctrl.doc);
        let vol_20 = app.ctrl.mass_props.volume_mm3;

        // 3. Save .hcad, .hcproj, and .hcasm -> Cold Reopen verifying exact ContentHash, bit-exact floats, B-Rep & Evidence!
        let hcad_path = tmp.join("c13_dn110_20mm.hcad");
        let hcproj_path = tmp.join("c13_dn110_20mm.hcproj");
        let hcasm_path = tmp.join("c13_baugruppe.hcasm");
        app.save_hcad_to_path(&hcad_path).expect("save .hcad");
        app.save_hcproj_to_path(&hcproj_path).expect("save .hcproj");
        asm.save_to_file(&hcasm_path).expect("save .hcasm");
        assert!(app.project_open_notice.is_none());

        // Cold reopen .hcad
        let mut app_hcad = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Cold"));
        app_hcad.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app_hcad.open_part_or_project_path(&hcad_path);
        assert_eq!(ContentHash::from_json(&app_hcad.ctrl.doc), hash_20);
        assert_eq!(
            app_hcad.ctrl.doc.pmi_datums[0].x_mm.to_bits(),
            exact_x_mm.to_bits(),
            ".hcad reopen must preserve exact f64 bit pattern"
        );
        assert_eq!(
            app_hcad.ctrl.doc.pmi_gdt[0].tolerance_mm.to_bits(),
            exact_tol_mm.to_bits(),
            ".hcad reopen must preserve exact GD&T f64 bit pattern"
        );
        assert!((app_hcad.ctrl.mass_props.volume_mm3 - vol_20).abs() < 1e-3);
        assert!(app_hcad.workspaces.fem.freshness.is_current_verified());
        assert_eq!(
            app_hcad
                .workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                .map(|n| n.status),
            Some(EvidenceStatus::Valid)
        );
        let out_fem_ok = ctx.run(egui::RawInput::default(), |ctx| {
            app_hcad.show_status_bar(ctx);
            app_hcad.show_project_open_notice_banner(ctx);
            app_hcad.show_fem_panel(ctx);
        });
        let texts_fem_ok: Vec<String> = collect_painted_texts(&out_fem_ok)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(texts_fem_ok
            .iter()
            .any(|t| t.contains("AKTUELL & VERIFIZIERT")));

        // Cold reopen .hcproj
        let mut app_proj = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Cold"));
        app_proj.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app_proj.open_part_or_project_path(&hcproj_path);
        assert_eq!(ContentHash::from_json(&app_proj.ctrl.doc), hash_20);
        assert_eq!(
            app_proj.ctrl.doc.pmi_datums[0].x_mm.to_bits(),
            exact_x_mm.to_bits()
        );
        assert!(app_proj.workspaces.fem.freshness.is_current_verified());
        assert_eq!(
            app_proj.workspaces.assembly.assembly.components[0]
                .translation_mm
                .map(f64::to_bits),
            exact_asm_tx.map(f64::to_bits)
        );
        assert_eq!(
            app_proj.workspaces.assembly.assembly.components[0].color[0].to_bits(),
            tricky_f32_witness.to_bits()
        );

        // Cold reopen .hcasm
        let mut app_asm = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Cold"));
        app_asm.open_part_or_project_path(&hcasm_path);
        assert_eq!(app_asm.center_mode, CenterMode::Assembly);
        assert_eq!(
            app_asm.workspaces.assembly.assembly.name,
            "C13_TestBaugruppe"
        );
        assert_eq!(
            app_asm.workspaces.assembly.assembly.components[0]
                .translation_mm
                .map(f64::to_bits),
            exact_asm_tx.map(f64::to_bits),
            ".hcasm reopen must preserve exact f64 translation bit patterns"
        );
        assert_eq!(
            app_asm.workspaces.assembly.assembly.components[0].color[0].to_bits(),
            tricky_f32_witness.to_bits(),
            ".hcasm reopen must preserve exact tricky f32 witness without double-rounding"
        );

        // 4. Manual SAVE Error Resilience (invalid / directory / symlink / read-only) with live
        //    Undo/Redo stack AND active transaction -> ZERO state or disk corruption!
        // Create an extra undo+redo entry AND an open transaction to verify zero history corruption on save error!
        app.ctrl.begin_transaction("Offene Transaktion", Some(2));
        app.ctrl.mark_tx_modified_metadata();
        let sentinel_target = tmp.join("sentinel_existing.hcad");
        let sentinel_bytes = b"SENTINEL_UNTOUCHED_DISK_BYTES_V13".to_vec();
        std::fs::write(&sentinel_target, &sentinel_bytes).expect("write sentinel");

        let dir_target = tmp.join("directory_target.hcad");
        std::fs::create_dir_all(&dir_target).expect("create dir target");
        let invalid_parent_target = sentinel_target.join("out.hcad");
        let invalid_parent_proj = sentinel_target.join("out.hcproj");

        let expected_undo_labels = app.ctrl.undo_labels.clone();
        let expected_redo_labels = app.ctrl.redo_labels.clone();
        let expected_current_file = app.ctrl.current_file.clone();
        let expected_mesh_rev = app.ctrl.mesh_revision;
        let expected_dirty = app.ctrl.dirty;

        let assert_open_doc_and_evidence_intact =
            |a: &HainbuchCadApp, expected_rev: u64, label: &str| {
                assert_eq!(
                    ContentHash::from_json(&a.ctrl.doc),
                    hash_20,
                    "{label}: open doc ContentHash must remain untouched"
                );
                assert_eq!(
                    a.ctrl.undo_labels, expected_undo_labels,
                    "{label}: undo_labels must remain untouched"
                );
                assert_eq!(
                    a.ctrl.redo_labels, expected_redo_labels,
                    "{label}: redo_labels must remain untouched"
                );
                assert_eq!(
                    a.ctrl.current_file, expected_current_file,
                    "{label}: current_file must remain untouched"
                );
                assert_eq!(
                    a.ctrl.mesh_revision, expected_rev,
                    "{label}: mesh_revision must remain untouched"
                );
                assert_eq!(
                    a.ctrl.dirty, expected_dirty,
                    "{label}: dirty flag must remain untouched"
                );
                assert!(a.ctrl.solid.is_some(), "{label}: active solid must remain");
                assert!(
                    a.workspaces.fem.freshness.is_current_verified(),
                    "{label}: FEM freshness must remain CurrentVerified"
                );
                assert_eq!(
                    a.workspaces
                        .fem
                        .fem_out
                        .as_ref()
                        .and_then(|r| r.integrity.as_ref())
                        .map(|c| c.certificate_sha256.as_str()),
                    Some(cert_20.as_str()),
                    "{label}: active FEM cert must remain cert_20"
                );
                assert_eq!(
                    a.workspaces
                        .optimize
                        .evidence_graph
                        .as_ref()
                        .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                        .map(|n| n.status),
                    Some(EvidenceStatus::Valid),
                    "{label}: Evidence Graph must remain Valid"
                );
            };

        assert!(app.save_hcad_to_path(&dir_target).is_err());
        assert!(
            app.ctrl.in_transaction(),
            "failed save must NOT commit open tx"
        );
        assert_open_doc_and_evidence_intact(&app, expected_mesh_rev, "save .hcad to directory");

        assert!(app.save_hcad_to_path(&invalid_parent_target).is_err());
        assert!(app.ctrl.in_transaction());
        assert_eq!(
            std::fs::read(&sentinel_target).expect("read sentinel after invalid parent save"),
            sentinel_bytes
        );
        assert_open_doc_and_evidence_intact(
            &app,
            expected_mesh_rev,
            "save .hcad to file-as-parent path",
        );

        assert!(app.save_hcproj_to_path(&invalid_parent_proj).is_err());
        assert!(app.ctrl.in_transaction());
        assert_eq!(
            std::fs::read(&sentinel_target).expect("read sentinel after hcproj invalid parent"),
            sentinel_bytes
        );
        assert_open_doc_and_evidence_intact(
            &app,
            expected_mesh_rev,
            "save .hcproj to file-as-parent path",
        );

        #[cfg(unix)]
        {
            use std::os::unix::fs::{symlink, PermissionsExt};
            let symlink_save_hcad = tmp.join("symlink_target.hcad");
            symlink(&sentinel_target, &symlink_save_hcad).expect("create symlink hcad");
            assert!(
                app.save_hcad_to_path(&symlink_save_hcad).is_err(),
                "saving .hcad to Unix symlink target must fail closed"
            );
            assert_eq!(
                std::fs::read(&sentinel_target).expect("read sentinel after symlink save"),
                sentinel_bytes,
                "existing disk file behind symlink must remain byte-identical!"
            );
            assert!(app.ctrl.in_transaction());
            assert_open_doc_and_evidence_intact(&app, expected_mesh_rev, "save .hcad to symlink");

            let symlink_save_hcproj = tmp.join("symlink_target.hcproj");
            symlink(&sentinel_target, &symlink_save_hcproj).expect("create symlink hcproj");
            assert!(
                app.save_hcproj_to_path(&symlink_save_hcproj).is_err(),
                "saving .hcproj to Unix symlink target must fail closed"
            );
            assert_eq!(
                std::fs::read(&sentinel_target).expect("read sentinel after hcproj symlink save"),
                sentinel_bytes
            );
            assert!(app.ctrl.in_transaction());
            assert_open_doc_and_evidence_intact(&app, expected_mesh_rev, "save .hcproj to symlink");

            let ro_dir = tmp.join("readonly_dir");
            std::fs::create_dir_all(&ro_dir).expect("create ro_dir");
            std::fs::set_permissions(&ro_dir, std::fs::Permissions::from_mode(0o555))
                .expect("chmod 0o555");
            let ro_enforced = std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(ro_dir.join(".probe_nonroot"))
                .is_err();
            if !ro_enforced {
                let _ = std::fs::remove_file(ro_dir.join(".probe_nonroot"));
            }
            let ro_file = ro_dir.join("blocked.hcad");
            let ro_res = app.save_hcad_to_path(&ro_file);
            // Restore permissions immediately so cleanup always succeeds
            let _ = std::fs::set_permissions(&ro_dir, std::fs::Permissions::from_mode(0o755));
            if ro_enforced {
                assert!(
                    ro_res.is_err(),
                    "saving .hcad into read-only directory must fail closed"
                );
                assert!(!ro_file.exists());
                assert_open_doc_and_evidence_intact(
                    &app,
                    expected_mesh_rev,
                    "save .hcad to read-only dir",
                );
            }
        }

        // Verify visible red error banner + status bar toast in multi-frame egui AND click "Schliessen"
        let out_save_err = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_status_bar(ctx);
            app.show_project_open_notice_banner(ctx);
        });
        let save_err_texts: Vec<String> = collect_painted_texts(&out_save_err)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            save_err_texts
                .iter()
                .any(|t| t.contains("fehlgeschlagen") && t.contains("unveraendert")),
            "failed save must paint prominent human-readable error banner, got: {save_err_texts:?}"
        );
        let close_btn = find_button_rect(&out_save_err, "Schliessen");
        let _ = ctx.run(click_raw_input(close_btn.center()), |ctx| {
            app.show_status_bar(ctx);
            app.show_project_open_notice_banner(ctx);
        });
        assert!(
            app.project_open_notice.is_none(),
            "clicking 'Schliessen' must dismiss error banner cleanly"
        );

        // Roll back test tx cleanly before testing open-error resilience
        app.ctrl.rollback_transaction();
        let expected_mesh_rev_open = app.ctrl.mesh_revision;

        // 5. Manual OPEN Error Resilience (.hcad, .hcproj, .hcasm):
        //    corrupt JSON, duplicate keys, non-finite float, symlink, directory, oversize ->
        //    clear UX error in banner + status toast, currently open model & history 100% intact!
        let corrupt_hcad = tmp.join("corrupt.hcad");
        std::fs::write(&corrupt_hcad, "{not valid json").expect("write corrupt hcad");

        let dup_key_hcad = tmp.join("dup_key.hcad");
        std::fs::write(
            &dup_key_hcad,
            r#"{"schema_version":2,"name":"A","na\u006de":"B","material":"AlloySteel42CrMo4","features":[]}"#,
        )
        .expect("write dup_key hcad");

        let nonfinite_hcad = tmp.join("nonfinite.hcad");
        std::fs::write(
            &nonfinite_hcad,
            r#"{"schema_version":2,"name":"Inf","material":"AlloySteel42CrMo4","features":[],"pmi_datums":[{"letter":"A","x_mm":1e309,"y_mm":0.0}]}"#,
        )
        .expect("write nonfinite hcad");

        let corrupt_hcasm = tmp.join("corrupt.hcasm");
        std::fs::write(&corrupt_hcasm, "{broken assembly").expect("write corrupt hcasm");

        let dup_key_hcasm = tmp.join("dup_key.hcasm");
        std::fs::write(
            &dup_key_hcasm,
            r#"{"name":"Asm1","name":"Asm2","components":[],"mates":[]}"#,
        )
        .expect("write dup_key hcasm");

        let corrupt_hcproj = tmp.join("corrupt.hcproj");
        std::fs::write(&corrupt_hcproj, b"NOT_A_VALID_ZIP_ARCHIVE").expect("write corrupt hcproj");

        // Sparse oversize > 128 MiB file (instant <1ms, zero real disk bloat)
        let oversize_hcad = tmp.join("oversize.hcad");
        let ov_file = std::fs::File::create(&oversize_hcad).expect("create sparse oversize");
        ov_file
            .set_len(129 * 1024 * 1024)
            .expect("set sparse 129 MiB len");
        drop(ov_file);

        let mut bad_open_paths: Vec<(&str, std::path::PathBuf)> = vec![
            ("corrupt .hcad", corrupt_hcad),
            ("duplicate-key .hcad", dup_key_hcad),
            ("non-finite .hcad", nonfinite_hcad),
            ("directory .hcad", dir_target),
            ("oversize .hcad", oversize_hcad),
            ("corrupt .hcasm", corrupt_hcasm),
            ("duplicate-key .hcasm", dup_key_hcasm),
            ("corrupt .hcproj", corrupt_hcproj),
        ];

        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            let sym_open_hcad = tmp.join("symlink_open.hcad");
            symlink(&hcad_path, &sym_open_hcad).expect("symlink open hcad");
            let sym_open_hcasm = tmp.join("symlink_open.hcasm");
            symlink(&hcasm_path, &sym_open_hcasm).expect("symlink open hcasm");
            let sym_open_hcproj = tmp.join("symlink_open.hcproj");
            symlink(&hcproj_path, &sym_open_hcproj).expect("symlink open hcproj");
            bad_open_paths.push(("symlink .hcad", sym_open_hcad));
            bad_open_paths.push(("symlink .hcasm", sym_open_hcasm));
            bad_open_paths.push(("symlink .hcproj", sym_open_hcproj));
        }

        for (label, bad_path) in &bad_open_paths {
            app.project_open_notice = None;
            app.open_part_or_project_path(bad_path);
            assert_eq!(
                app.project_open_notice.as_ref().map(|n| n.kind),
                Some(ProjectOpenNoticeKind::IntegrityOrOpenError),
                "{label}: must raise visible IntegrityOrOpenError banner (toast={})",
                app.status_toast
            );
            let out_open_err = ctx.run(egui::RawInput::default(), |ctx| {
                app.show_status_bar(ctx);
                app.show_project_open_notice_banner(ctx);
            });
            let painted_err: Vec<String> = collect_painted_texts(&out_open_err)
                .into_iter()
                .map(|(t, _)| t)
                .collect();
            assert!(
                painted_err.iter().any(|t| t.contains("abgelehnt")),
                "{label}: red rejection banner must be painted in egui frame, got: {painted_err:?}"
            );
            assert_open_doc_and_evidence_intact(&app, expected_mesh_rev_open, label);
            assert_eq!(
                app.workspaces.assembly.assembly.name, "C13_TestBaugruppe",
                "{label}: active assembly must remain intact on failed open"
            );
        }

        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Helper: builds a fully-defined 40x20 mm rectangle sketch (0 DOF) anchored at (0,0) and
    /// returns `(sketch, width_constraint_id, bottom_p1, bottom_p2)` for Cycle 14 integration tests.
    fn c14_make_40x20_rect_sketch() -> (Sketch2D, u32, u32, u32) {
        use hainbuch_sketch::SketchConstraint;

        let mut sk = Sketch2D::new();
        let p1 = sk.add_point(0.0, 0.0, false);
        let p2 = sk.add_point(40.0, 0.0, false);
        let p3 = sk.add_point(40.0, 20.0, false);
        let p4 = sk.add_point(0.0, 20.0, false);
        sk.add_line(p1, p2, false);
        sk.add_line(p2, p3, false);
        sk.add_line(p3, p4, false);
        sk.add_line(p4, p1, false);
        sk.add_constraint(SketchConstraint::Fixed {
            id: 0,
            point: p1,
            x: 0.0,
            y: 0.0,
        });
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p1,
            b: p2,
        });
        sk.add_constraint(SketchConstraint::Vertical {
            id: 0,
            a: p2,
            b: p3,
        });
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p3,
            b: p4,
        });
        sk.add_constraint(SketchConstraint::Vertical {
            id: 0,
            a: p4,
            b: p1,
        });
        let width_cid = sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p1,
            b: p2,
            value: 40.0,
        });
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p2,
            b: p3,
            value: 20.0,
        });
        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert_eq!(rep.degrees_of_freedom, 0);
        (sk, width_cid, p1, p2)
    }

    #[test]
    fn c14_app_sketch_finish_atomic_undo_noop_cancel_and_invalid_sketch_downstream_gate() {
        use crate::workspaces::optimize::EvidencePolicyChoice;
        use hainbuch_core::drawing::{DrawingExportFormat, DrawingExportPolicy};
        use hainbuch_core::evidence::{EvidenceStatus, NODE_GEOMETRY, NODE_STRUCTURAL_FEM};
        use hainbuch_core::fem::{BoundarySide, FemConfig, FemMesherKind, FemStatus};
        use hainbuch_sketch::SketchConstraint;

        let ctx = egui::Context::default();
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_c14_app_sketch_gate_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");

        // Build 40x20x10 mm box = 8,000.0 mm^3
        let (sk_rect, width_cid, p1, p2) = c14_make_40x20_rect_sketch();
        let mut doc = PartDocument::empty("C14_SketchGateBox");
        let sk1_id = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_rect,
            },
        );
        doc.push_feature(
            "Austragen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk1_id,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );

        let mut app = HainbuchCadApp::new_headless_for_test(doc);
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        assert!((app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2);
        assert_eq!(app.ctrl.undo_labels.len(), 0);
        assert!(app.active_invalid_sketch_gate_reason().is_none());

        // 1. Open existing sketch -> NO changes (No-op) -> Finish => ZERO CAD Undo entries!
        app.open_existing_sketch_for_edit(sk1_id);
        assert_eq!(app.center_mode, CenterMode::Sketch2D);
        app.handle_ribbon_action(&ctx, RibbonAction::FinishActiveSketch);
        assert_eq!(app.center_mode, CenterMode::Viewport3D);
        assert_eq!(
            app.ctrl.undo_labels.len(),
            0,
            "No-op sketch open + finish must push ZERO CAD Undo entries"
        );
        assert!((app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2);

        // 2. Open existing sketch -> edit -> local Sketch Undo back to original -> Finish => ZERO CAD Undo entries!
        app.open_existing_sketch_for_edit(sk1_id);
        if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(sk1_id).expect("sk1").kind
        {
            let before = sketch.clone();
            assert!(sketch.set_constraint_value(width_cid, 55.0));
            let _ = sketch.solve();
            app.workspaces.sketch.push_undo_snapshot(before);
        }
        app.ctrl.mark_tx_modified_and_rebuild();
        assert!((app.ctrl.mass_props.volume_mm3 - 11_000.0).abs() < 1e-2);
        assert!(app.undo_active_sketch());
        assert!((app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2);
        app.handle_ribbon_action(&ctx, RibbonAction::FinishActiveSketch);
        assert_eq!(
            app.ctrl.undo_labels.len(),
            0,
            "Edit + local sketch Undo back to identical state + Finish must push ZERO CAD Undo entries"
        );

        // 3. Open existing sketch -> make edits -> Cancel => rolls back with ZERO CAD Undo entries & unchanged 8,000 mm^3!
        app.open_existing_sketch_for_edit(sk1_id);
        if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(sk1_id).expect("sk1").kind
        {
            let before = sketch.clone();
            assert!(sketch.set_constraint_value(width_cid, 65.0));
            let _ = sketch.solve();
            app.workspaces.sketch.push_undo_snapshot(before);
        }
        app.ctrl.mark_tx_modified_and_rebuild();
        assert!((app.ctrl.mass_props.volume_mm3 - 13_000.0).abs() < 1e-2);
        app.handle_ribbon_action(&ctx, RibbonAction::CancelActiveSketch);
        assert_eq!(app.center_mode, CenterMode::Viewport3D);
        assert_eq!(
            app.ctrl.undo_labels.len(),
            0,
            "CancelActiveSketch must push ZERO CAD Undo entries"
        );
        assert!(
            (app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2,
            "CancelActiveSketch must restore exact 8,000 mm^3 volume"
        );

        // 4. Open existing sketch -> edit width 40 -> 50 mm -> Finish => EXACTLY ONE atomic CAD Undo/Redo step!
        app.open_existing_sketch_for_edit(sk1_id);
        if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(sk1_id).expect("sk1").kind
        {
            let before = sketch.clone();
            assert!(sketch.set_constraint_value(width_cid, 50.0));
            let rep = sketch.solve();
            assert_eq!(rep.status, SolveStatus::FullyDefined);
            app.workspaces.sketch.push_undo_snapshot(before);
        }
        app.ctrl.mark_tx_modified_and_rebuild();
        app.handle_ribbon_action(&ctx, RibbonAction::FinishActiveSketch);
        assert_eq!(
            app.ctrl.undo_labels.len(),
            1,
            "Sketch edit 40 -> 50 mm + Finish must push EXACTLY ONE atomic CAD Undo step"
        );
        assert!((app.ctrl.mass_props.volume_mm3 - 10_000.0).abs() < 1e-2);

        // 1 CAD Undo restores BOTH sketch (40 mm) AND B-Rep (8,000 mm^3)!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!((app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2);
        assert_eq!(app.ctrl.undo_labels.len(), 0);
        assert_eq!(app.ctrl.redo_labels.len(), 1);

        // 1 CAD Redo restores BOTH sketch (50 mm) AND B-Rep (10,000 mm^3)!
        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert!((app.ctrl.mass_props.volume_mm3 - 10_000.0).abs() < 1e-2);
        assert_eq!(app.ctrl.undo_labels.len(), 1);

        // 5. Establish valid FEM + Evidence Graph + 2D Drawing on the valid 50x20x10 mm box first
        app.workspaces.fem.fem_cfg = FemConfig {
            grid_resolution: 5,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -2500.0, 0.0],
            material: app.ctrl.doc.material,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        app.fem_job_generation = 1;
        let (_, live_fem_id) = app.live_fem_identity().expect("valid live fem identity");
        let fem_snap = app.ctrl.capture_fem_snapshot().expect("fem snapshot");
        let fem_res = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &fem_snap,
            &app.workspaces.fem.fem_cfg,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("voxel fem solve on valid box");
        assert_eq!(fem_res.status, FemStatus::Valid);
        assert!(app.deliver_fem_analysis_result(
            1,
            Some(live_fem_id),
            app.workspaces.fem.fem_cfg.clone(),
            fem_res,
        ));
        assert!(app.workspaces.fem.freshness.is_current_verified());
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                .map(|n| n.status),
            Some(EvidenceStatus::Valid)
        );
        let drw_rep = crate::workspaces::drawing::regenerate_drawing_for_state(
            &mut app.workspaces.drawing,
            &app.ctrl.doc,
            app.ctrl.solid.as_ref(),
            &app.ctrl.mesh,
            app.ctrl.mesh_revision,
            &app.ctrl.mass_props,
            app.ctrl.mass_grams,
            Some(&app.ctrl.tnp_registry),
        )
        .expect("valid drawing generation");
        assert!(drw_rep.is_exportable_regular);
        app.sync_drawing_freshness();
        assert!(app
            .workspaces
            .drawing
            .last_freshness
            .as_ref()
            .is_some_and(|f| f.is_current));

        // 6. Now add a SECOND contradictory sketch + dependent ExtrudeCut on top of the valid solid:
        //    even though base ExtrudeBoss 1 still has a pre-cut solid, the invalid sketch MUST:
        //    - surface conflict constraint IDs in toast & visible red banner
        //    - immediately invalidate FEM, Evidence Graph, and 2D Drawing freshness
        //    - block FEM solve, async HLR, Drawing export, STEP AP242, and production CAD exports!
        app.create_new_sketch_on_plane(BasePlane::Top);
        let bad_sk_id = app.active_sketch_id.expect("bad sketch id");
        let conflict_cid = if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(bad_sk_id).expect("bad sk").kind
        {
            let q1 = sketch.add_point(5.0, 5.0, false);
            let q2 = sketch.add_point(15.0, 5.0, false);
            let q3 = sketch.add_point(15.0, 15.0, false);
            let q4 = sketch.add_point(5.0, 15.0, false);
            sketch.add_line(q1, q2, false);
            sketch.add_line(q2, q3, false);
            sketch.add_line(q3, q4, false);
            sketch.add_line(q4, q1, false);
            sketch.add_constraint(SketchConstraint::Fixed {
                id: 0,
                point: q1,
                x: 5.0,
                y: 5.0,
            });
            sketch.add_constraint(SketchConstraint::Horizontal {
                id: 0,
                a: q1,
                b: q2,
            });
            sketch.add_constraint(SketchConstraint::Distance {
                id: 0,
                a: q1,
                b: q2,
                value: 10.0,
            });
            sketch.add_constraint(SketchConstraint::Distance {
                id: 0,
                a: q1,
                b: q2,
                value: 30.0,
            })
        } else {
            panic!("expected Sketch");
        };
        app.ctrl.mark_tx_modified_and_rebuild();
        app.handle_ribbon_action(&ctx, RibbonAction::FinishActiveSketch);

        assert!(
            app.status_toast.contains("WARNUNG")
                && app.status_toast.contains(&format!("#{conflict_cid}")),
            "finishing invalid sketch must surface conflict ID #{conflict_cid} & warning in toast, got: {}",
            app.status_toast
        );
        assert!(app.active_invalid_sketch_gate_reason().is_some());

        // Visible red invalid-sketch banner must paint in multi-frame egui!
        let out_banner = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_status_bar(ctx);
            app.show_invalid_sketch_banner(ctx);
        });
        let painted: Vec<String> = collect_painted_texts(&out_banner)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            painted
                .iter()
                .any(|t| t.contains("Skizzen-Fehler") && t.contains(&format!("#{conflict_cid}"))),
            "invalid sketch banner must paint conflict IDs visibly, got: {painted:?}"
        );

        // FEM, Evidence Graph, Drawing, and Production Exports MUST ALL fail closed!
        assert!(
            !app.workspaces.fem.freshness.is_current_verified(),
            "FEM freshness must immediately become non-current on invalid sketch"
        );
        assert!(app.live_fem_binding().is_none());
        assert!(app.submit_async_fem_analysis().is_err());
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_GEOMETRY))
                .map(|n| n.status),
            Some(EvidenceStatus::Stale),
            "Evidence Graph NODE_GEOMETRY must be Stale while any active sketch is invalid"
        );
        assert!(
            app.workspaces
                .optimize
                .release_decision
                .as_ref()
                .is_some_and(|d| !d.release_allowed),
            "Release decision must be blocked while any active sketch is invalid"
        );
        assert!(app.live_drawing_identity().is_none());
        assert!(app.workspaces.drawing.last_freshness.is_none());
        assert!(app.submit_async_drawing_hlr().is_err());
        let blocked_svg = tmp.join("blocked_drawing.svg");
        assert!(app
            .export_drawing_to_path(
                DrawingExportFormat::Svg,
                DrawingExportPolicy::CurrentOnly,
                true,
                &blocked_svg,
            )
            .is_err());
        assert!(
            !blocked_svg.exists(),
            "blocked drawing export must NOT write any file"
        );
        let blocked_ap242 = tmp.join("blocked_ap242.step");
        assert!(app
            .export_step_ap242_to_path(&blocked_ap242, false)
            .is_err());
        assert!(!blocked_ap242.exists());
        assert!(app.export_production_cad_gate("STEP").is_err());
        assert!(app.export_production_cad_gate("STL").is_err());

        // 7. Also verify corrupting base Sketch 1 clears solid to None cleanly!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo); // remove bad_sk_id cleanly
        assert!(app.active_invalid_sketch_gate_reason().is_none());
        app.open_existing_sketch_for_edit(sk1_id);
        if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(sk1_id).expect("sk1").kind
        {
            let before = sketch.clone();
            sketch.add_constraint(SketchConstraint::Distance {
                id: 0,
                a: p1,
                b: p2,
                value: 99.0, // contradicts 50.0 mm
            });
            app.workspaces.sketch.push_undo_snapshot(before);
        }
        app.ctrl.mark_tx_modified_and_rebuild();
        app.handle_ribbon_action(&ctx, RibbonAction::FinishActiveSketch);
        assert!(
            app.ctrl.solid.is_none(),
            "invalid base sketch must prevent ExtrudeBoss from emitting any solid"
        );
        assert!(app.active_invalid_sketch_gate_reason().is_some());
        assert!(app.export_production_cad_gate("STEP").is_err());

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn c14_app_preview_ghost_freshness_invalidation_and_click_to_commit_parity() {
        let ctx = egui::Context::default();
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_c14_app_preview_parity_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");

        // Start with valid 40x20 mm sketch (no solid yet)
        let (sk_rect, _, _, _) = c14_make_40x20_rect_sketch();
        let mut doc = PartDocument::empty("C14_PreviewParity");
        let sk1_id = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_rect,
            },
        );
        let mut app = HainbuchCadApp::new_headless_for_test(doc);
        assert!(app.ctrl.solid.is_none());

        // 1. Start ExtrudeBoss (10 mm): verify fresh ghost mesh & exact Preview-vs-Commit parity!
        app.start_feature_command(PendingFeatureType::ExtrudeBoss);
        if let Some(ref mut cmd) = app.pending_cmd {
            if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut cmd.kind {
                *depth_mm = 10.0;
            }
            cmd.mark_dirty();
            // Immediately after mark_dirty(), stale ghost MUST NEVER be returned!
            assert!(!cmd.is_preview_current());
            assert!(cmd.preview_is_stale_or_computing());
        }
        assert!(
            app.viewport_ghost_preview().0.is_none(),
            "viewport_ghost_preview must NEVER expose a stale/dirty ghost"
        );

        // Finalize preview deterministically across the 60ms debounce window (zero sleep!)
        if let Some(ref mut cmd) = app.pending_cmd {
            let t0 = std::time::Instant::now();
            let debouncing = cmd.update_preview_if_needed_with_tnp_at(
                &app.ctrl.doc,
                &app.ctrl.resolved_planes,
                app.ctrl.solid.as_ref(),
                Some(&app.ctrl.mesh),
                Some(&app.ctrl.tnp_registry),
                t0,
            );
            if debouncing {
                assert!(!cmd.is_preview_current());
                let _ = cmd.update_preview_if_needed_with_tnp_at(
                    &app.ctrl.doc,
                    &app.ctrl.resolved_planes,
                    app.ctrl.solid.as_ref(),
                    Some(&app.ctrl.mesh),
                    Some(&app.ctrl.tnp_registry),
                    t0 + std::time::Duration::from_millis(80),
                );
            }
            assert!(cmd.is_preview_current());
        }
        let (fresh_ghost, _, _) = app.viewport_ghost_preview();
        assert!(fresh_ghost.is_some(), "fresh preview must yield ghost mesh");
        let preview_mp = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_mass_props)
            .expect("preview mass_props");
        let preview_sha = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_brep_sha256.clone())
            .expect("preview brep sha256");
        let preview_face_ids: Vec<u32> = fresh_ghost
            .as_ref()
            .expect("ghost")
            .faces
            .iter()
            .map(|f| f.id)
            .collect();
        let preview_tnp_count = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_tnp_registry.as_ref())
            .map(|r| r.face_fingerprints.len())
            .unwrap_or(0);

        // Commit ExtrudeBoss -> exact OCCT B-Rep parity with Preview!
        app.commit_pending_feature();
        assert!(app.pending_cmd.is_none());
        assert!((app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2);
        assert!((app.ctrl.mass_props.volume_mm3 - preview_mp.volume_mm3).abs() < 1e-3);
        for axis in 0..3 {
            assert!((app.ctrl.mass_props.bbox_min[axis] - preview_mp.bbox_min[axis]).abs() < 1e-3);
            assert!((app.ctrl.mass_props.bbox_max[axis] - preview_mp.bbox_max[axis]).abs() < 1e-3);
        }
        let committed_sha = app
            .ctrl
            .solid
            .as_ref()
            .expect("committed solid")
            .canonical_brep_sha256()
            .expect("canonical brep sha");
        assert_eq!(
            committed_sha, preview_sha,
            "Extrude Preview vs Commit B-Rep SHA must match"
        );
        let committed_face_ids: Vec<u32> = app.ctrl.mesh.faces.iter().map(|f| f.id).collect();
        assert_eq!(
            committed_face_ids, preview_face_ids,
            "FaceIDs must match preview"
        );
        assert_eq!(
            app.ctrl.tnp_registry.face_fingerprints.len(),
            preview_tnp_count,
            "TNP face fingerprint count must match preview"
        );

        // 2. Preview cancellation & invalidation on Cancel, Escape, Undo, Redo, and File Switch!
        app.start_feature_command(PendingFeatureType::Chamfer);
        assert!(app.pending_cmd.is_some());
        app.handle_property_action(&ctx, PropertyAction::CancelPendingFeature);
        assert!(app.pending_cmd.is_none());

        app.start_feature_command(PendingFeatureType::Fillet);
        assert!(app.pending_cmd.is_some());
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!(
            app.pending_cmd.is_none(),
            "Undo must immediately cancel any active pending_cmd"
        );
        assert!(app.ctrl.solid.is_none());

        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert!((app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2);

        // Save valid part to temp .hcad, start a pending command, then open file -> pending_cmd cleared!
        let saved_hcad = tmp.join("parity_box.hcad");
        app.save_hcad_to_path(&saved_hcad).expect("save hcad");
        app.start_feature_command(PendingFeatureType::Fillet);
        assert!(app.pending_cmd.is_some());
        app.open_part_or_project_path(&saved_hcad);
        assert!(
            app.pending_cmd.is_none(),
            "Document switch / open must immediately cancel active pending_cmd"
        );

        // 3. Impossible Fillet (R50 mm on 40x20x10 mm box) -> click-to-commit fails closed,
        //    atomic rollback leaves doc, Undo/Redo stacks, mesh_revision, and solid 100% untouched!
        let pre_doc_hash = hainbuch_core::evidence::ContentHash::from_json(&app.ctrl.doc).0;
        let pre_undo_labels = app.ctrl.undo_labels.clone();
        let pre_redo_labels = app.ctrl.redo_labels.clone();
        let pre_mesh_rev = app.ctrl.mesh_revision;
        let pre_vol = app.ctrl.mass_props.volume_mm3;
        let pre_sha = app
            .ctrl
            .solid
            .as_ref()
            .expect("solid")
            .canonical_brep_sha256()
            .expect("sha");

        let all_edges: Vec<u32> = app.ctrl.mesh.edges.iter().map(|e| e.id).collect();
        app.selection.selected_edges = vec![all_edges[0]];
        app.start_feature_command(PendingFeatureType::Fillet);
        if let Some(ref mut cmd) = app.pending_cmd {
            if let FeatureKind::Fillet { radius_mm, .. } = &mut cmd.kind {
                *radius_mm = 50.0; // impossible on 10 mm thick box!
            }
            cmd.mark_dirty();
            // Even without waiting for async preview to settle, clicking OK MUST fail closed!
            assert!(cmd.preview_is_stale_or_computing());
        }
        app.commit_pending_feature();
        assert!(app.pending_cmd.is_none());
        assert!(
            app.status_toast.contains("atomarer Rollback")
                || app.status_toast.contains("konnte nicht"),
            "impossible Fillet commit must report clear rollback error, got: {}",
            app.status_toast
        );
        assert_eq!(
            hainbuch_core::evidence::ContentHash::from_json(&app.ctrl.doc).0,
            pre_doc_hash,
            "impossible Fillet rollback must leave ctrl.doc 100% untouched"
        );
        assert_eq!(app.ctrl.undo_labels, pre_undo_labels);
        assert_eq!(app.ctrl.redo_labels, pre_redo_labels);
        assert_eq!(app.ctrl.mesh_revision, pre_mesh_rev);
        assert!((app.ctrl.mass_props.volume_mm3 - pre_vol).abs() < 1e-6);
        assert_eq!(
            app.ctrl
                .solid
                .as_ref()
                .expect("solid")
                .canonical_brep_sha256()
                .expect("sha"),
            pre_sha
        );

        // 4. Valid Fillet R2 mm committed WHILE preview is still dirty/pending -> commits exact
        //    OCCT B-Rep matching a fresh preview (analytical volume, bounds, FaceIDs, TNP)!
        app.start_feature_command(PendingFeatureType::Fillet);
        if let Some(ref mut cmd) = app.pending_cmd {
            if let FeatureKind::Fillet { radius_mm, .. } = &mut cmd.kind {
                *radius_mm = 2.0;
            }
            cmd.mark_dirty();
            let t0 = std::time::Instant::now();
            if cmd.update_preview_if_needed_with_tnp_at(
                &app.ctrl.doc,
                &app.ctrl.resolved_planes,
                app.ctrl.solid.as_ref(),
                Some(&app.ctrl.mesh),
                Some(&app.ctrl.tnp_registry),
                t0,
            ) {
                let _ = cmd.update_preview_if_needed_with_tnp_at(
                    &app.ctrl.doc,
                    &app.ctrl.resolved_planes,
                    app.ctrl.solid.as_ref(),
                    Some(&app.ctrl.mesh),
                    Some(&app.ctrl.tnp_registry),
                    t0 + std::time::Duration::from_millis(80),
                );
            }
            assert!(cmd.is_preview_current());
        }
        let fil_preview_mp = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_mass_props)
            .expect("fillet preview mass_props");
        let fil_preview_sha = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_brep_sha256.clone())
            .expect("fillet preview sha");
        let fil_preview_faces: Vec<u32> = app
            .viewport_ghost_preview()
            .0
            .expect("fresh fillet ghost")
            .faces
            .iter()
            .map(|f| f.id)
            .collect();
        // Mark dirty again right before clicking OK to simulate mid-debounce click-to-commit!
        if let Some(ref mut cmd) = app.pending_cmd {
            cmd.mark_dirty();
        }
        assert!(app.viewport_ghost_preview().0.is_none());
        app.commit_pending_feature();
        assert!((app.ctrl.mass_props.volume_mm3 - fil_preview_mp.volume_mm3).abs() < 1e-3);
        assert_eq!(
            app.ctrl
                .solid
                .as_ref()
                .expect("filleted solid")
                .canonical_brep_sha256()
                .expect("sha"),
            fil_preview_sha
        );
        assert_eq!(
            app.ctrl.mesh.faces.iter().map(|f| f.id).collect::<Vec<_>>(),
            fil_preview_faces
        );
        // Reference sk1_id cleanly to verify original sketch remains intact
        assert!(app.ctrl.doc.feature(sk1_id).is_some());

        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Helper: executes a single headless `egui::Context::run` frame of the Sketch2D workspace
    /// through the exact same CentralPanel wiring used by `HainbuchCadApp::update`.
    fn c14_run_sketch2d_frame(
        ctx: &egui::Context,
        app: &mut HainbuchCadApp,
        raw: egui::RawInput,
    ) -> egui::FullOutput {
        let mut changed = false;
        let out = ctx.run(raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                changed = crate::workspaces::sketch_2d::ui_sketch_canvas(
                    &mut app.workspaces.sketch,
                    ui,
                    &mut app.ctrl.doc,
                    app.active_sketch_id,
                    app.ctrl.solid.as_ref(),
                    &app.ctrl.resolved_planes,
                    &app.ctrl.mesh,
                    &app.selection.selected_faces,
                    &app.selection.selected_edges,
                );
            });
            app.show_status_bar(ctx);
        });
        if changed {
            if app.ctrl.in_transaction() {
                app.ctrl.mark_tx_modified_and_rebuild();
            } else {
                app.ctrl.dirty = true;
                app.ctrl.rebuild();
            }
            app.sync_fem_and_evidence_freshness();
        }
        out
    }

    /// Helper: executes a single headless `egui::Context::run` frame of the unified Left Manager
    /// (FeatureManager / PropertyManager) + Status Bar + Banners to drive real PropertyManager OK /
    /// Cancel / Uebernehmen buttons without needing GPU wgpu context.
    fn c14_run_property_manager_frame(
        ctx: &egui::Context,
        app: &mut HainbuchCadApp,
        raw: egui::RawInput,
    ) -> egui::FullOutput {
        let mut tree_act = FeatureTreeAction::None;
        let mut prop_act = PropertyAction::None;
        let out = ctx.run(raw, |ctx| {
            app.handle_shortcuts(ctx);
            app.show_status_bar(ctx);
            app.show_project_open_notice_banner(ctx);
            app.show_invalid_sketch_banner(ctx);
            let mgr_out = draw_left_manager_panel(
                ctx,
                &mut app.ctrl,
                &mut app.panels,
                &mut app.tree_state,
                &mut app.pending_cmd,
                &app.selection,
                &mut app.section,
                &mut app.config_state,
                &mut app.dimxpert,
            );
            tree_act = mgr_out.tree_action;
            prop_act = mgr_out.prop_action;
        });
        app.handle_tree_action(tree_act);
        app.handle_property_action(ctx, prop_act);
        out
    }

    /// Helper: hashes all files in `examples/` (read-only) to prove zero mutations to repository examples.
    fn c14_snapshot_examples_sha256() -> std::collections::BTreeMap<String, String> {
        let manifest_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let examples_dir = manifest_dir
            .parent()
            .and_then(|p| p.parent())
            .expect("workspace root")
            .join("examples");
        let mut map = std::collections::BTreeMap::new();
        let entries = std::fs::read_dir(&examples_dir).expect("read examples dir");
        for entry in entries {
            let entry = entry.expect("dir entry");
            let path = entry.path();
            if path.is_file() {
                let bytes = std::fs::read(&path).expect("read example file");
                let digest = hainbuch_core::evidence::ContentHash::from_bytes(&bytes).0;
                let fname = entry.file_name().to_string_lossy().to_string();
                map.insert(fname, digest);
            }
        }
        assert!(
            !map.is_empty(),
            "examples directory must exist and contain read-only reference parts"
        );
        map
    }

    /// Cycle 14 Priority 4 — Full Integrated Normal Manual CAD Workflow (Real Multi-Frame
    /// `egui::Context::run`, ZERO AI/MCP!):
    /// Empty PartDocument -> Sketch on Top plane (40x20 mm FullyDefined, 0 DOF, 1 atomic Undo) ->
    /// Extrude 10 mm (8,000 mm^3, 40x20x10 mm bounds, Preview vs Commit parity) ->
    /// Re-open Sketch (No-op=0 Undo, Escape=0 Undo, contradictory dim rejected, multi-frame 40->50 mm
    /// edit -> 10,000 mm^3, 1 CAD Undo -> 8,000 mm^3, Redo -> 10,000 mm^3) ->
    /// Second Sketch Ø10 mm through-cut (exact analytical 9,214.60 mm^3 & TNP continuity) ->
    /// Fillet R2 mm on all 4 vertical corners (Preview vs Commit parity + analytical 9,180.27 mm^3) +
    /// Impossible Fillet R50 mm fail-closed rollback + Escape cancel of pending Chamfer ->
    /// Upstream Extrude depth edit 10 -> 14 mm (TNP survival of Cut & Fillet, analytical 12,852.37 mm^3,
    /// Undo/Redo round-trip) -> Cycle 13 safe Save/Reopen to disposable .hcad & .hcproj +
    /// read-only `examples/` SHA-256 invariance + real multi-frame widget/keyboard/error-banner checks.
    #[test]
    fn c14_p4_integrated_manual_cad_workflow_multiframe_egui_e2e() {
        let examples_before = c14_snapshot_examples_sha256();
        let ctx = egui::Context::default();
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_c14_p4_manual_cad_e2e_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");

        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Cycle14_Platte"));
        app.panels.unit_system = crate::ui::UnitSystem::Mm;
        crate::ui::i18n::set_active_unit_system(crate::ui::UnitSystem::Mm);
        assert!(app.ctrl.solid.is_none());
        assert_eq!(app.ctrl.undo_labels.len(), 0);

        // ------------------------------------------------------------------
        // STEP 1: New Sketch on Top plane -> 40x20 mm Rectangle -> Smart Dim
        //         via real multi-frame egui -> FullyDefined (0 DOF) -> Finish (1 Undo)
        // ------------------------------------------------------------------
        app.create_new_sketch_on_plane(BasePlane::Top);
        let sk1_id = app.active_sketch_id.expect("sk1 id");
        assert_eq!(app.center_mode, CenterMode::Sketch2D);

        if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(sk1_id).expect("sk1").kind
        {
            app.workspaces.sketch.set_tool(SketchTool::Rectangle2Pt);
            assert!(!app
                .workspaces
                .sketch
                .handle_click(sketch, 0.0, 0.0, 1.5, false));
            assert!(app
                .workspaces
                .sketch
                .handle_click(sketch, 35.0, 18.0, 1.5, false));
            app.workspaces.sketch.set_tool(SketchTool::SmartDimension);
            // Click bottom edge -> opens SmartDimPrompt
            app.workspaces
                .sketch
                .handle_click(sketch, 17.5, 0.0, 2.5, false);
        }
        assert!(app.workspaces.sketch.dim_prompt.is_some());
        // Multi-frame egui: focus opens -> type "4", "0" -> press Enter!
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, egui::RawInput::default());
        for ch in ["4", "0"] {
            let mut raw = egui::RawInput::default();
            raw.events.push(egui::Event::Text(ch.to_string()));
            let _ = c14_run_sketch2d_frame(&ctx, &mut app, raw);
        }
        let mut enter_raw = egui::RawInput::default();
        enter_raw.events.push(egui::Event::Key {
            key: egui::Key::Enter,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, enter_raw);
        assert!(app.workspaces.sketch.dim_prompt.is_none());

        // Click right edge -> SmartDimPrompt -> type "2", "0" -> Enter!
        if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(sk1_id).expect("sk1").kind
        {
            app.workspaces
                .sketch
                .handle_click(sketch, 40.0, 9.0, 2.5, false);
        }
        assert!(app.workspaces.sketch.dim_prompt.is_some());
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, egui::RawInput::default());
        for ch in ["2", "0"] {
            let mut raw = egui::RawInput::default();
            raw.events.push(egui::Event::Text(ch.to_string()));
            let _ = c14_run_sketch2d_frame(&ctx, &mut app, raw);
        }
        let mut enter_raw = egui::RawInput::default();
        enter_raw.events.push(egui::Event::Key {
            key: egui::Key::Enter,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, enter_raw);
        assert!(app.workspaces.sketch.dim_prompt.is_none());

        let width_cid =
            if let FeatureKind::Sketch { sketch, .. } =
                &mut app.ctrl.doc.feature_mut(sk1_id).expect("sk1").kind
            {
                let rep = sketch.solve();
                assert_eq!(rep.status, SolveStatus::FullyDefined);
                assert_eq!(rep.degrees_of_freedom, 0);
                sketch
                    .constraints
                    .iter()
                    .find_map(|c| match *c {
                        hainbuch_sketch::SketchConstraint::Distance { id, value, .. }
                        | hainbuch_sketch::SketchConstraint::HorizontalDistance {
                            id, value, ..
                        } if (value - 40.0).abs() < 1e-6 => Some(id),
                        _ => None,
                    })
                    .expect("40 mm width constraint id")
            } else {
                panic!("expected Sketch");
            };

        app.handle_ribbon_action(&ctx, RibbonAction::FinishActiveSketch);
        assert_eq!(app.center_mode, CenterMode::Viewport3D);
        assert_eq!(
            app.ctrl.undo_labels.len(),
            1,
            "Finishing new 40x20 sketch must push EXACTLY 1 atomic CAD Undo"
        );

        // ------------------------------------------------------------------
        // STEP 2: ExtrudeBoss 10 mm -> 8,000.0 mm^3 & 40x20x10 mm bounds ->
        //         Preview vs Commit parity + click real OK button in egui
        // ------------------------------------------------------------------
        app.start_feature_command(PendingFeatureType::ExtrudeBoss);
        if let Some(ref mut cmd) = app.pending_cmd {
            if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut cmd.kind {
                *depth_mm = 10.0;
            }
            cmd.mark_dirty();
            let t0 = std::time::Instant::now();
            if cmd.update_preview_if_needed_with_tnp_at(
                &app.ctrl.doc,
                &app.ctrl.resolved_planes,
                app.ctrl.solid.as_ref(),
                Some(&app.ctrl.mesh),
                Some(&app.ctrl.tnp_registry),
                t0,
            ) {
                let _ = cmd.update_preview_if_needed_with_tnp_at(
                    &app.ctrl.doc,
                    &app.ctrl.resolved_planes,
                    app.ctrl.solid.as_ref(),
                    Some(&app.ctrl.mesh),
                    Some(&app.ctrl.tnp_registry),
                    t0 + std::time::Duration::from_millis(80),
                );
            }
            assert!(cmd.is_preview_current());
        }
        let extrude_preview_mp = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_mass_props)
            .expect("extrude preview mass_props");
        let extrude_preview_sha = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_brep_sha256.clone())
            .expect("extrude preview sha");
        let extrude_preview_faces: Vec<u32> = app
            .viewport_ghost_preview()
            .0
            .expect("fresh extrude ghost")
            .faces
            .iter()
            .map(|f| f.id)
            .collect();
        let extrude_preview_tnp = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_tnp_registry.as_ref())
            .map(|r| r.face_fingerprints.len())
            .unwrap_or(0);

        // Click real "OK" button inside PropertyManager via egui::Context::run!
        let out_pm = c14_run_property_manager_frame(&ctx, &mut app, egui::RawInput::default());
        let ok_rect = find_button_rect(&out_pm, "OK");
        let _ = c14_run_property_manager_frame(&ctx, &mut app, click_raw_input(ok_rect.center()));
        assert!(
            app.pending_cmd.is_none(),
            "clicking OK must commit pending ExtrudeBoss"
        );
        let boss_fid = app
            .tree_state
            .selected_feature
            .expect("committed ExtrudeBoss fid");
        assert!((app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2);
        assert!((app.ctrl.mass_props.volume_mm3 - extrude_preview_mp.volume_mm3).abs() < 1e-3);
        let mut sorted_dims = [
            app.ctrl.mass_props.bbox_max[0] - app.ctrl.mass_props.bbox_min[0],
            app.ctrl.mass_props.bbox_max[1] - app.ctrl.mass_props.bbox_min[1],
            app.ctrl.mass_props.bbox_max[2] - app.ctrl.mass_props.bbox_min[2],
        ];
        sorted_dims.sort_by(f64::total_cmp);
        assert!((sorted_dims[0] - 10.0).abs() < 1e-3);
        assert!((sorted_dims[1] - 20.0).abs() < 1e-3);
        assert!((sorted_dims[2] - 40.0).abs() < 1e-3);
        assert_eq!(
            app.ctrl
                .solid
                .as_ref()
                .expect("extrude solid")
                .canonical_brep_sha256()
                .expect("sha"),
            extrude_preview_sha
        );
        assert_eq!(
            app.ctrl.mesh.faces.iter().map(|f| f.id).collect::<Vec<_>>(),
            extrude_preview_faces
        );
        assert_eq!(
            app.ctrl.tnp_registry.face_fingerprints.len(),
            extrude_preview_tnp
        );
        assert_eq!(app.ctrl.undo_labels.len(), 2);

        // ------------------------------------------------------------------
        // STEP 3: Re-open Sketch1 -> No-op=0 Undo -> Escape=0 Undo ->
        //         Contradictory dim rejected -> Multi-frame egui 40 -> 50 mm ->
        //         Finish -> 10,000 mm^3 -> 1 CAD Undo (8,000) -> Redo (10,000)
        // ------------------------------------------------------------------
        // 3a. No-op open + idle frame + Finish => 0 extra Undo!
        app.open_existing_sketch_for_edit(sk1_id);
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, egui::RawInput::default());
        app.handle_ribbon_action(&ctx, RibbonAction::FinishActiveSketch);
        assert_eq!(
            app.ctrl.undo_labels.len(),
            2,
            "No-op re-open + finish must push 0 CAD Undo entries"
        );

        // 3b. Re-open Sketch1 -> click dimension chip "D#{width_cid}=40.000 mm" -> type "9","9" -> Escape!
        app.open_existing_sketch_for_edit(sk1_id);
        let out_sk0 = c14_run_sketch2d_frame(&ctx, &mut app, egui::RawInput::default());
        let chip_prefix = format!("D#{width_cid}=");
        let chip_rect = collect_painted_texts(&out_sk0)
            .into_iter()
            .find(|(t, _)| t.starts_with(&chip_prefix))
            .unwrap_or_else(|| panic!("dimension chip '{chip_prefix}...' not painted"))
            .1;
        // Click chip to begin inline text edit
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, click_raw_input(chip_rect.center()));
        // Render frame so TextEdit focuses & selects all text
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, egui::RawInput::default());
        for ch in ["9", "9"] {
            let mut raw = egui::RawInput::default();
            raw.events.push(egui::Event::Text(ch.to_string()));
            let _ = c14_run_sketch2d_frame(&ctx, &mut app, raw);
        }
        let mut esc_raw = egui::RawInput::default();
        esc_raw.events.push(egui::Event::Key {
            key: egui::Key::Escape,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, esc_raw);
        assert!(app.workspaces.sketch.active_dim_edit.is_none());
        assert!(
            !app.workspaces.sketch.can_undo(),
            "Escape during multi-frame dimension edit must push 0 local sketch Undo"
        );
        assert!(
            (app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2,
            "Escape during dimension edit must keep 8,000 mm^3 untouched"
        );

        // 3c. Contradictory second driving dimension (60 mm on 40 mm edge) via SmartDimension -> rejected!
        if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(sk1_id).expect("sk1").kind
        {
            app.workspaces.sketch.set_tool(SketchTool::SmartDimension);
            app.workspaces
                .sketch
                .handle_click(sketch, 20.0, 0.0, 2.5, false);
        }
        assert!(app.workspaces.sketch.dim_prompt.is_some());
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, egui::RawInput::default());
        for ch in ["6", "0"] {
            let mut raw = egui::RawInput::default();
            raw.events.push(egui::Event::Text(ch.to_string()));
            let _ = c14_run_sketch2d_frame(&ctx, &mut app, raw);
        }
        let mut enter_raw = egui::RawInput::default();
        enter_raw.events.push(egui::Event::Key {
            key: egui::Key::Enter,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let out_conflict = c14_run_sketch2d_frame(&ctx, &mut app, enter_raw);
        assert!(
            app.workspaces
                .sketch
                .dim_prompt
                .as_ref()
                .and_then(|p| p.error_msg.as_ref())
                .is_some()
                || app.workspaces.sketch.last_feedback.is_some(),
            "contradictory 60 mm dimension on 40 mm edge must be rejected with clear feedback"
        );
        // Dismiss rejected prompt with Escape and verify valid 40 mm state preserved with 0 local Undo
        let mut esc_prompt = egui::RawInput::default();
        esc_prompt.events.push(egui::Event::Key {
            key: egui::Key::Escape,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, esc_prompt);
        let _ = out_conflict;
        assert!(!app.workspaces.sketch.can_undo());
        assert!((app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2);

        // 3d. Real multi-frame edit width 40 -> 50 mm + Enter -> Finish -> 10,000 mm^3!
        let out_sk1 = c14_run_sketch2d_frame(&ctx, &mut app, egui::RawInput::default());
        let chip_rect_2 = collect_painted_texts(&out_sk1)
            .into_iter()
            .find(|(t, _)| t.starts_with(&chip_prefix))
            .expect("width chip before 50 mm edit")
            .1;
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, click_raw_input(chip_rect_2.center()));
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, egui::RawInput::default());
        for ch in ["5", "0"] {
            let mut raw = egui::RawInput::default();
            raw.events.push(egui::Event::Text(ch.to_string()));
            let _ = c14_run_sketch2d_frame(&ctx, &mut app, raw);
        }
        let mut enter_50 = egui::RawInput::default();
        enter_50.events.push(egui::Event::Key {
            key: egui::Key::Enter,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = c14_run_sketch2d_frame(&ctx, &mut app, enter_50);
        assert!(app.workspaces.sketch.active_dim_edit.is_none());
        assert!(app.workspaces.sketch.can_undo());

        app.handle_ribbon_action(&ctx, RibbonAction::FinishActiveSketch);
        assert_eq!(app.center_mode, CenterMode::Viewport3D);
        assert_eq!(
            app.ctrl.undo_labels.len(),
            3,
            "Multi-frame 40->50 mm sketch edit + Finish must add EXACTLY 1 atomic CAD Undo"
        );
        assert!(
            (app.ctrl.mass_props.volume_mm3 - 10_000.0).abs() < 1e-2,
            "expected 10,000 mm^3 after 40->50 mm edit, got {}",
            app.ctrl.mass_props.volume_mm3
        );

        // 1 CAD Undo -> 8,000 mm^3; 1 CAD Redo -> 10,000 mm^3!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!((app.ctrl.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2);
        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert!((app.ctrl.mass_props.volume_mm3 - 10_000.0).abs() < 1e-2);

        // ------------------------------------------------------------------
        // STEP 4: Second Sketch Ø10 mm centered at (25, 10) + ExtrudeCut Through-All ->
        //         Exact analytical cut volume (10,000 - pi*5^2*10 ~= 9,214.60 mm^3) & TNP
        // ------------------------------------------------------------------
        app.create_new_sketch_on_plane(BasePlane::Top);
        let sk2_id = app.active_sketch_id.expect("sk2 id");
        if let FeatureKind::Sketch { sketch, .. } =
            &mut app.ctrl.doc.feature_mut(sk2_id).expect("sk2").kind
        {
            let c_id = sketch.add_circle(25.0, 10.0, 5.0, false);
            let center_id = sketch
                .entities
                .iter()
                .find_map(|e| match e {
                    hainbuch_sketch::SketchEntity::Circle { id, center, .. } if *id == c_id => {
                        Some(*center)
                    }
                    _ => None,
                })
                .expect("circle center");
            sketch.add_constraint(hainbuch_sketch::SketchConstraint::Fixed {
                id: 0,
                point: center_id,
                x: 25.0,
                y: 10.0,
            });
            sketch.add_constraint(hainbuch_sketch::SketchConstraint::Radius {
                id: 0,
                circle: c_id,
                value: 5.0,
            });
            let rep = sketch.solve();
            assert_eq!(rep.status, SolveStatus::FullyDefined);
            assert_eq!(rep.degrees_of_freedom, 0);
        }
        app.ctrl.mark_tx_modified_and_rebuild();
        app.handle_ribbon_action(&ctx, RibbonAction::FinishActiveSketch);

        app.start_feature_command(PendingFeatureType::ExtrudeCut);
        if let Some(ref mut cmd) = app.pending_cmd {
            if let FeatureKind::ExtrudeCut {
                sketch_id,
                through_all,
                ..
            } = &mut cmd.kind
            {
                *sketch_id = sk2_id;
                *through_all = true;
            }
            cmd.mark_dirty();
            let t0 = std::time::Instant::now();
            if cmd.update_preview_if_needed_with_tnp_at(
                &app.ctrl.doc,
                &app.ctrl.resolved_planes,
                app.ctrl.solid.as_ref(),
                Some(&app.ctrl.mesh),
                Some(&app.ctrl.tnp_registry),
                t0,
            ) {
                let _ = cmd.update_preview_if_needed_with_tnp_at(
                    &app.ctrl.doc,
                    &app.ctrl.resolved_planes,
                    app.ctrl.solid.as_ref(),
                    Some(&app.ctrl.mesh),
                    Some(&app.ctrl.tnp_registry),
                    t0 + std::time::Duration::from_millis(80),
                );
            }
            assert!(cmd.is_preview_current());
        }
        let cut_preview_mp = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_mass_props)
            .expect("cut preview mass_props");
        let cut_preview_sha = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_brep_sha256.clone())
            .expect("cut preview sha");
        let out_cut_pm = c14_run_property_manager_frame(&ctx, &mut app, egui::RawInput::default());
        let ok_cut_rect = find_button_rect(&out_cut_pm, "OK");
        let _ =
            c14_run_property_manager_frame(&ctx, &mut app, click_raw_input(ok_cut_rect.center()));
        assert!(app.pending_cmd.is_none());

        let expected_cut_vol = 10_000.0 - std::f64::consts::PI * 25.0 * 10.0;
        assert!(
            (app.ctrl.mass_props.volume_mm3 - expected_cut_vol).abs() < 0.05,
            "expected analytical through-hole volume {expected_cut_vol:.3}, got {:.3}",
            app.ctrl.mass_props.volume_mm3
        );
        assert!((app.ctrl.mass_props.volume_mm3 - cut_preview_mp.volume_mm3).abs() < 1e-3);
        assert_eq!(
            app.ctrl
                .solid
                .as_ref()
                .expect("cut solid")
                .canonical_brep_sha256()
                .expect("sha"),
            cut_preview_sha
        );
        assert!(
            app.ctrl
                .mesh
                .faces
                .iter()
                .any(|f| f.is_cylindrical && (f.radius_mm - 5.0).abs() < 1e-2),
            "Ø10 mm cylindrical bore face must be present with R=5 mm"
        );
        assert_eq!(app.ctrl.mesh.faces.len(), 7); // 6 outer box faces + 1 cylindrical bore face

        // ------------------------------------------------------------------
        // STEP 5: Fillet R2 mm on all 4 vertical corner edges -> Preview vs Commit
        //         parity + exact analytical volume + Impossible Fillet R50 mm rollback
        //         + Escape cancel on pending Chamfer
        // ------------------------------------------------------------------
        let vertical_corner_edges: Vec<u32> = app
            .ctrl
            .mesh
            .edges
            .iter()
            .filter(|e| !e.is_circular && (e.length_mm - 10.0).abs() < 0.05)
            .map(|e| e.id)
            .collect();
        assert_eq!(
            vertical_corner_edges.len(),
            4,
            "50x20x10 plate must have exactly 4 vertical outer corner edges of length 10 mm"
        );
        app.selection.selected_edges = vertical_corner_edges.clone();
        app.start_feature_command(PendingFeatureType::Fillet);
        if let Some(ref mut cmd) = app.pending_cmd {
            if let FeatureKind::Fillet { radius_mm, .. } = &mut cmd.kind {
                *radius_mm = 2.0;
            }
            cmd.mark_dirty();
            let t0 = std::time::Instant::now();
            if cmd.update_preview_if_needed_with_tnp_at(
                &app.ctrl.doc,
                &app.ctrl.resolved_planes,
                app.ctrl.solid.as_ref(),
                Some(&app.ctrl.mesh),
                Some(&app.ctrl.tnp_registry),
                t0,
            ) {
                let _ = cmd.update_preview_if_needed_with_tnp_at(
                    &app.ctrl.doc,
                    &app.ctrl.resolved_planes,
                    app.ctrl.solid.as_ref(),
                    Some(&app.ctrl.mesh),
                    Some(&app.ctrl.tnp_registry),
                    t0 + std::time::Duration::from_millis(80),
                );
            }
            assert!(cmd.is_preview_current());
        }
        let fil_preview_mp = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_mass_props)
            .expect("fillet preview mass_props");
        let fil_preview_sha = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_brep_sha256.clone())
            .expect("fillet preview sha");
        let fil_preview_faces: Vec<u32> = app
            .viewport_ghost_preview()
            .0
            .expect("fresh fillet ghost")
            .faces
            .iter()
            .map(|f| f.id)
            .collect();
        let fil_preview_tnp = app
            .pending_cmd
            .as_ref()
            .and_then(|c| c.preview_tnp_registry.as_ref())
            .map(|r| r.face_fingerprints.len())
            .unwrap_or(0);

        let out_fil_pm = c14_run_property_manager_frame(&ctx, &mut app, egui::RawInput::default());
        let ok_fil_rect = find_button_rect(&out_fil_pm, "OK");
        let _ =
            c14_run_property_manager_frame(&ctx, &mut app, click_raw_input(ok_fil_rect.center()));
        assert!(app.pending_cmd.is_none());

        let expected_fillet_vol_10 = expected_cut_vol - 4.0 * (4.0 - std::f64::consts::PI) * 10.0;
        assert!(
            (app.ctrl.mass_props.volume_mm3 - expected_fillet_vol_10).abs() < 0.05,
            "expected analytical filleted volume {expected_fillet_vol_10:.3}, got {:.3}",
            app.ctrl.mass_props.volume_mm3
        );
        assert!((app.ctrl.mass_props.volume_mm3 - fil_preview_mp.volume_mm3).abs() < 1e-3);
        assert_eq!(
            app.ctrl
                .solid
                .as_ref()
                .expect("fillet solid")
                .canonical_brep_sha256()
                .expect("sha"),
            fil_preview_sha
        );
        assert_eq!(
            app.ctrl.mesh.faces.iter().map(|f| f.id).collect::<Vec<_>>(),
            fil_preview_faces
        );
        assert_eq!(
            app.ctrl.tnp_registry.face_fingerprints.len(),
            fil_preview_tnp
        );
        assert!(app.ctrl.diagnostics.is_empty());

        // Impossible Fillet R50 mm -> real PropertyManager OK click -> fail-closed rollback!
        let pre_fail_hash = hainbuch_core::evidence::ContentHash::from_json(&app.ctrl.doc).0;
        let pre_fail_undo = app.ctrl.undo_labels.clone();
        let pre_fail_redo = app.ctrl.redo_labels.clone();
        let pre_fail_rev = app.ctrl.mesh_revision;
        let pre_fail_vol = app.ctrl.mass_props.volume_mm3;
        app.selection.selected_edges = vec![app.ctrl.mesh.edges[0].id];
        app.start_feature_command(PendingFeatureType::Fillet);
        if let Some(ref mut cmd) = app.pending_cmd {
            if let FeatureKind::Fillet { radius_mm, .. } = &mut cmd.kind {
                *radius_mm = 50.0;
            }
            cmd.mark_dirty();
        }
        let out_bad_fil = c14_run_property_manager_frame(&ctx, &mut app, egui::RawInput::default());
        let ok_bad_rect = find_button_rect(&out_bad_fil, "OK");
        let _ =
            c14_run_property_manager_frame(&ctx, &mut app, click_raw_input(ok_bad_rect.center()));
        assert!(app.pending_cmd.is_none());
        assert_eq!(
            hainbuch_core::evidence::ContentHash::from_json(&app.ctrl.doc).0,
            pre_fail_hash
        );
        assert_eq!(app.ctrl.undo_labels, pre_fail_undo);
        assert_eq!(app.ctrl.redo_labels, pre_fail_redo);
        assert_eq!(app.ctrl.mesh_revision, pre_fail_rev);
        assert!((app.ctrl.mass_props.volume_mm3 - pre_fail_vol).abs() < 1e-6);

        // Escape shortcut cancels a pending Chamfer command cleanly via real egui frame!
        app.start_feature_command(PendingFeatureType::Chamfer);
        assert!(app.pending_cmd.is_some());
        let mut esc_cmd_raw = egui::RawInput::default();
        esc_cmd_raw.events.push(egui::Event::Key {
            key: egui::Key::Escape,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = c14_run_property_manager_frame(&ctx, &mut app, esc_cmd_raw);
        assert!(
            app.pending_cmd.is_none(),
            "Escape key in egui must cancel active pending feature command"
        );
        assert!(app.status_toast.contains("abgebrochen"));

        // ------------------------------------------------------------------
        // STEP 6: Edit upstream ExtrudeBoss depth 10 -> 14 mm -> downstream Cut
        //         & Fillet survive via TNP, exact analytical volume + Undo/Redo
        // ------------------------------------------------------------------
        let pre_step6_undo_len = app.ctrl.undo_labels.len();
        app.tree_state.selected_feature = Some(boss_fid);
        app.panels.select_left_tab(LeftManagerTab::PropertyManager);
        app.ctrl
            .begin_transaction("Bearbeiten: Austragen", Some(boss_fid));
        if let Some(node) = app.ctrl.doc.feature_mut(boss_fid) {
            if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut node.kind {
                *depth_mm = 14.0;
            }
        }
        app.ctrl.mark_tx_modified_and_rebuild();
        // Click real "Uebernehmen" transaction button in PropertyManager via egui!
        let out_tx = c14_run_property_manager_frame(&ctx, &mut app, egui::RawInput::default());
        let apply_tx_rect = find_button_rect(&out_tx, "Uebernehmen");
        let _ =
            c14_run_property_manager_frame(&ctx, &mut app, click_raw_input(apply_tx_rect.center()));
        assert!(
            !app.ctrl.has_modified_transaction(),
            "clicking 'Uebernehmen' must commit the modified transaction cleanly"
        );
        assert_eq!(
            app.ctrl.undo_labels.len(),
            pre_step6_undo_len + 1,
            "committing upstream ExtrudeBoss edit must push EXACTLY 1 atomic CAD Undo"
        );

        let expected_vol_14 =
            (50.0 * 20.0 - std::f64::consts::PI * 25.0 - 4.0 * (4.0 - std::f64::consts::PI)) * 14.0;
        assert!(
            app.ctrl.diagnostics.is_empty(),
            "downstream Cut & Fillet must survive upstream Extrude depth edit via TNP with 0 errors, got: {:?}",
            app.ctrl.diagnostics
        );
        assert!(
            (app.ctrl.mass_props.volume_mm3 - expected_vol_14).abs() < 0.08,
            "expected analytical h=14 mm volume {expected_vol_14:.3}, got {:.3}",
            app.ctrl.mass_props.volume_mm3
        );
        assert_eq!(app.ctrl.mesh.faces.len(), 11); // 6 box + 1 bore + 4 corner fillets

        // Undo/Redo round-trip restores 10 mm and 14 mm volumes identically!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!((app.ctrl.mass_props.volume_mm3 - expected_fillet_vol_10).abs() < 0.08);
        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert!((app.ctrl.mass_props.volume_mm3 - expected_vol_14).abs() < 0.08);

        let final_vol = app.ctrl.mass_props.volume_mm3;
        let final_faces = app.ctrl.mass_props.num_faces;
        let final_edges = app.ctrl.mass_props.num_edges;
        let final_feat_count = app.ctrl.doc.features.len();
        let final_sha = app
            .ctrl
            .solid
            .as_ref()
            .expect("final solid")
            .canonical_brep_sha256()
            .expect("final sha");

        // ------------------------------------------------------------------
        // STEP 7: Save & Reopen via Cycle 13 safe I/O to disposable .hcad AND .hcproj
        //         + verify read-only `examples/` untouched
        // ------------------------------------------------------------------
        let hcad_path = tmp.join("Cycle14_Platte.hcad");
        let hcproj_path = tmp.join("Cycle14_Platte.hcproj");
        app.save_hcad_to_path(&hcad_path).expect("safe save .hcad");
        app.save_hcproj_to_path(&hcproj_path)
            .expect("safe save .hcproj");

        let mut app_hcad = HainbuchCadApp::new_headless_for_test(PartDocument::empty("ReopenHcad"));
        app_hcad.open_part_or_project_path(&hcad_path);
        assert!(app_hcad.ctrl.diagnostics.is_empty());
        assert_eq!(app_hcad.ctrl.doc.features.len(), final_feat_count);
        assert_eq!(app_hcad.ctrl.mass_props.num_faces, final_faces);
        assert_eq!(app_hcad.ctrl.mass_props.num_edges, final_edges);
        assert!((app_hcad.ctrl.mass_props.volume_mm3 - final_vol).abs() < 1e-3);
        assert_eq!(
            app_hcad
                .ctrl
                .solid
                .as_ref()
                .expect("reopened hcad solid")
                .canonical_brep_sha256()
                .expect("hcad sha"),
            final_sha
        );

        let mut app_hcproj =
            HainbuchCadApp::new_headless_for_test(PartDocument::empty("ReopenHcproj"));
        app_hcproj.open_part_or_project_path(&hcproj_path);
        assert!(app_hcproj.ctrl.diagnostics.is_empty());
        assert_eq!(app_hcproj.ctrl.doc.features.len(), final_feat_count);
        assert_eq!(app_hcproj.ctrl.mass_props.num_faces, final_faces);
        assert_eq!(app_hcproj.ctrl.mass_props.num_edges, final_edges);
        assert!((app_hcproj.ctrl.mass_props.volume_mm3 - final_vol).abs() < 1e-3);
        assert_eq!(
            app_hcproj
                .ctrl
                .solid
                .as_ref()
                .expect("reopened hcproj solid")
                .canonical_brep_sha256()
                .expect("hcproj sha"),
            final_sha
        );

        // ------------------------------------------------------------------
        // STEP 8: Multi-frame status-bar & error-banner check + `examples/` invariance
        // ------------------------------------------------------------------
        let corrupt_path = tmp.join("corrupt_check.hcad");
        std::fs::write(&corrupt_path, "{broken json").expect("write corrupt");
        app_hcproj.open_part_or_project_path(&corrupt_path);
        let out_err =
            c14_run_property_manager_frame(&ctx, &mut app_hcproj, egui::RawInput::default());
        let err_texts: Vec<String> = collect_painted_texts(&out_err)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            err_texts.iter().any(|t| t.contains("abgelehnt")),
            "error banner must render clearly in multi-frame egui"
        );
        let close_btn = find_button_rect(&out_err, "Schliessen");
        let _ = c14_run_property_manager_frame(
            &ctx,
            &mut app_hcproj,
            click_raw_input(close_btn.center()),
        );
        assert!(app_hcproj.project_open_notice.is_none());
        assert!((app_hcproj.ctrl.mass_props.volume_mm3 - final_vol).abs() < 1e-3);

        let examples_after = c14_snapshot_examples_sha256();
        assert_eq!(
            examples_before, examples_after,
            "examples/ must remain 100% read-only and byte-identical"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    fn c15_wait_for_worker_poll(app: &mut HainbuchCadApp, timeout_secs: u64) -> bool {
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(timeout_secs);
        while std::time::Instant::now() < deadline {
            if app.poll_background_worker_once() {
                return true;
            }
            std::thread::sleep(std::time::Duration::from_millis(15));
        }
        false
    }

    /// Cycle 15 Priorities 2 & 3 — Baseline-Coverage Frame-0 Staleness, Selective FEM Preservation,
    /// Deterministic Async Race Guards & Off-Live Staging Fail-Closed Suite.
    #[test]
    fn c15_p2_p3_frame0_scenario_staleness_selective_fem_preservation_and_async_race_guards() {
        use crate::workspaces::optimize::{EvidenceBannerStatus, OemSpecMode};
        use hainbuch_core::engineering::{LengthMm, Rpm, TemperatureDeltaK, TorqueNm};
        use hainbuch_core::evidence::{
            ContentHash, EvidenceStatus, NODE_CLAMPING, NODE_RELEASE_GATE, NODE_STRUCTURAL_FEM,
        };
        use hainbuch_core::fem::{BoundarySide, FemConfig, FemMesherKind, FemStatus};
        use hainbuch_core::MaterialKind;

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::sample_hainbuch_flange());
        app.center_mode = CenterMode::Optimize;
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app.workspaces.optimize.workholding_req.operating_rpm = Rpm(30.0);
        app.workspaces.optimize.workholding_req.max_runout_um = 18.0;
        app.workspaces
            .optimize
            .workholding_req
            .min_wall_thickness_mm = LengthMm(2.0);
        app.workspaces.optimize.workholding_req.workpiece_id = LengthMm(0.0);
        app.workspaces.optimize.workholding_req.delta_temp_k = TemperatureDeltaK(15.0);
        app.workspaces.optimize.workholding_req.max_brep_finalists = 2;

        // 1. Solve & attach a real bound Schema v3 FEM so NODE_STRUCTURAL_FEM == Valid!
        let fem_cfg = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [4000.0, -6000.0, 2000.0],
            material: app.ctrl.doc.material,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        app.workspaces.fem.fem_cfg = fem_cfg.clone();
        app.fem_job_generation = 1;
        let (_, live_fem_id) = app.live_fem_identity().expect("live fem id");
        let snap = app.ctrl.capture_fem_snapshot().expect("fem snapshot");
        let fem_res = hainbuch_core::fem::run_fem_analysis_on_snapshot(
            &snap,
            &fem_cfg,
            &hainbuch_core::job::JobContext::new(),
        )
        .expect("run voxel fem");
        assert_eq!(fem_res.status, FemStatus::Valid);
        assert!(app.deliver_fem_analysis_result(1, Some(live_fem_id), fem_cfg.clone(), fem_res));
        assert!(app.workspaces.fem.freshness.is_current_verified());
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .and_then(|g| g.nodes.get(NODE_STRUCTURAL_FEM))
                .map(|n| n.status),
            Some(EvidenceStatus::Valid)
        );
        let initial_ev_cert = app
            .workspaces
            .optimize
            .evidence_graph
            .as_ref()
            .expect("ev graph")
            .graph_certificate_sha256
            .clone();

        // 2. Run a real async Workholding optimization job -> MUST NOT overwrite active evidence_graph!
        let wh_gen_1 = app
            .submit_async_workholding_optimization()
            .expect("submit workholding 1");
        assert!(app.workspaces.optimize.workholding_job_running);
        assert!(
            c15_wait_for_worker_poll(&mut app, 45),
            "workholding 1 completed"
        );
        assert!(!app.workspaces.optimize.workholding_job_running);
        assert!(app.workspaces.optimize.workholding_report.is_some());
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .expect("ev graph after wh")
                .graph_certificate_sha256,
            initial_ev_cert,
            "RunWorkholdingMultiFidelity must NEVER overwrite active document's evidence_graph"
        );
        let baseline_report = app
            .workspaces
            .optimize
            .workholding_report
            .clone()
            .expect("baseline workholding report");
        let baseline_wh_id = app
            .workspaces
            .optimize
            .workholding_captured_identity
            .clone()
            .expect("baseline wh id");
        let baseline_ev_graph = app
            .workspaces
            .optimize
            .evidence_graph
            .clone()
            .expect("baseline ev graph");
        let baseline_ev_id = app
            .workspaces
            .optimize
            .evidence_captured_identity
            .clone()
            .expect("baseline ev id");
        let baseline_decision = app
            .workspaces
            .optimize
            .release_decision
            .clone()
            .expect("baseline decision");
        let baseline_mesh_rev = app.ctrl.mesh_revision;

        // 3. Multi-frame Frame-0 staleness across ALL scenario/OEM/policy edits WITHOUT mesh change:
        //    proves zero stale green frame, Load immediately disabled, AND NODE_STRUCTURAL_FEM preserved!
        type ScenarioMutator = fn(&mut HainbuchCadApp);
        let scenario_mutations: [(&str, ScenarioMutator); 10] = [
            ("operating_rpm", |a| {
                a.workspaces.optimize.workholding_req.operating_rpm = Rpm(6500.0);
            }),
            ("cutting_torque", |a| {
                a.workspaces.optimize.workholding_req.cutting_torque = TorqueNm(145.0);
            }),
            ("delta_temp_k", |a| {
                a.workspaces.optimize.workholding_req.delta_temp_k = TemperatureDeltaK(35.0);
            }),
            ("workpiece_friction_mu", |a| {
                a.workspaces.optimize.workholding_req.workpiece_friction_mu = 0.14;
            }),
            ("friction_uncertainty_pct", |a| {
                a.workspaces
                    .optimize
                    .workholding_req
                    .friction_uncertainty_pct = 25.0;
            }),
            ("workpiece_od", |a| {
                a.workspaces.optimize.workholding_req.workpiece_od = LengthMm(52.0);
            }),
            ("workpiece_material", |a| {
                a.workspaces.optimize.workholding_req.workpiece_material =
                    MaterialKind::Aluminum6061;
            }),
            ("min_wall_thickness_mm", |a| {
                a.workspaces.optimize.workholding_req.min_wall_thickness_mm = LengthMm(4.0);
            }),
            ("max_runout_um", |a| {
                a.workspaces.optimize.workholding_req.max_runout_um = 6.0;
            }),
            ("oem_spec_mode", |a| {
                a.workspaces.optimize.oem_spec_mode = OemSpecMode::ManualAssumption;
                a.workspaces.optimize.oem_vendor = "TestOEM".into();
                a.workspaces.optimize.oem_product_family = "ManualSeries".into();
                a.workspaces.optimize.oem_product_code = "MS-65".into();
                a.workspaces.optimize.oem_product_revision = "Rev-A".into();
                a.workspaces.optimize.oem_max_rpm = 7500.0;
                a.workspaces.optimize.oem_max_axial_draw_force_kn = 45.0;
                a.workspaces.optimize.oem_assumption_note = "Nur Konzeptannahme".into();
            }),
        ];

        for (label, mutate) in scenario_mutations {
            // Reset to exact clean baseline before each mutation probe
            app.workspaces.optimize.workholding_req.operating_rpm = Rpm(30.0);
            app.workspaces.optimize.workholding_req.cutting_torque = TorqueNm(100.0);
            app.workspaces.optimize.workholding_req.delta_temp_k = TemperatureDeltaK(15.0);
            app.workspaces
                .optimize
                .workholding_req
                .workpiece_friction_mu = 0.22;
            app.workspaces
                .optimize
                .workholding_req
                .friction_uncertainty_pct = 15.0;
            app.workspaces.optimize.workholding_req.workpiece_od = LengthMm(40.0);
            app.workspaces.optimize.workholding_req.workpiece_id = LengthMm(0.0);
            app.workspaces.optimize.workholding_req.workpiece_material =
                MaterialKind::AlloySteel42CrMo4;
            app.workspaces
                .optimize
                .workholding_req
                .min_wall_thickness_mm = LengthMm(2.0);
            app.workspaces.optimize.workholding_req.max_runout_um = 18.0;
            app.workspaces.optimize.oem_spec_mode = OemSpecMode::None;
            app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
            app.workspaces.optimize.install_evidence_graph(
                baseline_ev_graph.clone(),
                baseline_decision.clone(),
                baseline_ev_id.clone(),
                "Baseline",
            );
            app.workspaces
                .optimize
                .install_workholding_report(baseline_report.clone(), baseline_wh_id.clone());

            mutate(&mut app);
            assert_eq!(
                app.ctrl.mesh_revision, baseline_mesh_rev,
                "scenario edit '{label}' must not touch mesh_revision"
            );

            // Frame 0 render: MUST immediately show STALE, NEVER green, Load disabled, FEM preserved!
            let out_f0 = ctx.run(egui::RawInput::default(), |ctx| {
                app.show_optimize_panel(ctx)
            });
            let texts_f0: Vec<String> = collect_painted_texts(&out_f0)
                .into_iter()
                .map(|(t, _)| t)
                .collect();
            assert!(
                texts_f0.iter().any(|t| t.contains("STALE / VERALTET")),
                "Frame 0 after '{label}' mutation must paint STALE banner immediately"
            );
            assert!(
                !texts_f0
                    .iter()
                    .any(|t| t.contains("AKTUELL / POLICY ERFUELLT")),
                "Frame 0 after '{label}' mutation must NEVER paint green AKTUELL banner"
            );
            assert!(
                !app.workspaces
                    .optimize
                    .release_decision
                    .as_ref()
                    .expect("release decision")
                    .release_allowed,
                "release_decision must be blocked on Frame 0 after '{label}'"
            );
            assert!(
                app.workspaces
                    .optimize
                    .can_load_selected_workholding_candidate()
                    .is_err(),
                "Load candidate must be disabled on Frame 0 after '{label}'"
            );
            let eg = app
                .workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .expect("eg present");
            assert_eq!(
                eg.nodes.get(NODE_STRUCTURAL_FEM).map(|n| n.status),
                Some(EvidenceStatus::Valid),
                "selective scenario invalidation for '{label}' MUST preserve NODE_STRUCTURAL_FEM Valid!"
            );
            assert_eq!(
                eg.nodes.get(NODE_CLAMPING).map(|n| n.status),
                Some(EvidenceStatus::Stale),
                "scenario-dependent NODE_CLAMPING must flip to Stale on '{label}'"
            );
            assert_eq!(
                eg.nodes.get(NODE_RELEASE_GATE).map(|n| n.status),
                Some(EvidenceStatus::Stale),
                "NODE_RELEASE_GATE must flip to Stale on '{label}'"
            );
            assert!(
                eg.verify_certificate_integrity(),
                "selectively invalidated graph certificate must remain intact for '{label}'"
            );
        }

        // Policy switch while ALREADY stale -> MUST stay blocked/stale, NEVER green!
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::IndustrialRelease;
        let out_pol_stale = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_optimize_panel(ctx)
        });
        let texts_pol_stale: Vec<String> = collect_painted_texts(&out_pol_stale)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(texts_pol_stale
            .iter()
            .any(|t| t.contains("STALE / VERALTET")));
        assert!(
            !app.workspaces
                .optimize
                .release_decision
                .as_ref()
                .expect("pol stale dec")
                .release_allowed
        );

        // Policy switch from fresh baseline -> Frame-0 stale for both Evidence & Workholding!
        app.workspaces.optimize.oem_spec_mode = OemSpecMode::None;
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app.workspaces.optimize.install_evidence_graph(
            baseline_ev_graph.clone(),
            baseline_decision.clone(),
            baseline_ev_id.clone(),
            "Baseline",
        );
        app.workspaces
            .optimize
            .install_workholding_report(baseline_report.clone(), baseline_wh_id.clone());
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::DigitalTwinRelease;
        let sum_pol = app.sync_optimize_freshness();
        assert_eq!(
            sum_pol.evidence_banner_status,
            Some(EvidenceBannerStatus::StaleNotReleasable)
        );
        assert!(!sum_pol.workholding_is_fresh);
        assert!(app
            .workspaces
            .optimize
            .can_load_selected_workholding_candidate()
            .is_err());

        // 4. Deterministic Late-Result Races — Evidence Graph (same doc_name, DIFFERENT model + active Job B):
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        let mut alt_doc = PartDocument::sample_hainbuch_flange();
        alt_doc.set_parameter(
            "Flansch_H",
            "22",
            "mm",
            "Andere Modellrevision gleicher Name",
        );
        let same_name = alt_doc.name.clone();
        assert_eq!(same_name, baseline_ev_graph.part_name);
        app.ctrl.doc = alt_doc;
        app.ctrl.rebuild();
        let live_mesh_rev_alt = app.ctrl.mesh_revision;
        let live_ev_gen_alt = app.evidence_job_generation;
        // Deliver late Result A matching doc_name, mesh_revision, AND job_generation, but old B-Rep/model!
        assert!(
            !app.deliver_evidence_graph_result(
                same_name.clone(),
                live_mesh_rev_alt,
                live_ev_gen_alt,
                baseline_ev_id.combined_sha256.clone(),
                baseline_ev_id.scenario_sha256.clone(),
                EvidencePolicyChoice::ConceptDesign,
                baseline_ev_graph.clone(),
                baseline_decision.clone(),
                "Late stale same-name result".into(),
            ),
            "late Evidence result with SAME doc_name but DIFFERENT model/B-Rep MUST be rejected fail-closed"
        );
        assert!(app
            .workspaces
            .optimize
            .last_discarded_stale_notice
            .as_deref()
            .is_some_and(|n| n.contains("verworfen")));

        // Active newer Evidence Job B must NOT be consumed by late Result A!
        let ev_gen_b = app
            .submit_async_evidence_graph_refresh()
            .expect("submit evidence job B");
        assert!(app.in_flight_evidence_job.is_some());
        assert!(app.workspaces.optimize.evidence_job_running);
        assert!(
            !app.deliver_evidence_graph_result(
                same_name.clone(),
                live_mesh_rev_alt,
                ev_gen_b.saturating_sub(1),
                baseline_ev_id.combined_sha256.clone(),
                baseline_ev_id.scenario_sha256.clone(),
                EvidencePolicyChoice::ConceptDesign,
                baseline_ev_graph.clone(),
                baseline_decision.clone(),
                "Late superseded A while B active".into(),
            ),
            "late Evidence A must be rejected without consuming active Job B"
        );
        assert!(
            app.in_flight_evidence_job
                .as_ref()
                .is_some_and(|j| j.generation == ev_gen_b),
            "active newer Evidence Job B must stay tracked"
        );
        assert!(app.workspaces.optimize.evidence_job_running);
        assert!(
            c15_wait_for_worker_poll(&mut app, 30),
            "real async Evidence Job B completed"
        );
        assert!(app.in_flight_evidence_job.is_none());
        assert!(!app.workspaces.optimize.evidence_job_running);
        let ev_b_cert = app
            .workspaces
            .optimize
            .evidence_graph
            .as_ref()
            .expect("fresh B graph")
            .graph_certificate_sha256
            .clone();

        // 5. Deterministic Late-Result Races — Workholding (changed req, policy switch, active Job B, failed run):
        let wh_gen_b = app
            .submit_async_workholding_optimization()
            .expect("submit workholding job B");
        assert!(app.in_flight_workholding_job.is_some());
        assert!(app.workspaces.optimize.workholding_job_running);
        // Late Result A (old generation) while Job B is in flight -> rejected WITHOUT touching Job B!
        assert!(
            !app.deliver_workholding_report_result(
                app.ctrl.doc.name.clone(),
                wh_gen_1,
                baseline_wh_id.combined_sha256.clone(),
                Ok(baseline_report.clone()),
            ),
            "late Workholding A must be rejected while Job B is active"
        );
        assert!(
            app.in_flight_workholding_job
                .as_ref()
                .is_some_and(|j| j.generation == wh_gen_b),
            "active Workholding Job B must remain intact"
        );
        assert!(app.workspaces.optimize.workholding_job_running);
        assert!(
            c15_wait_for_worker_poll(&mut app, 45),
            "real async Workholding Job B completed"
        );
        assert!(!app.workspaces.optimize.workholding_job_running);
        // Active document's evidence_graph STILL untouched!
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .expect("ev B still intact")
                .graph_certificate_sha256,
            ev_b_cert
        );

        // Policy switch rejects late result with old policy identity
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::IndustrialRelease;
        let _ = app.sync_optimize_freshness();
        assert!(
            !app.deliver_workholding_report_result(
                app.ctrl.doc.name.clone(),
                app.workholding_job_generation,
                baseline_wh_id.combined_sha256.clone(),
                Ok(baseline_report.clone()),
            ),
            "late Workholding result for old policy must be rejected"
        );

        // Failed workholding run at current gen & identity MUST clear stale winner fail-closed!
        let cur_wh_id = app.workspaces.optimize.compute_live_workholding_identity();
        assert!(app.workspaces.optimize.workholding_report.is_some());
        assert!(!app.deliver_workholding_report_result(
            app.ctrl.doc.name.clone(),
            app.workholding_job_generation,
            cur_wh_id.combined_sha256,
            Err("Simulierter Optimierer-Fehler".into()),
        ));
        assert!(
            app.workspaces.optimize.workholding_report.is_none(),
            "failed workholding run MUST clear stale prior report so old winner cannot be loaded"
        );
        assert!(app.workspaces.optimize.selected_candidate_id.is_none());
        assert!(app
            .workspaces
            .optimize
            .last_error
            .as_deref()
            .is_some_and(|e| e.contains("Simulierter Optimierer-Fehler")));

        // 6. Off-Live Staging Fail-Closed (missing ID, stale report) & No-op Protection (0 Undo):
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app.workspaces
            .optimize
            .install_workholding_report(baseline_report.clone(), baseline_wh_id.clone());
        let pre_undo_len = app.ctrl.undo_labels.len();
        let pre_doc_hash = ContentHash::from_json(&app.ctrl.doc);
        assert!(
            app.load_workholding_candidate("C999_NON_EXISTENT").is_err(),
            "non-existent candidate ID must fail closed"
        );
        assert_eq!(app.ctrl.undo_labels.len(), pre_undo_len);
        assert_eq!(ContentHash::from_json(&app.ctrl.doc), pre_doc_hash);

        let best_id = baseline_report
            .best_candidate_id
            .clone()
            .expect("best candidate id");
        // Adopt valid concept candidate -> EXACTLY 1 atomic Undo!
        app.load_workholding_candidate(&best_id)
            .expect("off-live staged adoption succeeds");
        assert_eq!(app.ctrl.undo_labels.len(), pre_undo_len + 1);
        assert!(app.status_toast.contains("ohne Fertigungsfreigabe"));
        // Repeat identical adoption -> No-op (0 additional Undo pushed)!
        app.load_workholding_candidate(&best_id)
            .expect("identical adoption is clean no-op");
        assert_eq!(
            app.ctrl.undo_labels.len(),
            pre_undo_len + 1,
            "re-adopting identical active candidate must push 0 Undo entries"
        );
    }

    /// Cycle 15 Priority 4 — Full Integrated Manual Workholding Workflow E2E (`egui::Context::run`,
    /// disposable copy of `examples/spannflansch_dn110.hcad`, ZERO AI/MCP, read-only `examples/`).
    #[test]
    fn c15_p4_integrated_manual_workholding_digital_twin_multiframe_egui_e2e() {
        use crate::workspaces::optimize::{EvidenceBannerStatus, OemSpecMode};
        use hainbuch_core::engineering::{
            LengthMm, ManufacturerSpecProvenance, Rpm, TemperatureDeltaK, TorqueNm,
        };
        use hainbuch_core::evidence::ContentHash;

        let examples_before = c14_snapshot_examples_sha256();
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_cycle15_workholding_e2e_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");

        // 1. Copy read-only example into disposable temp directory and open via Desktop path
        let src_example = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/spannflansch_dn110.hcad");
        let work_copy = tmp.join("disposable_spannflansch_dn110.hcad");
        std::fs::copy(&src_example, &work_copy).expect("copy disposable example");

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Startup"));
        app.open_part_or_project_path(&work_copy);
        assert!(app.ctrl.solid.is_some());
        let orig_doc_hash = ContentHash::from_json(&app.ctrl.doc);
        let orig_vol = app.ctrl.mass_props.volume_mm3;
        let orig_name = app.ctrl.doc.name.clone();

        // 2. Open Optimize Studio -> verify honest clean defaults (NO fabricated TOPlus / Rev. 2026)
        app.center_mode = CenterMode::Optimize;
        assert_eq!(app.workspaces.optimize.oem_spec_mode, OemSpecMode::None);
        assert!(app.workspaces.optimize.oem_product_family.is_empty());
        assert!(app.workspaces.optimize.oem_product_revision.is_empty());
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_optimize_panel(ctx)
        });

        // 3. Configure manual requirements & ManualAssumption OEM provenance (NOT verified!)
        app.workspaces.optimize.workholding_req.operating_rpm = Rpm(6_000.0);
        app.workspaces.optimize.workholding_req.manufacturer_max_rpm = Rpm(8_000.0);
        app.workspaces.optimize.workholding_req.cutting_torque = TorqueNm(85.0);
        app.workspaces.optimize.workholding_req.delta_temp_k = TemperatureDeltaK(20.0);
        app.workspaces.optimize.workholding_req.workpiece_od = LengthMm(40.0);
        app.workspaces.optimize.workholding_req.workpiece_id = LengthMm(18.0);
        app.workspaces
            .optimize
            .workholding_req
            .min_clamping_force_kn = 22.0;
        app.workspaces.optimize.workholding_req.max_mass_kg = 4.5;
        app.workspaces.optimize.workholding_req.max_brep_finalists = 2;

        app.workspaces.optimize.oem_spec_mode = OemSpecMode::ManualAssumption;
        app.workspaces.optimize.oem_vendor = "Synthetic Precision GmbH".into();
        app.workspaces.optimize.oem_product_family = "ColletFixture-Test".into();
        app.workspaces.optimize.oem_product_code = "CFT-65-SYNTH".into();
        app.workspaces.optimize.oem_product_revision = "Rev-2026-SYN".into();
        app.workspaces.optimize.oem_datasheet_ref = "SYN-DS-001".into();
        app.workspaces.optimize.oem_max_rpm = 8_000.0;
        app.workspaces.optimize.oem_max_axial_draw_force_kn = 60.0;
        app.workspaces.optimize.oem_max_clamping_force_kn = 130.0;
        app.workspaces.optimize.oem_min_workpiece_od_mm = 10.0;
        app.workspaces.optimize.oem_max_workpiece_od_mm = 65.0;
        app.workspaces.optimize.oem_assumption_note =
            "Manuelle Konzeptannahme ohne Quelldatei".into();
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::DigitalTwinRelease;

        // Run async Evidence Graph refresh with ManualAssumption -> DigitalTwinRelease MUST block!
        app.handle_optimize_action(&ctx, OptimizeAction::RefreshEvidenceGraph);
        assert!(app.workspaces.optimize.evidence_job_running);
        assert!(
            c15_wait_for_worker_poll(&mut app, 30),
            "manual assumption evidence refresh completed"
        );
        let rd_manual = app
            .workspaces
            .optimize
            .release_decision
            .as_ref()
            .expect("manual assumption release decision");
        assert!(!rd_manual.release_allowed);
        assert!(
            rd_manual
                .policy_report
                .violations
                .iter()
                .any(|v| v.code == "MANUFACTURER_SPEC_PROVENANCE_UNVERIFIED"),
            "ManualAssumption MUST trigger MANUFACTURER_SPEC_PROVENANCE_UNVERIFIED under DigitalTwinRelease, got: {:?}",
            rd_manual.policy_report.violations
        );

        // 4. Bind real synthetic local OEM datasheet file via OptimizeAction::BindOemDatasheetFile
        //    (first test missing file -> fail-closed error, 0 Undo, open model untouched!)
        let pre_bind_undo = app.ctrl.undo_labels.len();
        app.workspaces.optimize.oem_verified_by = "Pruefingenieur Cycle15".into();
        app.workspaces.optimize.oem_verified_date_iso = "2026-12-28".into();
        app.workspaces.optimize.oem_source_media_type = "text/plain".into();
        app.workspaces.optimize.oem_source_units = "SI (mm, N, rpm)".into();

        let missing_ds = tmp.join("does_not_exist_datasheet.txt");
        app.handle_optimize_action(
            &ctx,
            OptimizeAction::BindOemDatasheetFile(Some(missing_ds.display().to_string())),
        );
        assert!(app.workspaces.optimize.oem_verified_binding.is_none());
        assert!(app.workspaces.optimize.oem_verification_error.is_some());
        assert_eq!(app.ctrl.undo_labels.len(), pre_bind_undo);
        assert_eq!(ContentHash::from_json(&app.ctrl.doc), orig_doc_hash);

        let synth_ds_path = tmp.join("synthetic_oem_datasheet_rev2026syn.txt");
        let synth_ds_bytes = b"SYNTHETIC TEST FIXTURE DATASHEET\nFamily: ColletFixture-Test\nCode: CFT-65-SYNTH\nRev: Rev-2026-SYN\nMaxRPM: 8000\nMaxAxialDraw_kN: 60\n";
        std::fs::write(&synth_ds_path, synth_ds_bytes).expect("write synthetic datasheet");
        let expected_ds_sha = hainbuch_core::drawing::sha256_hex(synth_ds_bytes);

        app.handle_optimize_action(
            &ctx,
            OptimizeAction::BindOemDatasheetFile(Some(synth_ds_path.display().to_string())),
        );
        let bound_oem = app
            .workspaces
            .optimize
            .oem_verified_binding
            .clone()
            .expect("verified OEM datasheet bound");
        assert!(bound_oem.is_verified_source_document());
        match &bound_oem.provenance {
            ManufacturerSpecProvenance::VerifiedSourceDocument(doc) => {
                assert_eq!(doc.source_document_sha256, expected_ds_sha);
            }
            other => panic!("expected VerifiedSourceDocument, got {other:?}"),
        }
        assert_eq!(app.ctrl.undo_labels.len(), pre_bind_undo);
        assert_eq!(ContentHash::from_json(&app.ctrl.doc), orig_doc_hash);

        // Tamper 1 byte on disk -> Reverify fails closed; restore -> Reverify succeeds!
        let mut tampered_ds = synth_ds_bytes.to_vec();
        tampered_ds[0] = b'X';
        std::fs::write(&synth_ds_path, &tampered_ds).expect("write tampered datasheet");
        app.handle_optimize_action(&ctx, OptimizeAction::ReverifyOemDatasheetFile);
        assert!(app.workspaces.optimize.oem_verification_error.is_some());
        std::fs::write(&synth_ds_path, synth_ds_bytes).expect("restore synthetic datasheet");
        app.handle_optimize_action(&ctx, OptimizeAction::ReverifyOemDatasheetFile);
        assert!(app.workspaces.optimize.oem_verification_error.is_none());

        // 5. Start async Workholding Optimization & Cancel cleanly via OptimizeAction
        app.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
        app.handle_optimize_action(&ctx, OptimizeAction::RunWorkholdingMultiFidelity);
        assert!(app.workspaces.optimize.workholding_job_running);
        let out_running = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_optimize_panel(ctx)
        });
        let running_texts: Vec<String> = collect_painted_texts(&out_running)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            running_texts.iter().any(|t| t.contains("Abbrechen")),
            "running async Workholding UI must render explicit Abbrechen button"
        );
        app.handle_optimize_action(&ctx, OptimizeAction::CancelBackgroundWorkholding);
        assert!(!app.workspaces.optimize.workholding_job_running);
        assert!(app.workspaces.optimize.workholding_report.is_none());

        // 6. Edit requirements -> verify Frame-0 stale Evidence Graph & blocked Load -> compute fresh Workholding Report
        app.workspaces.optimize.workholding_req.operating_rpm = Rpm(5_500.0);
        let out_stale = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_optimize_panel(ctx)
        });
        let stale_texts: Vec<String> = collect_painted_texts(&out_stale)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(stale_texts.iter().any(|t| t.contains("STALE / VERALTET")));
        assert!(app
            .workspaces
            .optimize
            .can_load_selected_workholding_candidate()
            .is_err());

        let active_ev_cert_before_wh = app
            .workspaces
            .optimize
            .evidence_graph
            .as_ref()
            .expect("active ev before wh")
            .graph_certificate_sha256
            .clone();
        app.handle_optimize_action(&ctx, OptimizeAction::RunWorkholdingMultiFidelity);
        assert!(app.workspaces.optimize.workholding_job_running);
        assert!(
            c15_wait_for_worker_poll(&mut app, 60),
            "fresh workholding optimization completed"
        );
        assert!(!app.workspaces.optimize.workholding_job_running);

        // Active document's evidence_graph MUST NOT have been corrupted by workholding run!
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .expect("active ev after wh")
                .graph_certificate_sha256,
            active_ev_cert_before_wh
        );
        let wr = app
            .workspaces
            .optimize
            .workholding_report
            .as_ref()
            .expect("fresh workholding report");
        assert_eq!(
            wr.requirements
                .manufacturer_spec
                .as_ref()
                .map(|s| s.field_integrity_sha256()),
            Some(bound_oem.field_integrity_sha256()),
            "verified OEM spec must propagate consistently into WorkholdingRequirements"
        );
        let best = wr.best_finalist().expect("exact best finalist");
        let best_id = best.params.candidate_id.clone();
        let best_mass_kg = best.exact_mass_kg;
        assert!(best.screening_passed);
        assert!(
            !best.fem_verified,
            "Stage-3 candidate without FEM must honestly flag fem_verified == false"
        );
        assert!(best.exact_mass_kg <= app.workspaces.optimize.workholding_req.max_mass_kg);
        assert!(app
            .workspaces
            .optimize
            .can_load_selected_workholding_candidate()
            .is_ok());

        let out_fresh_wh = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_optimize_panel(ctx)
        });
        let fresh_wh_texts: Vec<String> = collect_painted_texts(&out_fresh_wh)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(fresh_wh_texts.iter().any(|t| t.contains(&best_id)));
        assert!(fresh_wh_texts
            .iter()
            .any(|t| t.contains("nicht verifiziert")));

        // 7. Explicitly adopt concept candidate via OptimizeAction::LoadWorkholdingCandidate(best_id)
        let undo_before_adopt = app.ctrl.undo_labels.len();
        app.handle_optimize_action(
            &ctx,
            OptimizeAction::LoadWorkholdingCandidate(best_id.clone()),
        );
        assert_eq!(app.ctrl.doc.name, format!("Hainbuch_Spannfutter_{best_id}"));
        assert_eq!(
            app.ctrl.undo_labels.len(),
            undo_before_adopt + 1,
            "off-live staged adoption must push EXACTLY 1 atomic Undo"
        );
        assert!(app.status_toast.contains("ohne Fertigungsfreigabe"));
        let adopted_hash = ContentHash::from_json(&app.ctrl.doc);
        let adopted_mass_kg = app.ctrl.mass_grams / 1000.0;
        assert!(
            (adopted_mass_kg - best_mass_kg).abs() < 0.02,
            "adopted 3D solid mass {adopted_mass_kg:.4} kg must match finalist {best_mass_kg:.4} kg"
        );
        let adopted_brep_sha = app
            .ctrl
            .solid
            .as_ref()
            .expect("adopted solid")
            .canonical_brep_sha256()
            .expect("adopted brep sha");

        // Undo restores exact original spannflansch_dn110; Redo restores exact adopted candidate!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert_eq!(app.ctrl.doc.name, orig_name);
        assert_eq!(ContentHash::from_json(&app.ctrl.doc), orig_doc_hash);
        assert!((app.ctrl.mass_props.volume_mm3 - orig_vol).abs() < 1e-2);

        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert_eq!(app.ctrl.doc.name, format!("Hainbuch_Spannfutter_{best_id}"));
        assert_eq!(ContentHash::from_json(&app.ctrl.doc), adopted_hash);

        // 8. Refresh Evidence Graph on adopted candidate (ConceptDesign) -> Save & Reopen .hcad & .hcproj
        app.handle_optimize_action(&ctx, OptimizeAction::RefreshEvidenceGraph);
        assert!(
            c15_wait_for_worker_poll(&mut app, 30),
            "evidence refresh on adopted candidate completed"
        );
        let adopted_sum = app.sync_optimize_freshness();
        assert!(adopted_sum.evidence_is_fresh);
        assert_eq!(
            adopted_sum.evidence_banner_status,
            Some(EvidenceBannerStatus::ConceptDraftNotReleased)
        );
        assert_eq!(
            app.workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .expect("adopted eg")
                .part_name,
            app.ctrl.doc.name
        );

        let saved_hcad = tmp.join("adopted_workholding.hcad");
        let saved_hcproj = tmp.join("adopted_workholding.hcproj");
        app.save_hcad_to_path(&saved_hcad).expect("safe save .hcad");
        app.save_hcproj_to_path(&saved_hcproj)
            .expect("safe save .hcproj");

        // Reopen both .hcad & .hcproj in fresh apps -> exact ContentHash, B-Rep, zero stale FEM/Drawing!
        for (kind, path) in [(".hcad", &saved_hcad), (".hcproj", &saved_hcproj)] {
            let mut reopened = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Fresh"));
            reopened.workspaces.optimize.policy_choice = EvidencePolicyChoice::ConceptDesign;
            reopened.workspaces.optimize.workholding_req =
                app.workspaces.optimize.workholding_req.clone();
            reopened.workspaces.optimize.oem_spec_mode = OemSpecMode::VerifiedSourceDocument;
            reopened.workspaces.optimize.oem_vendor = app.workspaces.optimize.oem_vendor.clone();
            reopened.workspaces.optimize.oem_product_family =
                app.workspaces.optimize.oem_product_family.clone();
            reopened.workspaces.optimize.oem_product_code =
                app.workspaces.optimize.oem_product_code.clone();
            reopened.workspaces.optimize.oem_product_revision =
                app.workspaces.optimize.oem_product_revision.clone();
            reopened.workspaces.optimize.oem_datasheet_ref =
                app.workspaces.optimize.oem_datasheet_ref.clone();
            reopened.workspaces.optimize.oem_max_rpm = app.workspaces.optimize.oem_max_rpm;
            reopened.workspaces.optimize.oem_max_axial_draw_force_kn =
                app.workspaces.optimize.oem_max_axial_draw_force_kn;
            reopened.workspaces.optimize.oem_max_clamping_force_kn =
                app.workspaces.optimize.oem_max_clamping_force_kn;
            reopened.workspaces.optimize.oem_min_workpiece_od_mm =
                app.workspaces.optimize.oem_min_workpiece_od_mm;
            reopened.workspaces.optimize.oem_max_workpiece_od_mm =
                app.workspaces.optimize.oem_max_workpiece_od_mm;
            reopened.workspaces.optimize.oem_source_media_type =
                app.workspaces.optimize.oem_source_media_type.clone();
            reopened.workspaces.optimize.oem_source_units =
                app.workspaces.optimize.oem_source_units.clone();
            reopened.workspaces.optimize.oem_verified_by =
                app.workspaces.optimize.oem_verified_by.clone();
            reopened.workspaces.optimize.oem_verified_date_iso =
                app.workspaces.optimize.oem_verified_date_iso.clone();
            reopened
                .bind_oem_datasheet_file_path(&synth_ds_path)
                .expect("rebind synthetic datasheet in fresh session");

            reopened.open_part_or_project_path(path);
            assert_eq!(
                ContentHash::from_json(&reopened.ctrl.doc),
                adopted_hash,
                "reopened {kind} ContentHash must match adopted candidate"
            );
            assert_eq!(
                reopened
                    .ctrl
                    .solid
                    .as_ref()
                    .expect("reopened solid")
                    .canonical_brep_sha256()
                    .expect("reopened brep sha"),
                adopted_brep_sha,
                "reopened {kind} B-Rep SHA-256 must match"
            );
            assert!(
                !reopened.workspaces.fem.show_3d_heatmap
                    && !reopened.workspaces.fem.freshness.is_stale(),
                "reopened {kind} must have zero stale FEM overlay"
            );
            assert!(
                reopened.workspaces.drawing.drawing_out.is_none(),
                "reopened {kind} must have zero stale 2D drawing overlay"
            );
            let reopened_eg = reopened
                .workspaces
                .optimize
                .evidence_graph
                .as_ref()
                .expect("reopened evidence graph");
            assert!(reopened_eg.verify_certificate_integrity());
            assert_eq!(reopened_eg.part_name, reopened.ctrl.doc.name);
            let reopened_sum = reopened.sync_optimize_freshness();
            assert!(
                reopened_sum.evidence_is_fresh,
                "reopened {kind} Evidence Graph must re-validate cleanly (stale={:?})",
                reopened.workspaces.optimize.evidence_stale_reasons
            );
        }

        // 9. Verify read-only `examples/` directory remained 100% byte-identical!
        let examples_after = c14_snapshot_examples_sha256();
        assert_eq!(
            examples_before, examples_after,
            "examples/ must remain 100% read-only and byte-identical"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    fn c16_make_box_part(name: &str, lx: f64, ly: f64, lz: f64) -> PartDocument {
        let mut doc = PartDocument::empty(name);
        let mut sk = Sketch2D::new();
        sk.add_rectangle(-lx * 0.5, -lz * 0.5, lx * 0.5, lz * 0.5, false);
        let sid = doc.push_feature(
            "Rect",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Pad",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: ly,
                symmetric: false,
                reverse: false,
            },
        );
        doc
    }

    /// Builds a deterministic synthetic OCCT assembly for Cycle 16 motion E2E:
    /// - `BaseFrame` (fixed = true, 20x10x20 at [0, 0, 0])
    /// - `SliderCarriage` (fixed = false, 10x10x10 at [0, 20, 0]) sweeping +X over `0..=60 mm`
    /// - `NarrowPin` (fixed = true, 2x10x10 at [15, 20, 0]): strictly between 3-step samples
    ///   (x = 0 -> [-5, 5], x = 30 -> [25, 35], x = 60 -> [55, 65]), so `DiscreteSamplesOnly`
    ///   misses it while `ConservativeInterval` catches it at midpoint x = 15 mm!
    /// - `LimitDistance` mate along X (`0..=70 mm`) between `BaseFrame` and `SliderCarriage`.
    fn c16_make_narrow_obstacle_motion_assembly() -> (
        hainbuch_core::assembly::AssemblyDocument,
        hainbuch_core::assembly::ComponentId,
        hainbuch_core::assembly::ComponentId,
        hainbuch_core::assembly::ComponentId,
        hainbuch_core::assembly::MateId,
    ) {
        use hainbuch_core::assembly::{AssemblyDocument, MateAxis, MateKind};

        let mut asm = AssemblyDocument::empty("C16_ManualMotionRig");
        let base_id = asm.add_part_component(
            "BaseFrame",
            "RIG-BASE-01",
            c16_make_box_part("BaseFrame", 20.0, 10.0, 20.0),
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.45, 0.48, 0.54],
        );
        let slider_id = asm.add_part_component(
            "SliderCarriage",
            "RIG-SLIDER-02",
            c16_make_box_part("SliderCarriage", 10.0, 10.0, 10.0),
            [0.0, 20.0, 0.0],
            [0.0, 0.0, 0.0],
            false,
            [0.20, 0.55, 0.82],
        );
        let pin_id = asm.add_part_component(
            "NarrowPin",
            "RIG-PIN-03",
            c16_make_box_part("NarrowPin", 2.0, 10.0, 10.0),
            [15.0, 20.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.85, 0.25, 0.22],
        );
        let mate_id = asm.add_mate(
            "X_Hub_Limit",
            base_id,
            slider_id,
            MateKind::LimitDistance {
                axis: MateAxis::X,
                min_mm: 0.0,
                max_mm: 70.0,
            },
        );
        (asm, base_id, slider_id, pin_id, mate_id)
    }

    /// Cycle 16 Priority 4 — Full Integrated Multi-Frame `egui::Context::run` Manual Motion Study
    /// E2E (ZERO AI/MCP, Vorher/Nachher UI submit p95 latency, narrow mid-range obstacle detection,
    /// Frame-0 STALE invalidation, all 6 statuses, pure preview scrub, exact 1-Undo atomic apply,
    /// and disposable `.hcasm` & `.hcproj` roundtrip with read-only `examples/`).
    #[test]
    fn c16_p4_integrated_manual_motion_study_multiframe_egui_e2e() {
        use hainbuch_core::assembly::{
            run_motion_study_with_config, MateAxis, MateKind, MotionCoverageMode, MotionKind,
            MotionStudyStatus,
        };
        use hainbuch_core::evidence::ContentHash;

        let examples_before = c14_snapshot_examples_sha256();
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_cycle16_motion_e2e_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");

        let (asm, base_id, slider_id, pin_id, mate_id) = c16_make_narrow_obstacle_motion_assembly();

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::sample_hainbuch_flange());
        app.center_mode = CenterMode::Assembly;
        app.ribbon_tab = RibbonTab::Assembly;
        app.workspaces.assembly.load_assembly(asm.clone());
        let _ = app.workspaces.assembly.resolve_and_sync();

        // 1. Manually pick target ComponentId, axis (+X), range (0..60 mm), steps (3), and coverage mode
        app.workspaces.assembly.motion_target_comp_id = Some(slider_id);
        app.workspaces.assembly.motion_kind = MotionKind::TranslateMm;
        app.workspaces.assembly.motion_axis = MateAxis::X;
        app.workspaces.assembly.motion_start = 0.0;
        app.workspaces.assembly.motion_end = 60.0;
        app.workspaces.assembly.motion_steps = 3;
        app.workspaces.assembly.motion_coverage_mode = MotionCoverageMode::ConservativeInterval;

        // Render initial assembly frame in multi-frame egui::Context::run
        let out_init = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let init_texts: Vec<String> = collect_painted_texts(&out_init)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            init_texts
                .iter()
                .any(|t| t.contains("Bewegungsstudie starten")),
            "Assembly panel must render non-blocking 'Bewegungsstudie starten' action"
        );

        // 2. Vorher/Nachher UI latency measurement:
        //    Baseline synchronous `run_motion_study_with_config` UI-thread block vs async non-blocking submit p95!
        let cfg_cons = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("build conservative motion config");
        let t_sync = std::time::Instant::now();
        let sync_baseline =
            run_motion_study_with_config(&app.workspaces.assembly.assembly, &cfg_cons, None);
        let sync_block_ms = t_sync.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(sync_baseline.status, MotionStudyStatus::Colliding);

        let mut async_submit_ms: Vec<f64> = Vec::with_capacity(7);
        for _ in 0..7 {
            let live_id = app
                .workspaces
                .assembly
                .compute_live_motion_identity()
                .expect("live motion id");
            let t0 = std::time::Instant::now();
            app.handle_assembly_action(AssemblyUiAction::RunMotionStudy {
                config: cfg_cons.clone(),
                identity: live_id,
            });
            async_submit_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
            assert!(app.workspaces.assembly.motion_job_running);
            assert!(app.in_flight_motion_job.is_some());
            app.handle_assembly_action(AssemblyUiAction::CancelMotionStudy);
            assert!(!app.workspaces.assembly.motion_job_running);
            assert!(app.in_flight_motion_job.is_none());
        }
        let mut sorted_sub = async_submit_ms.clone();
        sorted_sub.sort_by(|a, b| a.total_cmp(b));
        let submit_p50_ms = sorted_sub[sorted_sub.len() / 2];
        let submit_p95_ms = sorted_sub[(sorted_sub.len() * 95 / 100).min(sorted_sub.len() - 1)];
        eprintln!(
            "[CYCLE16_P4_LATENCY] sync_baseline_block_ms={:.2} async_submit_p50_ms={:.3} async_submit_p95_ms={:.3} samples_ms={:?} sync_compute_ms={:.2} sync_occt_wait_ms={:.2}",
            sync_block_ms,
            submit_p50_ms,
            submit_p95_ms,
            async_submit_ms
                .iter()
                .map(|v| format!("{v:.3}"))
                .collect::<Vec<_>>(),
            sync_baseline.timing.compute_ms,
            sync_baseline.timing.occt_mutex_wait_ms
        );
        assert!(
            submit_p95_ms < 15.0,
            "async UI submit p95 must stay non-blocking (< 15 ms), got {submit_p95_ms:.3} ms"
        );

        // Verify explicit Cancel rendered honest amber ABGEBROCHEN (ZERO green, 0 Undo, doc untouched!)
        let out_cancelled = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let cancelled_texts: Vec<String> = collect_painted_texts(&out_cancelled)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            cancelled_texts.iter().any(|t| t.contains("ABGEBROCHEN")),
            "Cancelled motion study must paint ABGEBROCHEN badge"
        );
        assert!(
            !cancelled_texts
                .iter()
                .any(|t| t.contains("BEREICH KONSERVATIV GEPRUEFT")),
            "Cancelled motion study must NEVER paint green verified banner"
        );
        assert!(!app.workspaces.assembly.can_undo());

        // 3. DiscreteSamplesOnly (steps = 3: 0, 30, 60) misses NarrowPin at x=15 -> honest SampledOnly (NEVER green!)
        app.workspaces.assembly.motion_coverage_mode = MotionCoverageMode::DiscreteSamplesOnly;
        let cfg_disc = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("discrete config");
        let id_disc = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("discrete id");
        app.handle_assembly_action(AssemblyUiAction::RunMotionStudy {
            config: cfg_disc,
            identity: id_disc,
        });
        assert!(
            c15_wait_for_worker_poll(&mut app, 30),
            "discrete motion study completed"
        );
        let disc_rep = app
            .workspaces
            .assembly
            .motion_report
            .as_ref()
            .expect("discrete report");
        assert_eq!(disc_rep.status, MotionStudyStatus::SampledOnly);
        assert!(!disc_rep.status.is_collision_free_verified());
        let out_disc = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let disc_texts: Vec<String> = collect_painted_texts(&out_disc)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            disc_texts
                .iter()
                .any(|t| t.contains("NUR STICHPROBEN GEPRUEFT")),
            "SampledOnly must paint honest discrete-samples disclaimer"
        );
        assert!(
            !disc_texts
                .iter()
                .any(|t| t.contains("BEREICH KONSERVATIV GEPRUEFT")),
            "SampledOnly must NEVER paint green conservative-verified banner"
        );

        // 4. Switch to ConservativeInterval -> Frame-0 STALE banner BEFORE rerun -> rerun catches NarrowPin!
        app.workspaces.assembly.motion_coverage_mode = MotionCoverageMode::ConservativeInterval;
        let out_stale_mode = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let stale_mode_texts: Vec<String> = collect_painted_texts(&out_stale_mode)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            stale_mode_texts
                .iter()
                .any(|t| t.contains("VERALTET / STALE — NEUBERECHNUNG ERFORDERLICH")),
            "Switching coverage mode must paint Frame-0 STALE banner immediately"
        );

        let cfg_cons2 = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("cons config");
        let id_cons2 = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("cons id");
        app.handle_assembly_action(AssemblyUiAction::RunMotionStudy {
            config: cfg_cons2,
            identity: id_cons2,
        });
        assert!(
            c15_wait_for_worker_poll(&mut app, 30),
            "conservative colliding motion study completed"
        );
        let col_rep = app
            .workspaces
            .assembly
            .motion_report
            .as_ref()
            .expect("colliding report");
        assert_eq!(col_rep.status, MotionStudyStatus::Colliding);
        assert!(col_rep.any_collision);
        let detail = col_rep
            .first_collision_detail
            .as_ref()
            .expect("exact MotionCollisionDetail for narrow mid-range obstacle");
        assert!(detail.interval.is_some());
        assert!(detail.interference_volume_mm3 > 0.0);
        assert!(
            (detail.comp_a_name == "SliderCarriage" && detail.comp_b_name == "NarrowPin")
                || (detail.comp_a_name == "NarrowPin" && detail.comp_b_name == "SliderCarriage"),
            "colliding pair must identify SliderCarriage vs NarrowPin, got {} vs {}",
            detail.comp_a_name,
            detail.comp_b_name
        );
        let out_col = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let col_texts: Vec<String> = collect_painted_texts(&out_col)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(col_texts.iter().any(|t| t.contains("KOLLISION ERKANNT")));
        assert!(col_texts.iter().any(|t| t.contains("NarrowPin")));

        // 5. Suppress NarrowPin (clear path) -> Frame-0 STALE -> rerun -> VerifiedRange (green!)
        assert!(app
            .workspaces
            .assembly
            .set_component_suppressed(pin_id, true));
        let out_stale_pin = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let stale_pin_texts: Vec<String> = collect_painted_texts(&out_stale_pin)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            stale_pin_texts
                .iter()
                .any(|t| t.contains("VERALTET / STALE — NEUBERECHNUNG ERFORDERLICH")),
            "Suppressing obstacle must paint Frame-0 STALE banner immediately"
        );
        assert!(app
            .workspaces
            .assembly
            .can_apply_motion_preview_frame(0)
            .is_err());

        let cfg_clear = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("clear config");
        let id_clear = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("clear id");
        app.handle_assembly_action(AssemblyUiAction::RunMotionStudy {
            config: cfg_clear,
            identity: id_clear,
        });
        assert!(
            c15_wait_for_worker_poll(&mut app, 30),
            "clear conservative motion study completed"
        );
        let ver_rep = app
            .workspaces
            .assembly
            .motion_report
            .as_ref()
            .expect("verified report");
        assert_eq!(ver_rep.status, MotionStudyStatus::VerifiedRange);
        assert!(ver_rep.status.is_collision_free_verified());
        assert!(!ver_rep.any_collision);
        assert!(ver_rep.certified_interval_count >= 2);
        assert_eq!(ver_rep.uncertified_interval_count, 0);
        let out_ver = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let ver_texts: Vec<String> = collect_painted_texts(&out_ver)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(ver_texts
            .iter()
            .any(|t| t.contains("BEREICH KONSERVATIV GEPRUEFT (KEINE KOLLISION)")));

        // 6. Edit mate -> verify Frame-0 STALE on the green VerifiedRange banner (ZERO stale green frame!)
        //    Then tighten LimitDistance mate (max_mm = 35 < 60) -> rerun -> IncompleteUnverified!
        if let Some(m) = app
            .workspaces
            .assembly
            .assembly
            .mates
            .iter_mut()
            .find(|m| m.id == mate_id)
        {
            m.kind = MateKind::LimitDistance {
                axis: MateAxis::X,
                min_mm: 0.0,
                max_mm: 35.0,
            };
        }
        app.workspaces.assembly.mark_scene_dirty();
        let _ = app.workspaces.assembly.resolve_and_sync();
        let out_stale_mate = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let stale_mate_texts: Vec<String> = collect_painted_texts(&out_stale_mate)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            stale_mate_texts
                .iter()
                .any(|t| t.contains("VERALTET / STALE — NEUBERECHNUNG ERFORDERLICH")),
            "Editing mate must immediately paint Frame-0 STALE banner"
        );
        assert!(
            !stale_mate_texts
                .iter()
                .any(|t| t.contains("BEREICH KONSERVATIV GEPRUEFT")),
            "Zero stale green frame allowed after mate edit!"
        );

        let cfg_lim = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("limit config");
        let id_lim = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("limit id");
        app.handle_assembly_action(AssemblyUiAction::RunMotionStudy {
            config: cfg_lim,
            identity: id_lim,
        });
        assert!(
            c15_wait_for_worker_poll(&mut app, 30),
            "limit-violated motion study completed"
        );
        assert_eq!(
            app.workspaces
                .assembly
                .motion_report
                .as_ref()
                .map(|r| r.status),
            Some(MotionStudyStatus::IncompleteUnverified)
        );
        let out_inc = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let inc_texts: Vec<String> = collect_painted_texts(&out_inc)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(inc_texts
            .iter()
            .any(|t| t.contains("UNVOLLSTAENDIG / NICHT VERIFIZIERT")));
        assert!(!inc_texts
            .iter()
            .any(|t| t.contains("BEREICH KONSERVATIV GEPRUEFT")));

        // Also test fixed target -> IncompleteUnverified (never green!)
        app.workspaces.assembly.motion_target_comp_id = Some(base_id);
        let cfg_fix = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("fixed target config");
        let id_fix = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("fixed target id");
        app.handle_assembly_action(AssemblyUiAction::RunMotionStudy {
            config: cfg_fix,
            identity: id_fix,
        });
        assert!(
            c15_wait_for_worker_poll(&mut app, 30),
            "fixed-target motion study completed"
        );
        let fix_status = app
            .workspaces
            .assembly
            .motion_report
            .as_ref()
            .map(|r| r.status);
        assert!(
            matches!(
                fix_status,
                Some(MotionStudyStatus::IncompleteUnverified | MotionStudyStatus::Failed)
            ),
            "fixed target must fail closed as IncompleteUnverified/Failed, got {fix_status:?}"
        );

        // 7. Restore clean clear assembly (fresh empty Undo stack via load_assembly) -> VerifiedRange
        //    -> Pure non-mutating frame preview scrub (0 Undo, doc unchanged)
        //    -> Explicit atomic ApplyMotionPreviewPose (0 Undo on error/no-op, EXACTLY 1 Undo on valid move!)
        let mut clean_asm = asm.clone();
        if let Some(p) = clean_asm.components.iter_mut().find(|c| c.id == pin_id) {
            p.suppressed = true;
        }
        app.workspaces.assembly.load_assembly(clean_asm);
        let _ = app.workspaces.assembly.resolve_and_sync();
        app.workspaces.assembly.motion_target_comp_id = Some(slider_id);
        app.workspaces.assembly.motion_kind = MotionKind::TranslateMm;
        app.workspaces.assembly.motion_axis = MateAxis::X;
        app.workspaces.assembly.motion_start = 0.0;
        app.workspaces.assembly.motion_end = 60.0;
        app.workspaces.assembly.motion_steps = 3;
        app.workspaces.assembly.motion_coverage_mode = MotionCoverageMode::ConservativeInterval;
        assert!(!app.workspaces.assembly.can_undo());
        assert!(!app.workspaces.assembly.can_redo());

        let cfg_apply = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("apply config");
        let id_apply = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("apply id");
        app.handle_assembly_action(AssemblyUiAction::RunMotionStudy {
            config: cfg_apply,
            identity: id_apply,
        });
        assert!(
            c15_wait_for_worker_poll(&mut app, 30),
            "clean clear motion study completed"
        );
        assert_eq!(
            app.workspaces
                .assembly
                .motion_report
                .as_ref()
                .map(|r| r.status),
            Some(MotionStudyStatus::VerifiedRange)
        );
        let base_asm_hash = ContentHash::from_json(&app.workspaces.assembly.assembly);

        // Pure non-mutating preview scrub across all frames -> 0 Undo, exact unchanged assembly!
        for idx in 0..3 {
            app.workspaces.assembly.motion_preview_frame_idx = Some(idx);
            let _ = ctx.run(egui::RawInput::default(), |ctx| {
                app.show_assembly_panel(ctx);
            });
            assert_eq!(
                ContentHash::from_json(&app.workspaces.assembly.assembly),
                base_asm_hash,
                "frame preview scrub #{idx} must NEVER mutate live assembly"
            );
            assert!(
                !app.workspaces.assembly.can_undo(),
                "frame preview scrub #{idx} must push 0 Undo entries"
            );
        }

        // Error case (out-of-bounds frame 999) -> Err, 0 Undo, untouched assembly!
        assert!(app.apply_motion_preview_pose(999).is_err());
        assert!(!app.workspaces.assembly.can_undo());
        assert_eq!(
            ContentHash::from_json(&app.workspaces.assembly.assembly),
            base_asm_hash
        );

        // No-op case (frame 0 at x=0.0 matches base pose) -> Ok(()), 0 Undo pushed!
        app.apply_motion_preview_pose(0)
            .expect("frame 0 no-op pose apply");
        assert!(
            !app.workspaces.assembly.can_undo(),
            "no-op pose apply must push 0 Undo entries"
        );
        assert_eq!(
            ContentHash::from_json(&app.workspaces.assembly.assembly),
            base_asm_hash
        );

        // Valid moved frame (frame 2 at x=60.0) -> EXACTLY 1 atomic Undo step!
        app.handle_assembly_action(AssemblyUiAction::ApplyMotionPreviewPose { frame_index: 2 });
        let applied_asm_hash = ContentHash::from_json(&app.workspaces.assembly.assembly);
        assert_ne!(applied_asm_hash, base_asm_hash);
        let slider_tx_after = app
            .workspaces
            .assembly
            .assembly
            .components
            .iter()
            .find(|c| c.id == slider_id)
            .expect("slider after apply")
            .translation_mm;
        assert!(
            (slider_tx_after[0] - 60.0).abs() < 1e-6,
            "applied frame 2 must move SliderCarriage to x=60.0, got {:?}",
            slider_tx_after
        );
        assert!(app.workspaces.assembly.can_undo());
        assert!(!app.workspaces.assembly.can_redo());
        // Old report must immediately be STALE on Frame 0 after pose apply!
        assert!(!app.workspaces.assembly.motion_stale_reasons.is_empty());

        // Single RibbonAction::Undo in CenterMode::Assembly restores exact original assembly AND empties Undo stack!
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert_eq!(
            ContentHash::from_json(&app.workspaces.assembly.assembly),
            base_asm_hash,
            "single Undo must restore exact pre-apply assembly"
        );
        assert!(
            !app.workspaces.assembly.can_undo(),
            "ApplyMotionPreviewPose must have pushed EXACTLY ONE Undo snapshot"
        );
        assert!(app.workspaces.assembly.can_redo());

        // Single RibbonAction::Redo restores exact applied pose AND empties Redo stack!
        app.handle_ribbon_action(&ctx, RibbonAction::Redo);
        assert_eq!(
            ContentHash::from_json(&app.workspaces.assembly.assembly),
            applied_asm_hash,
            "single Redo must restore exact applied pose"
        );
        assert!(!app.workspaces.assembly.can_redo());

        // 8. Save & Reopen disposable temp `.hcasm` AND `.hcproj` copies via Cycle 13 safe I/O
        let hcasm_path = tmp.join("c16_motion_rig.hcasm");
        let hcproj_path = tmp.join("c16_motion_rig.hcproj");
        app.workspaces
            .assembly
            .assembly
            .save_to_file(&hcasm_path)
            .expect("safe save .hcasm");
        app.save_hcproj_to_path(&hcproj_path)
            .expect("safe save .hcproj");

        for (kind, path) in [(".hcasm", &hcasm_path), (".hcproj", &hcproj_path)] {
            let mut reopened = HainbuchCadApp::new_headless_for_test(PartDocument::empty("Cold"));
            reopened.open_part_or_project_path(path);
            reopened.center_mode = CenterMode::Assembly;
            let _ = reopened.workspaces.assembly.resolve_and_sync();

            assert_eq!(
                reopened.workspaces.assembly.assembly.name, "C16_ManualMotionRig",
                "reopened {kind} assembly name must match"
            );
            assert_eq!(
                ContentHash::from_json(&reopened.workspaces.assembly.assembly),
                applied_asm_hash,
                "reopened {kind} assembly ContentHash (poses + mates) must match exactly"
            );
            assert_eq!(
                reopened.workspaces.assembly.assembly.mates.len(),
                1,
                "reopened {kind} must preserve LimitDistance mate"
            );
            assert_eq!(
                reopened
                    .workspaces
                    .assembly
                    .assembly
                    .components
                    .iter()
                    .find(|c| c.id == slider_id)
                    .expect("reopened slider")
                    .translation_mm
                    .map(f64::to_bits),
                slider_tx_after.map(f64::to_bits),
                "reopened {kind} must preserve bit-exact applied pose"
            );
            assert!(
                reopened.workspaces.assembly.motion_report.is_none(),
                "reopened {kind} must start with zero stale motion report"
            );

            // Clean fresh async motion study on reopened assembly (sweep back -60..0 within 0..70 limit!)
            reopened.workspaces.assembly.motion_target_comp_id = Some(slider_id);
            reopened.workspaces.assembly.motion_kind = MotionKind::TranslateMm;
            reopened.workspaces.assembly.motion_axis = MateAxis::X;
            reopened.workspaces.assembly.motion_start = -40.0;
            reopened.workspaces.assembly.motion_end = 0.0;
            reopened.workspaces.assembly.motion_steps = 5;
            reopened.workspaces.assembly.motion_coverage_mode =
                MotionCoverageMode::ConservativeInterval;
            let rcfg = reopened
                .workspaces
                .assembly
                .build_motion_study_config()
                .expect("reopened config");
            let rid = reopened
                .workspaces
                .assembly
                .compute_live_motion_identity()
                .expect("reopened id");
            reopened.handle_assembly_action(AssemblyUiAction::RunMotionStudy {
                config: rcfg,
                identity: rid,
            });
            assert!(
                c15_wait_for_worker_poll(&mut reopened, 30),
                "fresh motion study on reopened {kind} completed"
            );
            assert_eq!(
                reopened
                    .workspaces
                    .assembly
                    .motion_report
                    .as_ref()
                    .map(|r| r.status),
                Some(MotionStudyStatus::VerifiedRange),
                "fresh motion study on reopened {kind} must achieve VerifiedRange"
            );
        }

        let examples_after = c14_snapshot_examples_sha256();
        assert_eq!(
            examples_before, examples_after,
            "examples/ must remain 100% read-only and byte-identical"
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Cycle 16 Priority 4 — Deterministic Barrier Race & Lifecycle Cancellation Suite (ZERO sleep
    /// as sole proof): holds Job A at `MotionJobTestGate` while mutating inputs/mates, starting
    /// Job B, executing Undo, and switching assemblies via `.hcasm` open.
    #[test]
    fn c16_p4_deterministic_barrier_race_late_result_and_lifecycle_cancel() {
        use crate::document::worker::MotionJobTestGate;
        use hainbuch_core::assembly::{
            run_motion_study_with_config, MateAxis, MotionCoverageMode, MotionKind,
            MotionStudyStatus,
        };

        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_cycle16_motion_races_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).expect("create temp dir");

        let (mut asm, _base_id, slider_id, pin_id, _mate_id) =
            c16_make_narrow_obstacle_motion_assembly();
        if let Some(p) = asm.components.iter_mut().find(|c| c.id == pin_id) {
            p.suppressed = true;
        }

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("RacePart"));
        app.center_mode = CenterMode::Assembly;
        app.workspaces.assembly.load_assembly(asm.clone());
        let _ = app.workspaces.assembly.resolve_and_sync();
        app.workspaces.assembly.motion_target_comp_id = Some(slider_id);
        app.workspaces.assembly.motion_kind = MotionKind::TranslateMm;
        app.workspaces.assembly.motion_axis = MateAxis::X;
        app.workspaces.assembly.motion_start = 0.0;
        app.workspaces.assembly.motion_end = 30.0;
        app.workspaces.assembly.motion_steps = 4;
        app.workspaces.assembly.motion_coverage_mode = MotionCoverageMode::ConservativeInterval;

        // Pre-compute a real VerifiedRange report for Config A to test late-arrival harvest rejection
        let cfg_a = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("cfg A");
        let id_a = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("id A");
        let real_report_a =
            run_motion_study_with_config(&app.workspaces.assembly.assembly, &cfg_a, None);
        assert_eq!(real_report_a.status, MotionStudyStatus::VerifiedRange);

        // 1. Hold Job A at post-compute barrier -> mutate motion_end -> Frame-0 show_assembly_panel
        //    immediately bumps generation & cancels Job A -> release A -> late Result A rejected!
        let (gate_a, mut handle_a) = MotionJobTestGate::pair(false);
        let gen_a = app
            .submit_async_motion_study_with_test_gate(cfg_a.clone(), id_a.clone(), gate_a)
            .expect("submit barrier Job A");
        assert!(
            handle_a.wait_entered(std::time::Duration::from_secs(15)),
            "Job A deterministically reached post-compute barrier"
        );
        app.workspaces.assembly.motion_end = 55.0;
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        assert!(
            app.in_flight_motion_job.is_none(),
            "input edit while Job A is in flight must immediately cancel in_flight_motion_job"
        );
        assert!(!app.workspaces.assembly.motion_job_running);
        assert!(app.workspaces.assembly.motion_job_generation > gen_a);
        handle_a.release();
        assert!(!app.poll_background_worker_once());

        // Direct late delivery of real Result A (both old gen AND forced current gen with old identity) -> rejected!
        assert!(
            !app.deliver_motion_study_result(
                asm.name.clone(),
                gen_a,
                id_a.clone(),
                real_report_a.clone(),
            ),
            "late Result A (old gen) must be rejected fail-closed"
        );
        assert!(
            !app.deliver_motion_study_result(
                asm.name.clone(),
                app.workspaces.assembly.motion_job_generation,
                id_a.clone(),
                real_report_a.clone(),
            ),
            "late Result A (old identity even with live gen) must be rejected fail-closed"
        );
        assert!(
            app.workspaces.assembly.motion_report.is_none(),
            "rejected Result A must NEVER install a green report"
        );
        assert!(app
            .workspaces
            .assembly
            .motion_last_discarded_notice
            .as_deref()
            .is_some_and(|n| n.contains("verworfen")));

        // 2. Active newer Job B held at pre-compute barrier while late Result A arrives ->
        //    MUST reject A WITHOUT clearing `in_flight_motion_job` for Job B or flipping banner green!
        let cfg_b = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("cfg B");
        let id_b = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("id B");
        let (gate_b, mut handle_b) = MotionJobTestGate::pair(true);
        let gen_b = app
            .submit_async_motion_study_with_test_gate(cfg_b, id_b.clone(), gate_b)
            .expect("submit barrier Job B");
        assert!(
            handle_b.wait_entered(std::time::Duration::from_secs(10)),
            "Job B deterministically reached pre-compute barrier"
        );
        assert!(
            !app.deliver_motion_study_result(
                asm.name.clone(),
                gen_a,
                id_a.clone(),
                real_report_a.clone(),
            ),
            "late Result A arriving while Job B is active must be rejected"
        );
        assert_eq!(
            app.in_flight_motion_job.as_ref().map(|j| j.generation),
            Some(gen_b),
            "late Result A must NEVER consume or clear in_flight_motion_job belonging to newer Job B!"
        );
        assert!(app.workspaces.assembly.motion_job_running);
        assert!(app.workspaces.assembly.motion_report.is_none());

        // Release Job B -> polls cleanly to VerifiedRange and clears in_flight_motion_job!
        handle_b.release();
        assert!(
            c15_wait_for_worker_poll(&mut app, 30),
            "Job B completed cleanly after release"
        );
        assert!(app.in_flight_motion_job.is_none());
        assert!(!app.workspaces.assembly.motion_job_running);
        assert_eq!(
            app.workspaces.assembly.motion_captured_identity.as_ref(),
            Some(&id_b)
        );
        assert_eq!(
            app.workspaces
                .assembly
                .motion_report
                .as_ref()
                .map(|r| r.status),
            Some(MotionStudyStatus::VerifiedRange)
        );

        // 3. Undo while Job C is held at barrier -> immediately cancels Job C & bumps generation!
        app.apply_motion_preview_pose(1)
            .expect("apply pose to create assembly undo entry");
        assert!(app.workspaces.assembly.can_undo());
        let cfg_c = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("cfg C");
        let id_c = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("id C");
        let (gate_c, mut handle_c) = MotionJobTestGate::pair(true);
        let gen_c = app
            .submit_async_motion_study_with_test_gate(cfg_c, id_c.clone(), gate_c)
            .expect("submit barrier Job C");
        assert!(
            handle_c.wait_entered(std::time::Duration::from_secs(10)),
            "Job C reached pre-compute barrier"
        );
        app.handle_ribbon_action(&ctx, RibbonAction::Undo);
        assert!(
            app.in_flight_motion_job.is_none(),
            "Undo must immediately cancel in-flight motion Job C"
        );
        assert!(!app.workspaces.assembly.motion_job_running);
        assert!(app.workspaces.assembly.motion_job_generation > gen_c);
        handle_c.release();
        assert!(!app.deliver_motion_study_result(
            asm.name.clone(),
            gen_c,
            id_c,
            real_report_a.clone(),
        ));

        // 4. Switch assembly via `.hcasm` open while Job D is held at barrier -> cancels Job D!
        let mut alt_asm = asm.clone();
        alt_asm.name = "C16_SwitchedRig".into();
        let alt_hcasm = tmp.join("c16_switched.hcasm");
        alt_asm.save_to_file(&alt_hcasm).expect("save alt hcasm");

        let cfg_d = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("cfg D");
        let id_d = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("id D");
        let (gate_d, mut handle_d) = MotionJobTestGate::pair(true);
        let gen_d = app
            .submit_async_motion_study_with_test_gate(cfg_d, id_d.clone(), gate_d)
            .expect("submit barrier Job D");
        assert!(
            handle_d.wait_entered(std::time::Duration::from_secs(10)),
            "Job D reached pre-compute barrier"
        );
        app.open_part_or_project_path(&alt_hcasm);
        assert_eq!(app.workspaces.assembly.assembly.name, "C16_SwitchedRig");
        assert!(
            app.in_flight_motion_job.is_none(),
            "Switching assembly via .hcasm open must immediately cancel in-flight motion Job D"
        );
        assert!(!app.workspaces.assembly.motion_job_running);
        assert!(app.workspaces.assembly.motion_job_generation > gen_d);
        handle_d.release();
        assert!(!app.deliver_motion_study_result(asm.name, gen_d, id_d, real_report_a));

        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Cycle 16 Priority 5 — Deterministic Cancellation Under Active OCCT Kernel Contention
    /// through `HainbuchCadApp` (`RunMotionStudy` -> `CancelMotionStudy`), recording honest
    /// `occt_mutex_wait_ms` vs `compute_ms` without weakening any timing gate.
    #[test]
    fn c16_p5_app_deterministic_cancellation_under_occt_contention() {
        use crate::document::worker::MotionJobTestGate;
        use hainbuch_core::assembly::{
            MateAxis, MotionCoverageMode, MotionKind, MotionStudyStatus,
        };
        use hainbuch_core::evidence::ContentHash;
        use hainbuch_kernel::BrepSolid;
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::sync::Arc;

        let (mut asm, _base_id, slider_id, pin_id, _mate_id) =
            c16_make_narrow_obstacle_motion_assembly();
        if let Some(p) = asm.components.iter_mut().find(|c| c.id == pin_id) {
            p.suppressed = true;
        }

        let ctx = egui::Context::default();
        let mut app = HainbuchCadApp::new_headless_for_test(PartDocument::empty("ContendPart"));
        app.center_mode = CenterMode::Assembly;
        app.workspaces.assembly.load_assembly(asm);
        let _ = app.workspaces.assembly.resolve_and_sync();
        app.workspaces.assembly.motion_target_comp_id = Some(slider_id);
        app.workspaces.assembly.motion_kind = MotionKind::TranslateMm;
        app.workspaces.assembly.motion_axis = MateAxis::X;
        app.workspaces.assembly.motion_start = 0.0;
        app.workspaces.assembly.motion_end = 50.0;
        app.workspaces.assembly.motion_steps = 10;
        app.workspaces.assembly.motion_coverage_mode = MotionCoverageMode::ConservativeInterval;
        let orig_asm_hash = ContentHash::from_json(&app.workspaces.assembly.assembly);

        // Launch competing thread actively exercising OCCT kernel work (`g_occt_kernel_mutex`)
        let stop_contender = Arc::new(AtomicBool::new(false));
        let (started_tx, started_rx) = std::sync::mpsc::channel();
        let stop_clone = Arc::clone(&stop_contender);
        let contender = std::thread::Builder::new()
            .name("c16-app-occt-contender".into())
            .spawn(move || {
                let block = BrepSolid::make_box([45.0, 35.0, 25.0], [0.0, 0.0, 0.0]).expect("box");
                let bore =
                    BrepSolid::make_cylinder(10.0, 40.0, [22.5, -2.0, 12.5], [0.0, 1.0, 0.0])
                        .expect("cyl");
                let cut = block.cut(&bore).expect("cut");
                let _ = started_tx.send(());
                while !stop_clone.load(Ordering::Acquire) {
                    let _ = cut.project_hlr([0.35, 0.55, 0.75], [0.0, 1.0, 0.0], 0.35);
                }
            })
            .expect("spawn contender");
        started_rx
            .recv_timeout(std::time::Duration::from_secs(15))
            .expect("contender active");

        // 1. Measure real uncancelled motion study under contention via HainbuchCadApp
        let prof_before = hainbuch_kernel::occt_mutex_profile();
        let cfg1 = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("cfg1");
        let id1 = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("id1");
        app.handle_assembly_action(AssemblyUiAction::RunMotionStudy {
            config: cfg1,
            identity: id1,
        });
        assert!(
            c15_wait_for_worker_poll(&mut app, 45),
            "contended app motion study completed"
        );
        let prof_after = hainbuch_kernel::occt_mutex_profile();
        let rep = app
            .workspaces
            .assembly
            .motion_report
            .as_ref()
            .expect("contended report");
        assert_eq!(rep.status, MotionStudyStatus::VerifiedRange);
        let timing = rep.timing;
        let delta_contended = prof_after.contended.saturating_sub(prof_before.contended);
        let delta_wait_ms = prof_after
            .total_wait_ns
            .saturating_sub(prof_before.total_wait_ns) as f64
            / 1_000_000.0;

        // 2. Start barrier-gated heavier sweep under LIVE OCCT contention -> render running UI
        //    ("Abbrechen" visible) -> trigger CancelMotionStudy -> verify prompt unwind while
        //    contender is STILL running, honest ABGEBROCHEN banner, 0 Undo, untouched assembly!
        app.workspaces.assembly.motion_steps = 36;
        let cfg2 = app
            .workspaces
            .assembly
            .build_motion_study_config()
            .expect("cfg2");
        let id2 = app
            .workspaces
            .assembly
            .compute_live_motion_identity()
            .expect("id2");
        let (gate, mut handle) = MotionJobTestGate::pair(true);
        let _ = app
            .submit_async_motion_study_with_test_gate(cfg2, id2, gate)
            .expect("submit contended cancel job");
        assert!(
            handle.wait_entered(std::time::Duration::from_secs(10)),
            "contended cancel job entered worker"
        );
        let out_running = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let running_texts: Vec<String> = collect_painted_texts(&out_running)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(
            running_texts.iter().any(|t| t.contains("Abbrechen")),
            "running async motion study must paint explicit Abbrechen button"
        );

        handle.release();
        std::thread::yield_now();
        let t_cancel = std::time::Instant::now();
        app.handle_assembly_action(AssemblyUiAction::CancelMotionStudy);
        let cancel_ui_ms = t_cancel.elapsed().as_secs_f64() * 1000.0;
        assert!(
            cancel_ui_ms < 15.0,
            "CancelMotionStudy under OCCT contention must stay non-blocking, took {cancel_ui_ms:.3} ms"
        );
        assert!(app.in_flight_motion_job.is_none());
        assert!(!app.workspaces.assembly.motion_job_running);

        // Verify worker thread unwinds cleanly WHILE contender is STILL holding OCCT mutex!
        let t_unwind = std::time::Instant::now();
        let unwind_deadline = std::time::Instant::now() + std::time::Duration::from_secs(15);
        while app.worker.active_thread_count() > 0 && std::time::Instant::now() < unwind_deadline {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let unwind_ms = t_unwind.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(
            app.worker.active_thread_count(),
            0,
            "cancelled motion study thread must exit cleanly under active OCCT contention"
        );

        stop_contender.store(true, Ordering::Release);
        let _ = contender.join();

        let out_cancelled = ctx.run(egui::RawInput::default(), |ctx| {
            app.show_assembly_panel(ctx);
        });
        let cancelled_texts: Vec<String> = collect_painted_texts(&out_cancelled)
            .into_iter()
            .map(|(t, _)| t)
            .collect();
        assert!(cancelled_texts.iter().any(|t| t.contains("ABGEBROCHEN")));
        assert!(!cancelled_texts
            .iter()
            .any(|t| t.contains("BEREICH KONSERVATIV GEPRUEFT")));
        assert!(!app.workspaces.assembly.can_undo());
        assert_eq!(
            ContentHash::from_json(&app.workspaces.assembly.assembly),
            orig_asm_hash
        );

        eprintln!(
            "[CYCLE16_P5_APP_CONTENTION] total_elapsed_ms={:.2} base_build_ms={:.2} occt_mutex_wait_ms={:.2} compute_ms={:.2} kernel_contended_locks={} kernel_total_wait_ms={:.2} cancel_ui_ms={:.3} unwind_under_contention_ms={:.2}",
            timing.total_elapsed_ms,
            timing.base_build_ms,
            timing.occt_mutex_wait_ms,
            timing.compute_ms,
            delta_contended,
            delta_wait_ms,
            cancel_ui_ms,
            unwind_ms
        );
    }
}
