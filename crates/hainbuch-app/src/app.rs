//! Thin Desktop Application Coordinator for Hainbuch CAD 3.0.
//! Delegates cleanly to modular subsystems: `document`, `viewport`, `commands`, `ui`, and `workspaces`.

use crate::commands::{PendingFeatureCmd, PendingFeatureType};
use crate::document::{autosave, DocumentController};
use crate::ui::dialogs::{draw_dialogs, DialogAction, MeasurePick};
use crate::ui::feature_manager::{draw_feature_manager, FeatureManagerState, FeatureTreeAction};
use crate::ui::property_manager::{draw_property_manager_panel, PropertyAction};
use crate::ui::ribbon::{draw_command_ribbon, RibbonAction};
use crate::ui::status_bar::draw_status_bar;
use crate::ui::theme::{apply_hainbuch_theme, CAD_BLUE, CAD_GREEN, CAD_NAVY};
use crate::ui::{CenterMode, RibbonTab, ViewportTool};
use crate::viewport::{
    draw_view_cube, pick_marquee, pick_mesh_bvh, CadGpuResources, CadViewportCallback, DisplayMode,
    MarqueeMode, MeshBvh, OrbitCamera, SectionViewManager, SelectionEngine, StandardView,
};
use crate::workspaces::EngineeringWorkspaces;
use egui::{Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use glam::Vec3;
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::{BasePlane, FaceSignature, FeatureKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;

pub struct HainbuchCadApp {
    ctrl: DocumentController,
    camera: OrbitCamera,
    bvh: MeshBvh,
    selection: SelectionEngine,
    section: SectionViewManager,
    display_mode: DisplayMode,
    show_grid: bool,
    show_planes: bool,

    ribbon_tab: RibbonTab,
    center_mode: CenterMode,
    tool: ViewportTool,
    tree_state: FeatureManagerState,
    pending_cmd: Option<PendingFeatureCmd>,
    workspaces: EngineeringWorkspaces,

    // Interactive marquee drag state in 3D viewport
    marquee_start: Option<Pos2>,
    marquee_current: Option<Pos2>,

    measure_picks: Vec<MeasurePick>,
    show_mass_modal: bool,
    show_view_popup: bool,
    show_recovery_prompt: bool,
    status_toast: String,
    gpu_backend_name: String,
}

impl HainbuchCadApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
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

        let ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let bvh = MeshBvh::build(&ctrl.mesh, ctrl.mesh_revision);
        let mut camera = OrbitCamera::default();
        camera.fit_bbox(ctrl.mass_props.bbox_min, ctrl.mass_props.bbox_max);

        Self {
            ctrl,
            camera,
            bvh,
            selection: SelectionEngine::default(),
            section: SectionViewManager::default(),
            display_mode: DisplayMode::ShadedWithEdges,
            show_grid: true,
            show_planes: true,
            ribbon_tab: RibbonTab::Features,
            center_mode: CenterMode::Viewport3D,
            tool: ViewportTool::Select,
            tree_state: FeatureManagerState::default(),
            pending_cmd: None,
            workspaces: EngineeringWorkspaces::default(),
            marquee_start: None,
            marquee_current: None,
            measure_picks: Vec::new(),
            show_mass_modal: false,
            show_view_popup: false,
            show_recovery_prompt: autosave::has_recovery_autosave(),
            status_toast: "Hainbuch CAD 3.0 bereit (Spannflansch DN110 geladen)".into(),
            gpu_backend_name,
        }
    }

    fn create_new_sketch_on_plane(&mut self, plane: BasePlane) {
        self.ctrl.push_undo_atomic();
        let n = self
            .ctrl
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
            + 1;
        let id = self.ctrl.doc.push_feature(
            format!("Skizze{n} ({})", plane.label()),
            FeatureKind::Sketch {
                plane: PlaneRef::new(plane, 0.0),
                sketch: Sketch2D::new(),
            },
        );
        self.tree_state.selected_feature = Some(id);
        self.pending_cmd = None;
        self.center_mode = CenterMode::Sketch2D;
        self.ribbon_tab = RibbonTab::Sketch;
        self.workspaces.sketch.set_tool(crate::commands::SketchTool::Line);
        self.ctrl.rebuild();
        self.status_toast = format!(
            "Neue leere Skizze{n} auf {} geoeffnet — direkt mit der Maus zeichnen",
            plane.label()
        );
    }

    fn create_sketch_on_selected_face(&mut self) {
        let primary_f = self.selection.primary_face();
        let target_face = self
            .ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.id == primary_f && f.is_planar)
            .or_else(|| {
                self.ctrl
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.is_planar && f.normal[1] > 0.9)
            })
            .or_else(|| self.ctrl.mesh.faces.iter().find(|f| f.is_planar));

        if let Some(fmeta) = target_face {
            let sig = FaceSignature::from(fmeta);
            let fid_num = fmeta.id;
            self.ctrl.push_undo_atomic();
            let id = self.ctrl.doc.push_feature(
                format!("Skizze auf Flaeche #{fid_num}"),
                FeatureKind::SketchOnFace {
                    face_id: fid_num,
                    face_signature: sig,
                    fallback_plane: PlaneRef::new(BasePlane::Top, 0.0),
                    sketch: Sketch2D::new(),
                },
            );
            self.tree_state.selected_feature = Some(id);
            self.pending_cmd = None;
            self.center_mode = CenterMode::Sketch2D;
            self.ribbon_tab = RibbonTab::Sketch;
            self.ctrl.rebuild();
            self.status_toast = format!("Leere Skizze auf planarer Flaeche #{fid_num} erstellt");
        } else {
            self.status_toast = "Keine planare Flaeche am Grundkoerper gefunden".into();
        }
    }

    fn start_feature_command(&mut self, cmd_type: PendingFeatureType) {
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
                | PendingFeatureType::BooleanCombine
        );
        if needs_sketch && sk_id.is_none() {
            self.status_toast =
                "Bitte zuerst eine Skizze erstellen (Reiter 'Skizze' -> Neue Skizze)".into();
            return;
        }

        let mut cmd = PendingFeatureCmd::start(
            cmd_type,
            sk_id,
            &self.selection.selected_edges,
            &self.selection.selected_faces,
        );
        cmd.update_preview_if_needed(&self.ctrl.doc);
        self.status_toast = format!(
            "{} im PropertyManager geoeffnet — Vorschau pruefen & mit OK bestaetigen",
            cmd_type.title_de()
        );
        self.pending_cmd = Some(cmd);
    }

    fn commit_pending_feature(&mut self) {
        let Some(cmd) = self.pending_cmd.take() else {
            return;
        };
        self.ctrl.push_undo_atomic();
        let fid = self.ctrl.doc.push_feature(cmd.name.clone(), cmd.kind);
        self.tree_state.selected_feature = Some(fid);
        self.ctrl.rebuild();
        self.status_toast = format!(
            "Feature '{}' (#{fid}) uebernommen ({:.1} ms)",
            cmd.name, self.ctrl.rebuild_ms
        );
    }

    fn handle_ribbon_action(&mut self, act: RibbonAction) {
        match act {
            RibbonAction::None => {}
            RibbonAction::StartFeatureCmd(t) => self.start_feature_command(t),
            RibbonAction::NewSketchOnPlane(p) => self.create_new_sketch_on_plane(p),
            RibbonAction::NewSketchOnFace => self.create_sketch_on_selected_face(),
            RibbonAction::NewEmptyPart => {
                self.pending_cmd = None;
                self.tree_state.selected_feature = None;
                self.selection.clear();
                self.ctrl
                    .replace_document(PartDocument::empty("Neues_Teil"), None, None, true);
                self.status_toast = "Neues leeres Teil erstellt — beginne mit einer 2D-Skizze".into();
            }
            RibbonAction::LoadSampleFlange => {
                self.pending_cmd = None;
                self.tree_state.selected_feature = None;
                self.selection.clear();
                self.ctrl.replace_document(
                    PartDocument::sample_hainbuch_flange(),
                    None,
                    None,
                    true,
                );
                self.camera
                    .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
                self.status_toast = "HAINBUCH Spannflansch DN110 geladen".into();
            }
            RibbonAction::OpenHcad => {
                if let Some(p) = rfd::FileDialog::new()
                    .add_filter("Hainbuch CAD", &["hcad", "json"])
                    .pick_file()
                {
                    match PartDocument::load_from_file(&p) {
                        Ok(loaded) => {
                            self.pending_cmd = None;
                            self.tree_state.selected_feature = None;
                            self.selection.clear();
                            self.ctrl
                                .replace_document(loaded, Some(p.clone()), None, true);
                            self.camera.fit_bbox(
                                self.ctrl.mass_props.bbox_min,
                                self.ctrl.mass_props.bbox_max,
                            );
                            self.status_toast = format!("Geoeffnet: {}", p.display());
                        }
                        Err(e) => self.status_toast = format!("Oeffnen fehlgeschlagen: {e}"),
                    }
                }
            }
            RibbonAction::SaveHcad => {
                self.ctrl.commit_transaction();
                let target = self.ctrl.current_file.clone().or_else(|| {
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.hcad", self.ctrl.doc.name))
                        .add_filter("Hainbuch CAD", &["hcad"])
                        .save_file()
                });
                if let Some(p) = target {
                    match self.ctrl.doc.save_to_file(&p) {
                        Ok(()) => {
                            self.ctrl.current_file = Some(p.clone());
                            self.ctrl.dirty = false;
                            autosave::clear_autosave();
                            self.status_toast = format!("Gespeichert: {}", p.display());
                        }
                        Err(e) => self.status_toast = format!("Speicherfehler: {e}"),
                    }
                }
            }
            RibbonAction::SaveAsHcad => {
                self.ctrl.commit_transaction();
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name(format!("{}.hcad", self.ctrl.doc.name))
                    .add_filter("Hainbuch CAD", &["hcad"])
                    .save_file()
                {
                    match self.ctrl.doc.save_to_file(&p) {
                        Ok(()) => {
                            self.ctrl.current_file = Some(p.clone());
                            self.ctrl.dirty = false;
                            autosave::clear_autosave();
                            self.status_toast = format!("Gespeichert unter: {}", p.display());
                        }
                        Err(e) => self.status_toast = format!("Speicherfehler: {e}"),
                    }
                }
            }
            RibbonAction::OpenProjectPackage => {
                if let Some(p) = rfd::FileDialog::new()
                    .add_filter("Hainbuch Projektpaket", &["hcproj"])
                    .pick_file()
                {
                    let extract_dir = std::env::temp_dir().join(format!(
                        "hainbuch_proj_{}",
                        std::time::SystemTime::now()
                            .duration_since(std::time::UNIX_EPOCH)
                            .map(|d| d.as_secs())
                            .unwrap_or(0)
                    ));
                    match ProjectPackage::open_hcproj(&p, &extract_dir) {
                        Ok(pkg) => {
                            self.pending_cmd = None;
                            self.tree_state.selected_feature = None;
                            self.selection.clear();
                            if let Some(drw) = pkg.drawing {
                                self.workspaces.drawing.drawing_cfg = drw;
                                self.workspaces.drawing.drawing_out = None;
                            }
                            if let Some(asm) = pkg.assembly {
                                self.workspaces.assembly.assembly = asm;
                                self.workspaces.assembly.assembly_out = None;
                            }
                            self.ctrl
                                .replace_document(pkg.part, None, Some(p.clone()), true);
                            self.camera.fit_bbox(
                                self.ctrl.mass_props.bbox_min,
                                self.ctrl.mass_props.bbox_max,
                            );
                            self.status_toast =
                                format!("Projektpaket '{}' (SHA-256 geprueft) geladen", p.display());
                        }
                        Err(e) => {
                            self.status_toast = format!("Projektpaket-Fehler: {e}");
                        }
                    }
                }
            }
            RibbonAction::SaveProjectPackage => {
                self.ctrl.commit_transaction();
                let default_name = format!("{}.hcproj", self.ctrl.doc.name);
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name(default_name)
                    .add_filter("Hainbuch Projektpaket", &["hcproj"])
                    .save_file()
                {
                    let pkg = ProjectPackage::from_part(
                        self.ctrl.doc.clone(),
                        Some(self.workspaces.drawing.drawing_cfg.clone()),
                        Some(self.workspaces.assembly.assembly.clone()),
                    );
                    match pkg.save_hcproj(&p) {
                        Ok(manifest) => {
                            self.ctrl.current_project_file = Some(p.clone());
                            self.ctrl.dirty = false;
                            autosave::clear_autosave();
                            self.status_toast = format!(
                                "Projektpaket gespeichert ({} SHA-256 Eintraege): {}",
                                manifest.sha256_inventory.len(),
                                p.display()
                            );
                        }
                        Err(e) => self.status_toast = format!("Projektpaket-Fehler: {e}"),
                    }
                }
            }
            RibbonAction::ImportStep => {
                if let Some(p) = rfd::FileDialog::new()
                    .add_filter("STEP CAD", &["step", "stp", "STEP", "STP"])
                    .pick_file()
                {
                    self.ctrl.push_undo_atomic();
                    let fname = p
                        .file_name()
                        .map(|s| s.to_string_lossy().to_string())
                        .unwrap_or_else(|| "Import.step".into());
                    let id = self
                        .ctrl
                        .doc
                        .push_feature(fname, FeatureKind::ImportedStep { path: p });
                    self.tree_state.selected_feature = Some(id);
                    self.ctrl.rebuild();
                    self.camera
                        .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
                    self.status_toast = "STEP-Modell importiert (Tipp: als .hcproj speichern fuer portable Einbettung)".into();
                }
            }
            RibbonAction::ExportStep => {
                if let (Some(solid), Some(p)) = (
                    &self.ctrl.solid,
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.step", self.ctrl.doc.name))
                        .add_filter("STEP AP214", &["step", "stp"])
                        .save_file(),
                ) {
                    match solid.export_step(&p) {
                        Ok(()) => self.status_toast = format!("STEP exportiert: {}", p.display()),
                        Err(e) => self.status_toast = format!("STEP-Export fehlgeschlagen: {e}"),
                    }
                }
            }
            RibbonAction::ExportStl => {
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
            RibbonAction::RestoreAutosave => {
                if let Some(rec) = autosave::load_autosave() {
                    self.pending_cmd = None;
                    self.tree_state.selected_feature = None;
                    self.ctrl.replace_document(rec, None, None, true);
                    self.status_toast = "Autosave wiederhergestellt".into();
                } else {
                    self.status_toast = "Keine Autosave-Datei vorhanden".into();
                }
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
            RibbonAction::Undo => {
                if self.ctrl.undo_step() {
                    self.status_toast = "Rueckgaengig (Ctrl+Z)".into();
                }
            }
            RibbonAction::Redo => {
                if self.ctrl.redo_step() {
                    self.status_toast = "Wiederhergestellt (Ctrl+Y)".into();
                }
            }
            RibbonAction::Rebuild => {
                self.ctrl.rebuild();
                self.status_toast = format!("Neu aufgebaut in {:.1} ms", self.ctrl.rebuild_ms);
            }
        }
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

        // Update live Ghost Preview mesh if a PropertyManager feature command is open
        if let Some(ref mut cmd) = self.pending_cmd {
            cmd.update_preview_if_needed(&self.ctrl.doc);
        }

        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| {
                let rect = ui.max_rect();

                // Industrial light studio vertical gradient backdrop
                let mut bg = egui::Mesh::default();
                let top_col = Color32::from_rgb(235, 239, 245);
                let bot_col = Color32::from_rgb(255, 255, 255);
                bg.colored_vertex(rect.left_top(), top_col);
                bg.colored_vertex(rect.right_top(), top_col);
                bg.colored_vertex(rect.right_bottom(), bot_col);
                bg.colored_vertex(rect.left_bottom(), bot_col);
                bg.add_triangle(0, 1, 2);
                bg.add_triangle(0, 2, 3);
                ui.painter().add(egui::Shape::mesh(bg));

                let response = ui.allocate_rect(rect, Sense::click_and_drag());

                // Camera navigation: Middle or Right drag = Orbit, Shift+drag = Pan, Scroll = Zoom
                let shift = ui.input(|i| i.modifiers.shift);
                let ctrl_mod = ui.input(|i| i.modifiers.command || i.modifiers.ctrl);
                if response.dragged_by(egui::PointerButton::Middle)
                    || response.dragged_by(egui::PointerButton::Secondary)
                {
                    let delta = response.drag_delta();
                    if shift {
                        self.camera.pan(delta.x, delta.y, rect.height());
                    } else {
                        self.camera.orbit(delta.x, delta.y);
                    }
                }
                if response.hovered() {
                    let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                    if scroll.abs() > 0.01 {
                        self.camera.zoom(scroll);
                    }
                }

                // Left-drag Window (Blue, L->R) & Crossing (Green, R->L) Marquee Box Selection
                if self.tool == ViewportTool::Select {
                    if response.drag_started_by(egui::PointerButton::Primary) {
                        self.marquee_start = response.interact_pointer_pos();
                        self.marquee_current = self.marquee_start;
                    }
                    if response.dragged_by(egui::PointerButton::Primary) {
                        if self.marquee_start.is_some() {
                            self.marquee_current = response.interact_pointer_pos();
                        }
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
                                let (faces, edges) = pick_marquee(
                                    &display_mesh,
                                    &self.camera,
                                    rect.width(),
                                    rect.height(),
                                    bmin,
                                    bmax,
                                    mode,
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

                if let Some(pos) = response.hover_pos() {
                    if rect.contains(pos) && self.marquee_start.is_none() {
                        let u = (pos.x - rect.left()) / rect.width().max(1.0);
                        let v = (pos.y - rect.top()) / rect.height().max(1.0);
                        if let Some(hit) = pick_mesh_bvh(
                            &display_mesh,
                            &self.bvh,
                            &self.camera,
                            u,
                            v,
                            rect.width(),
                            rect.height(),
                            prefer_edges,
                            self.selection.filter,
                        ) {
                            self.selection.hover_face = hit.face_id.unwrap_or(0);
                            self.selection.hover_edge = hit.edge_id.unwrap_or(0);

                            if response.clicked_by(egui::PointerButton::Primary) {
                                self.selection.apply_click(
                                    hit.face_id,
                                    hit.edge_id,
                                    ctrl_mod,
                                    shift,
                                    prefer_edges,
                                );
                                if self.tool == ViewportTool::Measure {
                                    self.record_measure_pick(
                                        &display_mesh,
                                        hit.face_id,
                                        hit.edge_id,
                                        hit.hit_point,
                                    );
                                }
                            }
                        } else {
                            self.selection.hover_face = 0;
                            self.selection.hover_edge = 0;
                            if response.clicked_by(egui::PointerButton::Primary) {
                                self.selection.apply_click(None, None, ctrl_mod, shift, false);
                            }
                        }
                    }
                }

                // Render 3D scene + live Ghost Preview via native wgpu callback
                let aspect = rect.width() / rect.height().max(1.0);
                let (ghost_mesh, ghost_rev, ghost_color) = match &self.pending_cmd {
                    Some(cmd) if cmd.preview_enabled => (
                        cmd.preview_mesh.clone(),
                        cmd.preview_revision,
                        cmd.ghost_color(),
                    ),
                    _ => (None, 0, [0.14, 0.72, 0.46, 0.42]),
                };
                let cb = CadViewportCallback {
                    mesh: display_mesh.clone(),
                    revision: display_rev,
                    ghost_mesh,
                    ghost_revision: ghost_rev,
                    ghost_color,
                    view_proj: self.camera.view_proj(aspect),
                    eye_pos: self.camera.eye().to_array(),
                    base_color: self.ctrl.doc.material.base_color(),
                    cap_color: self.section.cap_color,
                    display_mode: self.display_mode,
                    show_grid: self.show_grid,
                    show_planes: self.show_planes,
                    hover_face: self.selection.hover_face,
                    hover_edge: self.selection.hover_edge,
                    selected_faces: self.selection.selected_faces.clone(),
                    selected_edges: self.selection.selected_edges.clone(),
                    cap_faces,
                    body_selected: self.selection.body_selected,
                };
                ui.painter()
                    .add(egui_wgpu::Callback::new_paint_callback(rect, cb));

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

                // Interactive 3D View Cube + XYZ Triad (top-right corner, safely below Heads-Up toolbar)
                draw_view_cube(ui, rect, &mut self.camera);

                // Floating SolidWorks Heads-Up View Toolbar (constrained strictly inside 3D viewport)
                let hud_max_w = (rect.width() - 16.0).max(200.0);
                egui::Area::new(egui::Id::new("heads_up_toolbar_v3"))
                    .fixed_pos(rect.left_top() + Vec2::new(8.0, 8.0))
                    .constrain_to(rect)
                    .show(ctx, |ui| {
                        ui.set_max_width(hud_max_w);
                        egui::Frame::popup(ui.style())
                            .fill(Color32::from_rgba_unmultiplied(248, 250, 253, 238))
                            .show(ui, |ui| {
                                ui.horizontal_wrapped(|ui| {
                                    if ui.small_button("Fit (F)").clicked() {
                                        self.camera.fit_bbox(
                                            self.ctrl.mass_props.bbox_min,
                                            self.ctrl.mass_props.bbox_max,
                                        );
                                    }
                                    if ui.small_button("Iso").clicked() {
                                        self.camera.set_standard_view(StandardView::Isometric);
                                    }
                                    if ui.small_button("Vorne").clicked() {
                                        self.camera.set_standard_view(StandardView::Front);
                                    }
                                    if ui.small_button("Oben").clicked() {
                                        self.camera.set_standard_view(StandardView::Top);
                                    }
                                    if ui.small_button("Rechts").clicked() {
                                        self.camera.set_standard_view(StandardView::Right);
                                    }
                                    ui.separator();
                                    if ui.small_button(self.display_mode.label()).clicked() {
                                        self.display_mode = self.display_mode.next();
                                    }
                                    ui.toggle_value(&mut self.section.enabled, "Schnitt");
                                    ui.toggle_value(&mut self.show_planes, "Ebenen");
                                    ui.toggle_value(&mut self.show_grid, "Raster");
                                });
                            });
                    });

                // Hover/selection geometry summary chip (bottom-left of viewport)
                if let Some(info) = self.selection_summary(&display_mesh) {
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

    fn record_measure_pick(
        &mut self,
        mesh: &hainbuch_kernel::RenderMesh,
        face_id: Option<u32>,
        edge_id: Option<u32>,
        pt: Vec3,
    ) {
        if self.measure_picks.len() >= 2 {
            self.measure_picks.clear();
        }
        if let Some(eid) = edge_id {
            if let Some(e) = mesh.edges.iter().find(|e| e.id == eid) {
                let extra = if e.is_circular {
                    format!(
                        "Kreis Ø{:.2} mm (R{:.2} mm) · L={:.2} mm",
                        e.radius_mm * 2.0,
                        e.radius_mm,
                        e.length_mm
                    )
                } else {
                    format!("Laenge {:.2} mm", e.length_mm)
                };
                self.measure_picks.push(MeasurePick {
                    label: format!("Kante #{eid}"),
                    point: Vec3::from_array(e.midpoint),
                    extra,
                });
                return;
            }
        }
        if let Some(fid) = face_id {
            if let Some(f) = mesh.faces.iter().find(|f| f.id == fid) {
                let extra = if f.is_cylindrical {
                    format!(
                        "Zylinder Ø{:.2} mm · Flaeche {:.1} mm²",
                        f.radius_mm * 2.0,
                        f.area_mm2
                    )
                } else if f.is_planar {
                    format!("Planflaeche · {:.1} mm²", f.area_mm2)
                } else {
                    format!("B-Rep Flaeche · {:.1} mm²", f.area_mm2)
                };
                self.measure_picks.push(MeasurePick {
                    label: format!("Flaeche #{fid}"),
                    point: pt,
                    extra,
                });
            }
        }
    }

    fn selection_summary(&self, mesh: &hainbuch_kernel::RenderMesh) -> Option<String> {
        let eid = if self.selection.hover_edge != 0 {
            self.selection.hover_edge
        } else {
            self.selection.primary_edge()
        };
        if eid != 0 {
            if let Some(e) = mesh.edges.iter().find(|e| e.id == eid) {
                return Some(if e.is_circular {
                    format!(
                        "Kante #{} · Kreis Ø{:.2} mm (R{:.2} mm) · L={:.2} mm",
                        e.id,
                        e.radius_mm * 2.0,
                        e.radius_mm,
                        e.length_mm
                    )
                } else {
                    format!("Kante #{} · Laenge {:.2} mm", e.id, e.length_mm)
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
                        "Flaeche #{} · Zylindrisch Ø{:.2} mm · {:.1} mm²",
                        f.id,
                        f.radius_mm * 2.0,
                        f.area_mm2
                    )
                } else if f.is_planar {
                    format!("Flaeche #{} · Planar · {:.1} mm²", f.id, f.area_mm2)
                } else {
                    format!("Flaeche #{} · B-Rep · {:.1} mm²", f.id, f.area_mm2)
                });
            }
        }
        None
    }

    fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        if ctx.wants_keyboard_input() {
            return;
        }
        let mut do_undo = false;
        let mut do_redo = false;
        let mut do_save = false;
        let mut do_delete = false;
        let mut do_esc = false;

        ctx.input(|i| {
            if i.key_pressed(egui::Key::Space) && self.center_mode == CenterMode::Viewport3D {
                self.show_view_popup = !self.show_view_popup;
            }
            if i.key_pressed(egui::Key::F) && self.center_mode == CenterMode::Viewport3D {
                self.camera
                    .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
            }
            if i.key_pressed(egui::Key::Num1) {
                self.camera.set_standard_view(StandardView::Front);
            }
            if i.key_pressed(egui::Key::Num2) {
                self.camera.set_standard_view(StandardView::Top);
            }
            if i.key_pressed(egui::Key::Num3) {
                self.camera.set_standard_view(StandardView::Right);
            }
            if i.key_pressed(egui::Key::Num7) {
                self.camera.set_standard_view(StandardView::Isometric);
            }
            if i.key_pressed(egui::Key::Escape) {
                do_esc = true;
            }
            if i.modifiers.command && i.key_pressed(egui::Key::B) {
                self.ctrl.rebuild();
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
            if i.key_pressed(egui::Key::Delete) && self.center_mode == CenterMode::Viewport3D {
                do_delete = true;
            }
        });

        if do_esc {
            if self.pending_cmd.is_some() {
                self.pending_cmd = None;
                self.status_toast = "Befehl abgebrochen".into();
            } else {
                self.tool = ViewportTool::Select;
                self.show_view_popup = false;
                self.selection.clear();
            }
        }
        if do_undo && self.ctrl.undo_step() {
            self.status_toast = "Rueckgaengig (Ctrl+Z)".into();
        }
        if do_redo && self.ctrl.redo_step() {
            self.status_toast = "Wiederhergestellt (Ctrl+Y)".into();
        }
        if do_save {
            self.handle_ribbon_action(RibbonAction::SaveHcad);
        }
        if do_delete {
            if let Some(did) = self.tree_state.selected_feature {
                self.ctrl.push_undo_atomic();
                match self.ctrl.doc.delete_feature_checked(did) {
                    Ok(()) => {
                        self.tree_state.selected_feature = None;
                        self.ctrl.rebuild();
                        self.status_toast = format!("Feature #{did} geloescht");
                    }
                    Err(msg) => self.status_toast = msg,
                }
            }
        }
    }
}

impl eframe::App for HainbuchCadApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.handle_shortcuts(ctx);

        // 1. Top CommandManager Ribbon
        let rib_act = draw_command_ribbon(
            ctx,
            &mut self.ctrl,
            &mut self.ribbon_tab,
            &mut self.center_mode,
            self.tool,
            &mut self.selection,
            &mut self.section,
        );
        self.handle_ribbon_action(rib_act);

        // 2. Bottom Status Bar
        draw_status_bar(
            ctx,
            &self.ctrl,
            self.pending_cmd.as_ref(),
            self.tool,
            &self.selection,
            &self.bvh,
            &self.status_toast,
            &self.gpu_backend_name,
        );

        // 3. Left Hierarchical FeatureManager
        let tree_act = draw_feature_manager(ctx, &mut self.ctrl, &mut self.tree_state);
        match tree_act {
            FeatureTreeAction::None => {}
            FeatureTreeAction::NewSketchOnPlane(p) => self.create_new_sketch_on_plane(p),
            FeatureTreeAction::OpenSketchEditor(fid) => {
                self.tree_state.selected_feature = Some(fid);
                self.center_mode = CenterMode::Sketch2D;
                self.ribbon_tab = RibbonTab::Sketch;
            }
            FeatureTreeAction::SelectBody => {
                self.selection.clear();
                self.selection.body_selected = true;
            }
            FeatureTreeAction::Toast(msg) => self.status_toast = msg,
        }

        // 4. Right Dedicated PropertyManager (when in 3D or Sketch mode)
        if matches!(self.center_mode, CenterMode::Viewport3D | CenterMode::Sketch2D) {
            let prop_act = draw_property_manager_panel(
                ctx,
                &mut self.ctrl,
                &mut self.pending_cmd,
                self.tree_state.selected_feature,
                &self.selection,
                &mut self.section,
            );
            match prop_act {
                PropertyAction::None => {}
                PropertyAction::CommitPendingFeature => self.commit_pending_feature(),
                PropertyAction::CancelPendingFeature => {
                    self.pending_cmd = None;
                    self.status_toast = "Feature-Erstellung abgebrochen".into();
                }
                PropertyAction::OpenSketchEditor(fid) => {
                    self.tree_state.selected_feature = Some(fid);
                    self.center_mode = CenterMode::Sketch2D;
                    self.ribbon_tab = RibbonTab::Sketch;
                }
                PropertyAction::Toast(msg) => self.status_toast = msg,
            }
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
                        self.tree_state.selected_feature,
                    );
                });
                if changed {
                    self.ctrl.dirty = true;
                    self.ctrl.rebuild();
                }
            }
            CenterMode::Parameters => {
                let mut changed = false;
                egui::CentralPanel::default().show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        changed = crate::workspaces::parameters::ui_parameters(
                            &mut self.workspaces.parameters,
                            ui,
                            &mut self.ctrl.doc,
                            &self.ctrl.resolved_parameters,
                            self.tree_state.selected_feature,
                        );
                    });
                });
                if changed {
                    self.ctrl.push_undo_atomic();
                    self.ctrl.rebuild();
                }
            }
            CenterMode::Assembly => {
                egui::CentralPanel::default().show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        crate::workspaces::assembly::ui_assembly(
                            &mut self.workspaces.assembly,
                            ui,
                            &self.ctrl.doc,
                            &mut self.status_toast,
                        );
                    });
                });
            }
            CenterMode::Drawing => {
                egui::CentralPanel::default().show(ctx, |ui| {
                    crate::workspaces::drawing::ui_drawing(
                        &mut self.workspaces.drawing,
                        ui,
                        &self.ctrl.doc,
                        self.ctrl.solid.as_ref(),
                        &self.ctrl.mesh,
                        self.ctrl.mesh_revision,
                        &self.ctrl.mass_props,
                        self.ctrl.mass_grams,
                        &mut self.status_toast,
                    );
                });
            }
            CenterMode::Fem => {
                egui::CentralPanel::default().show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        crate::workspaces::fem::ui_fem(
                            &mut self.workspaces.fem,
                            ui,
                            &self.ctrl.doc,
                            self.ctrl.solid.as_ref(),
                            &self.ctrl.mesh,
                            &self.ctrl.mass_props,
                            &self.selection,
                            &mut self.status_toast,
                        );
                    });
                });
            }
            CenterMode::Cam => {
                egui::CentralPanel::default().show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        crate::workspaces::cam::ui_cam(
                            &mut self.workspaces.cam,
                            ui,
                            &self.ctrl.doc,
                            &self.ctrl.mesh,
                            &self.ctrl.mass_props,
                            &mut self.status_toast,
                        );
                    });
                });
            }
        }

        // 6. Floating CAD Dialogs & Startup Crash Recovery
        let dlg_act = draw_dialogs(
            ctx,
            &self.ctrl,
            &mut self.camera,
            self.tool,
            &mut self.measure_picks,
            &mut self.show_mass_modal,
            &mut self.show_view_popup,
            &mut self.show_recovery_prompt,
        );
        match dlg_act {
            DialogAction::None => {}
            DialogAction::RecoverAutosave => {
                self.handle_ribbon_action(RibbonAction::RestoreAutosave);
            }
            DialogAction::DiscardAutosave => {
                autosave::clear_autosave();
                self.status_toast = "Fruehere Autosave-Sicherung verworfen".into();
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
        boss_cmd.update_preview_if_needed(&ctrl.doc);
        assert!(boss_cmd.preview_error.is_none());
        assert!(boss_cmd.preview_mesh.is_some());
        ctrl.push_undo_atomic();
        ctrl.doc.push_feature(boss_cmd.name, boss_cmd.kind);
        ctrl.rebuild_no_autosave();
        assert!((ctrl.mass_props.volume_mm3 - 80_000.0).abs() < 10.0);

        // 4. Interactive PropertyManager HoleWizard at center (40, 25) -> Preview -> OK!
        let mut hole_cmd =
            PendingFeatureCmd::start(PendingFeatureType::HoleWizard, None, &[], &[]);
        if let FeatureKind::HoleWizard { x_mm, y_mm, counterbore_dia_mm, .. } = &mut hole_cmd.kind {
            *x_mm = 40.0;
            *y_mm = 25.0;
            *counterbore_dia_mm = 0.0;
        }
        hole_cmd.preview_dirty = true;
        hole_cmd.update_preview_if_needed(&ctrl.doc);
        assert!(hole_cmd.preview_error.is_none());
        ctrl.push_undo_atomic();
        ctrl.doc.push_feature(hole_cmd.name, hole_cmd.kind);
        ctrl.rebuild_no_autosave();
        assert!(ctrl.mass_props.volume_mm3 < 79_000.0);

        // 5. Interactive PropertyManager Fillet R=1.5 mm -> Preview -> OK!
        let mut fil_cmd = PendingFeatureCmd::start(PendingFeatureType::Fillet, None, &[], &[]);
        fil_cmd.update_preview_if_needed(&ctrl.doc);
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
}
