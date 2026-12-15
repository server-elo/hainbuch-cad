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
    draw_view_cube, pick_marquee, pick_mesh_bvh, pick_ref_planes_all, project_world_to_viewport,
    CadGpuResources, CadViewportCallback, DisplayMode, MarqueeMode, MeshBvh, OrbitCamera,
    PlaneRenderItem, PlaneTarget, SectionViewManager, SelectionEngine, SelectionFilter,
    StandardView,
};
use crate::workspaces::EngineeringWorkspaces;
use egui::{Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use glam::Vec3;
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::{BasePlane, FaceSignature, FeatureId, FeatureKind, PartDocument, PlaneRef};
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
    show_plane_labels: bool,
    hover_plane: Option<PlaneTarget>,
    selected_plane: Option<PlaneTarget>,
    plane_cycle_idx: usize,
    new_view_name: String,

    ribbon_tab: RibbonTab,
    center_mode: CenterMode,
    active_sketch_id: Option<FeatureId>,
    active_sketch_is_new: bool,
    tool: ViewportTool,
    tree_state: FeatureManagerState,
    pending_cmd: Option<PendingFeatureCmd>,
    workspaces: EngineeringWorkspaces,

    // Interactive marquee drag state in 3D viewport
    marquee_mode_active: bool,
    marquee_start: Option<Pos2>,
    marquee_current: Option<Pos2>,
    right_drag_accum: f32,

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
            show_plane_labels: true,
            hover_plane: None,
            selected_plane: None,
            plane_cycle_idx: 0,
            new_view_name: String::new(),
            ribbon_tab: RibbonTab::Sketch,
            center_mode: CenterMode::Viewport3D,
            active_sketch_id: None,
            active_sketch_is_new: false,
            tool: ViewportTool::Select,
            tree_state: FeatureManagerState::default(),
            pending_cmd: None,
            workspaces: EngineeringWorkspaces::default(),
            marquee_mode_active: false,
            marquee_start: None,
            marquee_current: None,
            right_drag_accum: 0.0,
            measure_picks: Vec::new(),
            show_mass_modal: false,
            show_view_popup: false,
            show_recovery_prompt: autosave::has_recovery_autosave(),
            status_toast: "Hainbuch CAD 3.2 bereit (6 Referenzebenen + Spannflansch DN110 geladen)"
                .into(),
            gpu_backend_name,
        }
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

    fn open_existing_sketch_for_edit(&mut self, fid: FeatureId) {
        let Some(name) = self.ctrl.doc.feature(fid).map(|f| f.name.clone()) else {
            return;
        };
        self.pending_cmd = None;
        self.ctrl.begin_transaction(format!("Skizze bearbeiten: {name}"), Some(fid));
        self.tree_state.selected_feature = Some(fid);
        self.active_sketch_id = Some(fid);
        self.active_sketch_is_new = false;
        self.center_mode = CenterMode::Sketch2D;
        self.ribbon_tab = RibbonTab::Sketch;
        self.status_toast = format!(
            "Bestehende Skizze '{name}' zur Bearbeitung geoeffnet — [OK] Beenden oder Abbrechen"
        );
    }

    fn finish_active_sketch(&mut self) -> Option<FeatureId> {
        let sid = self.active_sketch_id.take()?;
        self.active_sketch_is_new = false;
        if self.ctrl.in_transaction() {
            self.ctrl.commit_transaction();
        } else {
            self.ctrl.rebuild();
        }
        self.center_mode = CenterMode::Viewport3D;
        self.ribbon_tab = RibbonTab::Features;
        self.tree_state.selected_feature = Some(sid);
        self.status_toast = format!(
            "Skizze #{sid} beendet — waehle jetzt 'Austragen' oder 'Schnitt' im Reiter Features"
        );
        Some(sid)
    }

    fn cancel_active_sketch(&mut self) {
        let Some(sid) = self.active_sketch_id.take() else {
            return;
        };
        let was_new = self.active_sketch_is_new;
        self.active_sketch_is_new = false;
        if self.ctrl.in_transaction() {
            self.ctrl.rollback_transaction();
        } else if was_new {
            let _ = self.ctrl.doc.delete_feature_checked(sid);
            self.ctrl.rebuild();
        }
        self.center_mode = CenterMode::Viewport3D;
        self.status_toast = "Skizzenbearbeitung abgebrochen (Bauteil unveraendert)".into();
    }

    fn create_new_sketch_on_plane(&mut self, plane: BasePlane) {
        self.ctrl.commit_transaction();
        self.ctrl.push_undo_atomic();
        let n = self.next_sketch_index();
        let id = self.ctrl.doc.push_feature(
            format!("Skizze{n} ({})", plane.label()),
            FeatureKind::Sketch {
                plane: PlaneRef::new(plane, 0.0),
                plane_feature_id: None,
                sketch: Sketch2D::new(),
            },
        );
        self.tree_state.selected_feature = Some(id);
        self.tree_state.selected_std_plane = None;
        self.selected_plane = None;
        self.pending_cmd = None;
        self.active_sketch_id = Some(id);
        self.active_sketch_is_new = true;
        self.center_mode = CenterMode::Sketch2D;
        self.ribbon_tab = RibbonTab::Sketch;
        self.workspaces.sketch.set_tool(crate::commands::SketchTool::Line);
        self.ctrl.rebuild();
        self.status_toast = format!(
            "Neue Skizze{n} auf {} geoeffnet (bestehende Skizzen bleiben unveraendert)",
            plane.label()
        );
    }

    fn create_new_sketch_on_ref_plane(&mut self, ref_plane_id: FeatureId) {
        let Some(rp_name) = self
            .ctrl
            .doc
            .feature(ref_plane_id)
            .filter(|f| matches!(f.kind, FeatureKind::RefPlane { .. }))
            .map(|f| f.name.clone())
        else {
            self.status_toast =
                "Keine gueltige Benutzer-Referenzebene ausgewaehlt (bitte zuerst Ref-Ebene erstellen oder waehlen)".into();
            return;
        };
        self.ctrl.commit_transaction();
        self.ctrl.push_undo_atomic();
        let n = self.next_sketch_index();
        let id = self.ctrl.doc.push_feature(
            format!("Skizze{n} ({rp_name})"),
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: Some(ref_plane_id),
                sketch: Sketch2D::new(),
            },
        );
        self.tree_state.selected_feature = Some(id);
        self.tree_state.selected_std_plane = None;
        self.selected_plane = None;
        self.pending_cmd = None;
        self.active_sketch_id = Some(id);
        self.active_sketch_is_new = true;
        self.center_mode = CenterMode::Sketch2D;
        self.ribbon_tab = RibbonTab::Sketch;
        self.workspaces.sketch.set_tool(crate::commands::SketchTool::Line);
        self.ctrl.rebuild();
        self.status_toast = format!(
            "Neue parametrische Skizze{n} an Ref-Ebene '{rp_name}' (#{ref_plane_id}) gebunden"
        );
    }

    fn align_camera_to_plane(&mut self, target: PlaneTarget) {
        let resolved = self.ctrl.resolved_planes.iter().find(|p| match target {
            PlaneTarget::Standard(bp) => p.base_plane == Some(bp),
            PlaneTarget::Feature(fid) => p.feature_id == Some(fid),
        });
        if let Some(rp) = resolved {
            let origin = Vec3::new(
                rp.frame.origin[0] as f32,
                rp.frame.origin[1] as f32,
                rp.frame.origin[2] as f32,
            );
            let normal = Vec3::new(
                rp.frame.normal[0] as f32,
                rp.frame.normal[1] as f32,
                rp.frame.normal[2] as f32,
            );
            self.camera.focus_point(origin);
            self.camera.look_from_direction(normal);
            self.status_toast = format!("Kamera normal zu '{}' ausgerichtet", rp.name);
        }
    }

    fn focus_pivot_on_selection(&mut self, mesh: &hainbuch_kernel::RenderMesh) {
        if let Some(eid) = self.selection.selected_edges.last().copied() {
            if let Some(e) = mesh.edges.iter().find(|e| e.id == eid) {
                self.camera.focus_point(Vec3::from_array(e.midpoint));
                self.status_toast = format!("Drehpunkt auf Kante #{eid} gesetzt");
                return;
            }
        }
        if let Some(fid) = self.selection.selected_faces.last().copied() {
            if let Some(f) = mesh.faces.iter().find(|f| f.id == fid) {
                self.camera.focus_point(Vec3::from_array(f.centroid));
                self.status_toast = format!("Drehpunkt auf Flaeche #{fid} gesetzt");
                return;
            }
        }
        if let Some(pt) = self.selected_plane {
            if let Some(rp) = self.ctrl.resolved_planes.iter().find(|p| match pt {
                PlaneTarget::Standard(bp) => p.base_plane == Some(bp),
                PlaneTarget::Feature(fid) => p.feature_id == Some(fid),
            }) {
                self.camera.focus_point(Vec3::new(
                    rp.frame.origin[0] as f32,
                    rp.frame.origin[1] as f32,
                    rp.frame.origin[2] as f32,
                ));
                self.status_toast = format!("Drehpunkt auf '{}' gesetzt", rp.name);
                return;
            }
        }
        self.camera
            .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
        self.status_toast = "Drehpunkt auf Modellmitte zurueckgesetzt".into();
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
        let Some(fmeta) = self
            .ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.id == primary_f && f.is_planar)
        else {
            self.status_toast = format!(
                "Ausgewaehlte Flaeche #{primary_f} ist nicht planar — bitte eine ebene Flaeche waehlen"
            );
            return;
        };

        let sig = FaceSignature::from(fmeta);
        let fid_num = fmeta.id;
        self.ctrl.commit_transaction();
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
        self.active_sketch_id = Some(id);
        self.active_sketch_is_new = true;
        self.center_mode = CenterMode::Sketch2D;
        self.ribbon_tab = RibbonTab::Sketch;
        self.workspaces.sketch.set_tool(crate::commands::SketchTool::Line);
        self.ctrl.rebuild();
        self.status_toast = format!("Neue Skizze auf planarer Flaeche #{fid_num} erstellt");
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
        cmd.update_preview_if_needed(
            &self.ctrl.doc,
            &self.ctrl.resolved_planes,
            self.ctrl.solid.as_ref(),
            Some(&self.ctrl.mesh),
        );
        self.status_toast = format!(
            "{} im PropertyManager geoeffnet — Vorschau pruefen & mit OK bestaetigen",
            cmd_type.title_de()
        );
        self.pending_cmd = Some(cmd);
    }

    fn commit_pending_feature(&mut self) {
        if let Some(ref cmd) = self.pending_cmd {
            if let FeatureKind::Shell {
                remove_face_ids, ..
            } = &cmd.kind
            {
                if remove_face_ids.is_empty() {
                    self.status_toast =
                        "Wandstaerke (Shell) erfordert mindestens 1 ausgewaehlte Oeffnungsflaeche im 3D-Viewport."
                            .into();
                    return;
                }
            }
        }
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
            RibbonAction::NewSketchSmart => {
                if let Some(pt) = self.selected_plane {
                    match pt {
                        PlaneTarget::Standard(bp) => self.create_new_sketch_on_plane(bp),
                        PlaneTarget::Feature(fid) => self.create_new_sketch_on_ref_plane(fid),
                    }
                } else if self.selection.primary_face() != 0 {
                    self.create_sketch_on_selected_face();
                } else {
                    self.create_new_sketch_on_plane(BasePlane::Top);
                }
            }
            RibbonAction::NewSketchOnPlane(p) => self.create_new_sketch_on_plane(p),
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
                        "Keine Benutzer-Referenzebene vorhanden — erstelle zuerst eine unter Features -> Ref-Ebene"
                            .into();
                }
            }
            RibbonAction::NewSketchOnFace => self.create_sketch_on_selected_face(),
            RibbonAction::NewEmptyPart => {
                self.pending_cmd = None;
                self.active_sketch_id = None;
                self.active_sketch_is_new = false;
                self.tree_state.selected_feature = None;
                self.selection.clear();
                self.show_planes = true;
                self.ribbon_tab = RibbonTab::Sketch;
                self.center_mode = CenterMode::Viewport3D;
                self.ctrl
                    .replace_document(PartDocument::empty("Neues_Teil"), None, None, true);
                self.status_toast =
                    "Neues Teil bereit — Ebene anklicken und '+ Neue Skizze' starten".into();
            }
            RibbonAction::LoadSampleFlange => {
                self.pending_cmd = None;
                self.active_sketch_id = None;
                self.active_sketch_is_new = false;
                self.center_mode = CenterMode::Viewport3D;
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
                            self.active_sketch_id = None;
                            self.active_sketch_is_new = false;
                            self.center_mode = CenterMode::Viewport3D;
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
                            self.active_sketch_id = None;
                            self.active_sketch_is_new = false;
                            self.center_mode = CenterMode::Viewport3D;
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
                    self.active_sketch_id = None;
                    self.active_sketch_is_new = false;
                    self.center_mode = CenterMode::Viewport3D;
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

        // Update live Ghost Preview mesh OR cached RefPlane preview ONLY when dirty (0 per-frame OCCT work!)
        if let Some(ref mut cmd) = self.pending_cmd {
            cmd.update_preview_if_needed(
                &self.ctrl.doc,
                &self.ctrl.resolved_planes,
                self.ctrl.solid.as_ref(),
                Some(&display_mesh),
            );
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

                // Camera navigation (effortless on Mac Trackpad, Mouse, VNC & RustDesk):
                // - Left-Drag = Orbit (unless Alt held or Marquee mode active)
                // - Middle / Right-Drag = Orbit
                // - Shift + Any Drag = Pan
                // - Scroll Wheel / 2-Finger Scroll / Trackpad Pinch = Zoom (anywhere over viewport!)
                let shift = ui.input(|i| i.modifiers.shift);
                let alt_mod = ui.input(|i| i.modifiers.alt);
                let ctrl_mod = ui.input(|i| i.modifiers.command || i.modifiers.ctrl);
                let wants_marquee =
                    self.tool == ViewportTool::Select && (self.marquee_mode_active || alt_mod);

                if response.drag_started_by(egui::PointerButton::Secondary) {
                    self.right_drag_accum = 0.0;
                }
                if response.dragged_by(egui::PointerButton::Secondary) {
                    self.right_drag_accum += response.drag_delta().length();
                }

                let primary_orbit = response.dragged_by(egui::PointerButton::Primary)
                    && !wants_marquee
                    && self.marquee_start.is_none();
                if primary_orbit
                    || response.dragged_by(egui::PointerButton::Middle)
                    || response.dragged_by(egui::PointerButton::Secondary)
                {
                    let delta = response.drag_delta();
                    if shift {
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

                let plane_half_size = self.ctrl.auto_plane_half_size();
                let planes_only = self.selection.filter == SelectionFilter::PlanesOnly;
                let tab_cycle = ui.input(|i| i.key_pressed(egui::Key::Tab)) && !ctx.wants_keyboard_input();

                if let Some(pos) = response.hover_pos() {
                    if rect.contains(pos) && self.marquee_start.is_none() {
                        let u = (pos.x - rect.left()) / rect.width().max(1.0);
                        let v = (pos.y - rect.top()) / rect.height().max(1.0);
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
                        let plane_hits = if self.show_planes {
                            pick_ref_planes_all(
                                &self.ctrl.resolved_planes,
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
                            self.plane_cycle_idx = (self.plane_cycle_idx + 1) % plane_hits.len();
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
                                    let mesh_t = (mh.hit_point - self.camera.eye()).length();
                                    ph.on_border && ph.t < mesh_t
                                }
                                _ => false,
                            }
                        };

                        if plane_wins {
                            let mut ph = plane_hit.unwrap();
                            self.selection.hover_face = 0;
                            self.selection.hover_edge = 0;
                            self.hover_plane = Some(ph.target);
                            if response.clicked_by(egui::PointerButton::Primary) {
                                // Clicking again on an overlapping stack of planes cycles cleanly through them
                                if self.selected_plane == Some(ph.target) && plane_hits.len() > 1 {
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
                                        self.tree_state.selected_std_plane = Some(bp);
                                        self.tree_state.selected_feature = None;
                                        self.status_toast = format!(
                                            "{} ausgewaehlt{stack_hint} (Rechtsklick fuer Skizze/Versatz)",
                                            bp.label()
                                        );
                                    }
                                    PlaneTarget::Feature(fid) => {
                                        self.tree_state.selected_std_plane = None;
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
                            self.selection.hover_face = hit.face_id.unwrap_or(0);
                            self.selection.hover_edge = hit.edge_id.unwrap_or(0);

                            if response.clicked_by(egui::PointerButton::Primary) {
                                self.selected_plane = None;
                                self.tree_state.selected_std_plane = None;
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
                            self.hover_plane = None;
                            self.selection.hover_face = 0;
                            self.selection.hover_edge = 0;
                            if response.clicked_by(egui::PointerButton::Primary) {
                                self.selected_plane = None;
                                self.tree_state.selected_std_plane = None;
                                self.selection.apply_click(None, None, ctrl_mod, shift, false);
                            }
                        }
                    }
                } else {
                    self.hover_plane = None;
                }

                // 3D Viewport Right-Click Context Menu when hovering or selecting a reference plane
                let ctx_plane_target = self.hover_plane.or(self.selected_plane);
                let mut ctx_new_sketch_std: Option<BasePlane> = None;
                let mut ctx_new_sketch_ref: Option<FeatureId> = None;
                let mut ctx_offset_std: Option<BasePlane> = None;
                let mut ctx_offset_ref: Option<FeatureId> = None;
                let mut ctx_align_plane: Option<PlaneTarget> = None;
                let mut ctx_hide_plane: Option<PlaneTarget> = None;
                let mut ctx_pivot_sel = false;

                if self.right_drag_accum < 5.0 {
                    response.context_menu(|ui| {
                    if let Some(pt) = ctx_plane_target {
                        let pname = self
                            .ctrl
                            .resolved_planes
                            .iter()
                            .find(|p| match pt {
                                PlaneTarget::Standard(bp) => p.base_plane == Some(bp),
                                PlaneTarget::Feature(fid) => p.feature_id == Some(fid),
                            })
                            .map(|p| p.name.clone())
                            .unwrap_or_else(|| "Referenzebene".into());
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
                            match pt {
                                PlaneTarget::Standard(bp) => ctx_offset_std = Some(bp),
                                PlaneTarget::Feature(fid) => ctx_offset_ref = Some(fid),
                            }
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

                if let Some(bp) = ctx_new_sketch_std {
                    self.create_new_sketch_on_plane(bp);
                }
                if let Some(fid) = ctx_new_sketch_ref {
                    self.create_new_sketch_on_ref_plane(fid);
                }
                if let Some(bp) = ctx_offset_std {
                    self.ctrl.commit_transaction();
                    self.pending_cmd = Some(PendingFeatureCmd::start_ref_plane_offset(
                        bp,
                        None,
                        bp.short_label(),
                        25.0,
                    ));
                }
                if let Some(fid) = ctx_offset_ref {
                    let lbl = self
                        .ctrl
                        .doc
                        .feature(fid)
                        .map(|f| f.name.clone())
                        .unwrap_or_else(|| format!("Ref#{fid}"));
                    self.ctrl.commit_transaction();
                    self.pending_cmd = Some(PendingFeatureCmd::start_ref_plane_offset(
                        BasePlane::Top,
                        Some(fid),
                        &lbl,
                        25.0,
                    ));
                }
                if let Some(pt) = ctx_align_plane {
                    self.align_camera_to_plane(pt);
                }
                if let Some(pt) = ctx_hide_plane {
                    match pt {
                        PlaneTarget::Standard(bp) => {
                            self.ctrl.doc.set_standard_plane_visible(bp, false);
                            if let Some(rp) = self
                                .ctrl
                                .resolved_planes
                                .iter_mut()
                                .find(|p| p.base_plane == Some(bp))
                            {
                                rp.visible = false;
                            }
                            self.ctrl.dirty = true;
                        }
                        PlaneTarget::Feature(fid) => {
                            if let Some(f) = self.ctrl.doc.feature_mut(fid) {
                                if let FeatureKind::RefPlane { visible, .. } = &mut f.kind {
                                    *visible = false;
                                }
                            }
                            if let Some(rp) = self
                                .ctrl
                                .resolved_planes
                                .iter_mut()
                                .find(|p| p.feature_id == Some(fid))
                            {
                                rp.visible = false;
                            }
                            self.ctrl.dirty = true;
                        }
                    }
                    self.selected_plane = None;
                }
                if ctx_pivot_sel {
                    self.focus_pivot_on_selection(&display_mesh);
                }

                // Assemble dynamic GPU plane items from document resolved planes + live RefPlane preview
                let mut plane_items: Vec<PlaneRenderItem> = Vec::new();
                if self.show_planes {
                    for rp in &self.ctrl.resolved_planes {
                        if !rp.visible {
                            continue;
                        }
                        let tgt = if let Some(fid) = rp.feature_id {
                            Some(PlaneTarget::Feature(fid))
                        } else {
                            rp.base_plane.map(PlaneTarget::Standard)
                        };
                        plane_items.push(PlaneRenderItem {
                            frame: rp.frame,
                            color: rp.color,
                            selected: tgt.is_some() && tgt == self.selected_plane,
                            hovered: tgt.is_some() && tgt == self.hover_plane,
                            is_preview: false,
                        });
                    }
                    if let Some(ref cmd) = self.pending_cmd {
                        if let Some(pf) = cmd.cached_ref_plane_frame() {
                            plane_items.push(PlaneRenderItem {
                                frame: pf,
                                color: [0.96, 0.62, 0.04],
                                selected: false,
                                hovered: false,
                                is_preview: true,
                            });
                        }
                    }
                }

                // Render 3D scene + dynamic planes + live Ghost Preview via native wgpu callback
                let aspect = rect.width() / rect.height().max(1.0);
                let view_proj = self.camera.view_proj(aspect);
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
                    view_proj,
                    eye_pos: self.camera.eye().to_array(),
                    base_color: self.ctrl.doc.material.base_color(),
                    cap_color: self.section.cap_color,
                    display_mode: self.display_mode,
                    show_grid: self.show_grid,
                    show_planes: self.show_planes,
                    plane_items,
                    plane_half_size,
                    hover_face: self.selection.hover_face,
                    hover_edge: self.selection.hover_edge,
                    selected_faces: self.selection.selected_faces.clone(),
                    selected_edges: self.selection.selected_edges.clone(),
                    cap_faces,
                    body_selected: self.selection.body_selected,
                };
                ui.painter()
                    .add(egui_wgpu::Callback::new_paint_callback(rect, cb));

                // Draw non-overlapping smart 2D plane labels (outermost corner away from model + anti-collision layout)
                if self.show_planes && self.show_plane_labels {
                    let s64 = plane_half_size as f64;
                    let safe_rect = Rect::from_min_max(
                        Pos2::new(rect.left() + 14.0, rect.top() + 48.0),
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

                    for rp in &self.ctrl.resolved_planes {
                        if !rp.visible {
                            continue;
                        }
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
                            let tgt = if let Some(fid) = rp.feature_id {
                                Some(PlaneTarget::Feature(fid))
                            } else {
                                rp.base_plane.map(PlaneTarget::Standard)
                            };
                            let is_sel = tgt.is_some() && tgt == self.selected_plane;
                            let is_hov = tgt.is_some() && tgt == self.hover_plane;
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
                            let fill_col = if !rp.is_standard {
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
                                Stroke::new(if is_sel { 1.3_f32 } else { 0.8_f32 }, text_col),
                                egui::StrokeKind::Inside,
                            );
                            ui.painter().galley(pill.min + pad, galley, text_col);
                        }
                    }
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
                                    if ui.small_button("Fit").on_hover_text("Auf Modell einpassen (F)").clicked() {
                                        self.camera.fit_bbox(
                                            self.ctrl.mass_props.bbox_min,
                                            self.ctrl.mass_props.bbox_max,
                                        );
                                    }
                                    if ui.small_button("+").on_hover_text("Heranzoomen").clicked() {
                                        self.camera.zoom_by_factor(1.22);
                                    }
                                    if ui.small_button("-").on_hover_text("Herauszoomen").clicked() {
                                        self.camera.zoom_by_factor(0.82);
                                    }
                                    if ui.small_button("Iso").on_hover_text("Isometrisch (7)").clicked() {
                                        self.camera.set_standard_view(StandardView::Isometric);
                                    }
                                    ui.menu_button("Ansichten", |ui| {
                                        for (lbl, v) in [
                                            ("Vorne (1)", StandardView::Front),
                                            ("Hinten (2)", StandardView::Back),
                                            ("Oben (3)", StandardView::Top),
                                            ("Unten (4)", StandardView::Bottom),
                                            ("Rechts (5)", StandardView::Right),
                                            ("Links (6)", StandardView::Left),
                                            ("Isometrisch (7)", StandardView::Isometric),
                                        ] {
                                            if ui.button(lbl).clicked() {
                                                self.camera.set_standard_view(v);
                                                ui.close_menu();
                                            }
                                        }
                                        ui.separator();
                                        if ui.button("Aktuelle Ansicht speichern").clicked() {
                                            let n = self.ctrl.doc.saved_views.len() + 1;
                                            self.ctrl.push_undo_atomic();
                                            self.ctrl
                                                .doc
                                                .saved_views
                                                .push(self.camera.save_view(format!("Ansicht {n}")));
                                            self.ctrl.dirty = true;
                                            self.status_toast =
                                                format!("Ansicht {n} dauerhaft im Dokument gespeichert");
                                            ui.close_menu();
                                        }
                                        if !self.ctrl.doc.saved_views.is_empty() {
                                            ui.separator();
                                            let views = self.ctrl.doc.saved_views.clone();
                                            for sv in &views {
                                                let plbl = if sv.orthographic { "Ortho" } else { "Persp" };
                                                if ui.button(format!("{} [{plbl}]", sv.name)).clicked() {
                                                    self.camera.apply_saved_view(sv);
                                                    ui.close_menu();
                                                }
                                            }
                                        }
                                    });
                                    if ui
                                        .small_button(self.camera.projection.short_label())
                                        .on_hover_text("Perspektive / Orthografisch umschalten (Taste O)")
                                        .clicked()
                                    {
                                        self.camera.projection = self.camera.projection.toggle();
                                    }
                                    if ui
                                        .small_button("Pivot")
                                        .on_hover_text("Drehpunkt auf gewaehlte Flaeche/Kante/Ebene setzen (Taste P)")
                                        .clicked()
                                    {
                                        self.focus_pivot_on_selection(&display_mesh);
                                    }
                                    ui.separator();
                                    if ui.small_button(self.display_mode.label()).clicked() {
                                        self.display_mode = self.display_mode.next();
                                    }
                                    ui.toggle_value(&mut self.section.enabled, "Schnitt");
                                    ui.menu_button("Ebenen", |ui| {
                                        ui.checkbox(&mut self.show_planes, "Ebenen anzeigen");
                                        ui.checkbox(&mut self.show_plane_labels, "Beschriftungen anzeigen");
                                        ui.separator();
                                        let mut is_po =
                                            self.selection.filter == SelectionFilter::PlanesOnly;
                                        if ui
                                            .checkbox(&mut is_po, "Nur Ebenen auswaehlen (Taste E)")
                                            .changed()
                                        {
                                            self.selection.filter = if is_po {
                                                SelectionFilter::PlanesOnly
                                            } else {
                                                SelectionFilter::All
                                            };
                                        }
                                    });
                                    ui.toggle_value(&mut self.show_grid, "Raster");
                                    ui.toggle_value(&mut self.marquee_mode_active, "Rahmen")
                                        .on_hover_text("Auswahlrahmen mit Linksklick (sonst Linksklick ziehen = Drehen)");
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
        let mut do_pivot = false;
        let mut do_toggle_plane_filter = false;

        ctx.input(|i| {
            if i.key_pressed(egui::Key::Space) && self.center_mode == CenterMode::Viewport3D {
                self.show_view_popup = !self.show_view_popup;
            }
            if i.key_pressed(egui::Key::F) && self.center_mode == CenterMode::Viewport3D {
                self.camera
                    .fit_bbox(self.ctrl.mass_props.bbox_min, self.ctrl.mass_props.bbox_max);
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
            if i.key_pressed(egui::Key::Num1) {
                self.camera.set_standard_view(StandardView::Front);
            }
            if i.key_pressed(egui::Key::Num2) {
                self.camera.set_standard_view(StandardView::Back);
            }
            if i.key_pressed(egui::Key::Num3) {
                self.camera.set_standard_view(StandardView::Top);
            }
            if i.key_pressed(egui::Key::Num4) {
                self.camera.set_standard_view(StandardView::Bottom);
            }
            if i.key_pressed(egui::Key::Num5) {
                self.camera.set_standard_view(StandardView::Right);
            }
            if i.key_pressed(egui::Key::Num6) {
                self.camera.set_standard_view(StandardView::Left);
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
            self.active_sketch_id,
            self.selected_plane,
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
            FeatureTreeAction::NewSketchOnRefPlane(pid) => self.create_new_sketch_on_ref_plane(pid),
            FeatureTreeAction::NewOffsetPlaneFromBase(bp) => {
                self.ctrl.commit_transaction();
                self.center_mode = CenterMode::Viewport3D;
                self.pending_cmd = Some(PendingFeatureCmd::start_ref_plane_offset(
                    bp,
                    None,
                    bp.short_label(),
                    25.0,
                ));
                self.status_toast = format!(
                    "Versatz-Ebene auf {} im PropertyManager geoeffnet — Vorschau pruefen & mit OK bestaetigen",
                    bp.label()
                );
            }
            FeatureTreeAction::NewOffsetPlaneFromFeature(pid) => {
                let lbl = self
                    .ctrl
                    .doc
                    .feature(pid)
                    .map(|f| f.name.clone())
                    .unwrap_or_else(|| format!("Ref#{pid}"));
                self.ctrl.commit_transaction();
                self.center_mode = CenterMode::Viewport3D;
                self.pending_cmd = Some(PendingFeatureCmd::start_ref_plane_offset(
                    BasePlane::Top,
                    Some(pid),
                    &lbl,
                    25.0,
                ));
                self.status_toast = format!(
                    "Abhaengige Versatz-Ebene auf '{lbl}' geoeffnet — mit OK bestaetigen"
                );
            }
            FeatureTreeAction::AlignCameraNormalToPlane(pt) => {
                self.center_mode = CenterMode::Viewport3D;
                self.align_camera_to_plane(pt);
            }
            FeatureTreeAction::SelectPlane(pt) => {
                self.selected_plane = Some(pt);
            }
            FeatureTreeAction::OpenSketchEditor(fid) => {
                self.open_existing_sketch_for_edit(fid);
            }
            FeatureTreeAction::SelectBody => {
                self.selection.clear();
                self.selected_plane = None;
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
                    self.open_existing_sketch_for_edit(fid);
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
                        self.active_sketch_id,
                    );
                });
                if changed {
                    if self.ctrl.in_transaction() {
                        self.ctrl.mark_tx_modified_and_rebuild();
                    } else {
                        self.ctrl.dirty = true;
                        self.ctrl.rebuild();
                    }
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
            &mut self.ctrl,
            &mut self.camera,
            &mut self.new_view_name,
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
        let mut hole_cmd =
            PendingFeatureCmd::start(PendingFeatureType::HoleWizard, None, &[], &[]);
        if let FeatureKind::HoleWizard { x_mm, y_mm, counterbore_dia_mm, .. } = &mut hole_cmd.kind {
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
}
